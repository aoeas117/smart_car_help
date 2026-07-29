/**********************************************************************************************************************
 * \file SquareMatrix.hpp
 * \brief Square matrix template with inverse, trace, and diagonal operations.
 *
 * SquareMatrix<Type, M> is an MxM matrix extending the base Matrix with:
 *   - Matrix inverse: closed-form for M <= 3, Gauss-Jordan for M >= 4
 *   - trace(): sum of diagonal elements
 *   - diag(): extract diagonal as Vector
 *
 * Inverse dispatch uses template specialization (not if/else nor if-constexpr)
 * to avoid type mismatches on different SquareMatrix sizes. This is the safe
 * C++14-compatible approach for embedded compilers.
 *
 * All operations use stack-allocated workspace only (no heap).
 *
 * \copyright Adapted from PX4 Matrix Library (BSD 3-Clause)
 *********************************************************************************************************************/

#ifndef MATRIX_FOR_MCU_SQUAREMATRIX_HPP_
#define MATRIX_FOR_MCU_SQUAREMATRIX_HPP_

#include "Matrix.hpp"
#include "Vector.hpp"

namespace matrix
{

/* Forward declaration so InverseHelper can use SquareMatrix */
template <typename Type, size_t M>
class SquareMatrix;

/* =========================================================================
 * Inverse dispatch: overloaded free functions  (TASKING-compatible)
 *
 * Uses function overloading instead of class-template partial specialisation
 * because TASKING cctc rejects more than one partial specialisation of a
 * class template.
 * ========================================================================= */

namespace detail
{

/* ---- 1x1 closed-form ---- */
template <typename Type>
inline void inverseCompute(const SquareMatrix<Type, 1>& src, SquareMatrix<Type, 1>& dst)
{
    Type det = src(0, 0);
    if (isEqualF(det, Type(0), Type(1e-12))) {
        dst(0, 0) = Type(1);
    } else {
        dst(0, 0) = Type(1) / det;
    }
}

/* ---- 2x2 closed-form ---- */
template <typename Type>
inline void inverseCompute(const SquareMatrix<Type, 2>& src, SquareMatrix<Type, 2>& dst)
{
    Type a = src(0,0), b = src(0,1);
    Type c = src(1,0), d = src(1,1);
    Type det = a * d - b * c;

    if (isEqualF(det, Type(0), Type(1e-12))) {
        dst.setIdentity();
        return;
    }
    Type inv_det = Type(1) / det;
    dst(0,0) =  d * inv_det;
    dst(0,1) = -b * inv_det;
    dst(1,0) = -c * inv_det;
    dst(1,1) =  a * inv_det;
}

/* ---- 3x3 closed-form (cofactor expansion) ---- */
template <typename Type>
inline void inverseCompute(const SquareMatrix<Type, 3>& src, SquareMatrix<Type, 3>& dst)
{
    const Type a00 = src(0,0), a01 = src(0,1), a02 = src(0,2);
    const Type a10 = src(1,0), a11 = src(1,1), a12 = src(1,2);
    const Type a20 = src(2,0), a21 = src(2,1), a22 = src(2,2);

    /* Cofactors */
    Type c00 =  a11 * a22 - a12 * a21;
    Type c01 = -(a10 * a22 - a12 * a20);
    Type c02 =  a10 * a21 - a11 * a20;
    Type c10 = -(a01 * a22 - a02 * a21);
    Type c11 =  a00 * a22 - a02 * a20;
    Type c12 = -(a00 * a21 - a01 * a20);
    Type c20 =  a01 * a12 - a02 * a11;
    Type c21 = -(a00 * a12 - a02 * a10);
    Type c22 =  a00 * a11 - a01 * a10;

    Type det = a00 * c00 + a01 * c01 + a02 * c02;

    if (isEqualF(det, Type(0), Type(1e-12))) {
        dst.setIdentity();
        return;
    }
    Type inv_det = Type(1) / det;

    /* Inverse = (1/det) * adjugate (transpose of cofactors) */
    dst(0,0) = c00 * inv_det;  dst(0,1) = c10 * inv_det;  dst(0,2) = c20 * inv_det;
    dst(1,0) = c01 * inv_det;  dst(1,1) = c11 * inv_det;  dst(1,2) = c21 * inv_det;
    dst(2,0) = c02 * inv_det;  dst(2,1) = c12 * inv_det;  dst(2,2) = c22 * inv_det;
}

/* ---- M >= 4: Gauss-Jordan with partial pivoting ---- */
template <typename Type, size_t M>
inline void inverseCompute(const SquareMatrix<Type, M>& src, SquareMatrix<Type, M>& dst)
{
    static_assert(M <= 10,
        "Gauss-Jordan inverse workspace would exceed safe stack limits. "
        "Consider reducing matrix size.");

    /* Augmented matrix [A | I] -- stored on stack */
    Type work[M][2 * M];
    memset(work, 0, sizeof(work));

    for (size_t i = 0; i < M; ++i) {
        for (size_t j = 0; j < M; ++j) {
            work[i][j] = src(i, j);
        }
        work[i][M + i] = Type(1);
    }

    /* Gauss-Jordan elimination with partial pivoting */
    for (size_t col = 0; col < M; ++col) {
        size_t pivot_row = col;
        Type max_val = fabs(work[col][col]);
        for (size_t row = col + 1; row < M; ++row) {
            Type val = fabs(work[row][col]);
            if (val > max_val) {
                max_val = val;
                pivot_row = row;
            }
        }

        /* Singular check */
        if (max_val < Type(1e-12)) {
            dst.setIdentity();
            return;
        }

        /* Swap rows */
        if (pivot_row != col) {
            for (size_t j = 0; j < 2 * M; ++j) {
                Type tmp = work[col][j];
                work[col][j] = work[pivot_row][j];
                work[pivot_row][j] = tmp;
            }
        }

        /* Normalize pivot row */
        Type pivot = work[col][col];
        for (size_t j = 0; j < 2 * M; ++j) {
            work[col][j] /= pivot;
        }

        /* Eliminate other rows */
        for (size_t row = 0; row < M; ++row) {
            if (row == col) continue;
            Type factor = work[row][col];
            for (size_t j = 0; j < 2 * M; ++j) {
                work[row][j] -= factor * work[col][j];
            }
        }
    }

    /* Extract inverse from right half of augmented matrix */
    for (size_t i = 0; i < M; ++i) {
        for (size_t j = 0; j < M; ++j) {
            dst(i, j) = work[i][M + j];
        }
    }
}

} /* namespace detail */

/* =========================================================================
 * SquareMatrix<Type, M>
 * ========================================================================= */

template <typename Type, size_t M>
class SquareMatrix : public Matrix<Type, M, M>
{
public:
    SquareMatrix() : Matrix<Type, M, M>() {}

    SquareMatrix(const Matrix<Type, M, M>& other) : Matrix<Type, M, M>(other) {}

    /** Inherit constructors from the base Matrix class
     *  (e.g., from 1D/2D arrays, copy, etc.). */
    using Matrix<Type, M, M>::Matrix;

    /* ---------------------------------------------------------------------
     * Static Factory
     * --------------------------------------------------------------------- */

    static SquareMatrix<Type, M> identity()
    {
        SquareMatrix<Type, M> m;
        for (size_t i = 0; i < M; ++i) {
            m(i, i) = Type(1);
        }
        return m;
    }

    /* ---------------------------------------------------------------------
     * Trace
     * --------------------------------------------------------------------- */

    Type trace() const
    {
        Type tr = Type(0);
        for (size_t i = 0; i < M; ++i) {
            tr += (*this)(i, i);
        }
        return tr;
    }

    /* ---------------------------------------------------------------------
     * Diagonal
     * --------------------------------------------------------------------- */

    Vector<Type, M> diag() const
    {
        Vector<Type, M> d;
        for (size_t i = 0; i < M; ++i) {
            d(i) = (*this)(i, i);
        }
        return d;
    }

    /* ---------------------------------------------------------------------
     * Uncorrelate Covariance
     * --------------------------------------------------------------------- */

    void uncorrelateCovariance()
    {
        for (size_t i = 0; i < M; ++i) {
            for (size_t j = 0; j < M; ++j) {
                if (i != j) {
                    (*this)(i, j) = Type(0);
                }
            }
        }
    }

    /* ---------------------------------------------------------------------
     * Inverse -- Public Interface
     * --------------------------------------------------------------------- */

    /** Compute and return the inverse.
     *  Dispatch via function-overload resolution.
     *  M=1,2,3: closed-form. M>=4: Gauss-Jordan with partial pivoting. */
    SquareMatrix<Type, M> I() const
    {
        SquareMatrix<Type, M> out;
        detail::inverseCompute(*this, out);
        return out;
    }

    /** Compute inverse into caller-provided output (avoids a copy). */
    void I(SquareMatrix<Type, M>& out) const
    {
        detail::inverseCompute(*this, out);
    }
};

/* =========================================================================
 * Convenience Typedefs
 * ========================================================================= */

typedef SquareMatrix<float, 2> SquareMatrix2f;
typedef SquareMatrix<float, 3> SquareMatrix3f;
typedef SquareMatrix<float, 4> SquareMatrix4f;
typedef SquareMatrix<float, 6> SquareMatrix6f;

typedef SquareMatrix<double, 2> SquareMatrix2d;
typedef SquareMatrix<double, 3> SquareMatrix3d;
typedef SquareMatrix<double, 4> SquareMatrix4d;
typedef SquareMatrix<double, 6> SquareMatrix6d;

} /* namespace matrix */

#endif /* MATRIX_FOR_MCU_SQUAREMATRIX_HPP_ */
