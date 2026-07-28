/**********************************************************************************************************************
 * \file Matrix.hpp
 * \brief Core dense matrix template class with 1D contiguous storage.
 *
 * Matrix<Type, M, N> is a fixed-size, stack-allocated dense matrix.
 * Data is stored in a single 1D array in **row-major** order:
 *   element (i, j) -> _data[i * N + j]
 *
 * 1D storage advantages over 2D:
 *   - Guaranteed contiguous memory (single flat buffer)
 *   - memcpy-friendly for construction / assignment / setZero
 *   - Direct passthrough to C APIs expecting Type* without pointer casts
 *   - Better cache-line utilization for column-wise traversal
 *
 * \note This library intentionally avoids:
 *   - Dynamic allocation (new/delete)
 *   - C++ exceptions
 *   - STL containers
 *   - Virtual functions / RTTI
 *
 * \copyright Adapted from PX4 Matrix Library (BSD 3-Clause)
 *********************************************************************************************************************/

#ifndef MATRIX_FOR_MCU_MATRIX_HPP_
#define MATRIX_FOR_MCU_MATRIX_HPP_

#include "stdlib_imports.hpp"
#include "math.hpp"

namespace matrix
{

/* =========================================================================
 * Forward Declarations
 * ========================================================================= */

template <typename Type, size_t M>
class Vector;

template <typename Type, size_t M, size_t N>
class Matrix;

template <typename Type, size_t P, size_t Q, size_t M, size_t N>
class Slice;

/* =========================================================================
 * Matrix<Type, M, N>
 * ========================================================================= */

template <typename Type, size_t M, size_t N>
class Matrix
{
    static_assert(M > 0, "Matrix row dimension M must be positive");
    static_assert(N > 0, "Matrix column dimension N must be positive");

public:
    /** Row-major 1D storage: element (i, j) is at _data[i * N + j].
     *  Brace-initialization zeroes all elements (trivial init, no .ctors needed). */
    Type _data[M * N] {};

    /* ---------------------------------------------------------------------
     * Constructors
     * --------------------------------------------------------------------- */

    Matrix() = default;

    /** Construct from a 1D flat array (row-major order).
     *  Uses memcpy for efficiency since both source and destination are flat. */
    explicit Matrix(const Type data_[M * N])
    {
        memcpy(_data, data_, sizeof(_data));
    }

    /** Static factory: construct from a 2D array.
     *  Named factory avoids constructor ambiguity with 1D array on TASKING. */
    static Matrix<Type, M, N> from2D(const Type data_[M][N])
    {
        Matrix<Type, M, N> m;
        for (size_t i = 0; i < M; ++i) {
            memcpy(&m._data[i * N], data_[i], N * sizeof(Type));
        }
        return m;
    }

    /** Copy constructor -- uses memcpy for efficiency. */
    Matrix(const Matrix<Type, M, N>& other)
    {
        memcpy(_data, other._data, sizeof(_data));
    }

    /** Construct from a Slice of matching dimensions. */
    template <size_t P, size_t Q>
    explicit Matrix(const Slice<Type, M, N, P, Q>& in_slice);

    /* ---------------------------------------------------------------------
     * Element Access  --  (i, j) -> _data[i * N + j]
     * --------------------------------------------------------------------- */

    inline const Type& operator()(size_t i, size_t j) const
    {
        return _data[i * N + j];
    }

    inline Type& operator()(size_t i, size_t j)
    {
        return _data[i * N + j];
    }

    /* ---------------------------------------------------------------------
     * Assignment
     * --------------------------------------------------------------------- */

    Matrix<Type, M, N>& operator=(const Matrix<Type, M, N>& other)
    {
        if (this != &other) {
            memcpy(_data, other._data, sizeof(_data));
        }
        return *this;
    }

    /* ---------------------------------------------------------------------
     * Initialization
     * --------------------------------------------------------------------- */

    /** Zero-fill.  IEEE 754 all-zero-bits == 0.0 for float/double. */
    void setZero()
    {
        memset(_data, 0, sizeof(_data));
    }

    /** Fill all elements with a scalar. */
    void setAll(Type val)
    {
        for (size_t k = 0; k < M * N; ++k) {
            _data[k] = val;
        }
    }

    /** Set diagonal to 1, off-diagonal to 0. */
    void setIdentity()
    {
        setZero();
        const size_t diag_count = (M < N) ? M : N;
        for (size_t i = 0; i < diag_count; ++i) {
            _data[i * N + i] = Type(1);
        }
    }

    static Matrix<Type, M, N> identity()
    {
        Matrix<Type, M, N> m;
        m.setIdentity();
        return m;
    }

    static Matrix<Type, M, N> zeros()
    {
        Matrix<Type, M, N> m;
        /* already zero from brace-init, but be explicit */
        m.setZero();
        return m;
    }

    /* ---------------------------------------------------------------------
     * Norms
     * --------------------------------------------------------------------- */

    Type norm_squared() const
    {
        Type sum = Type(0);
        for (size_t k = 0; k < M * N; ++k) {
            sum += _data[k] * _data[k];
        }
        return sum;
    }

    Type norm() const
    {
        return sqrt(norm_squared());
    }

    /* ---------------------------------------------------------------------
     * Comparison
     * --------------------------------------------------------------------- */

    static bool isEqual(const Matrix<Type, M, N>& a,
                        const Matrix<Type, M, N>& b,
                        Type eps = Type(1e-5))
    {
        return matrixIsEqual(a._data, b._data, M * N, eps);
    }

    bool operator==(const Matrix<Type, M, N>& other) const
    {
        return isEqual(*this, other);
    }

    bool operator!=(const Matrix<Type, M, N>& other) const
    {
        return !isEqual(*this, other);
    }

    /* ---------------------------------------------------------------------
     * Data Access
     * --------------------------------------------------------------------- */

    /** Raw pointer to contiguous row-major data. */
    Type* data()             { return _data; }
    const Type* data() const { return _data; }

    static constexpr size_t rows() { return M; }
    static constexpr size_t cols() { return N; }

    /* ---------------------------------------------------------------------
     * Copy to Flat Arrays
     * --------------------------------------------------------------------- */

    /** Copy to 1D array (row-major).  Uses memcpy for speed. */
    void copyTo(Type dst[M * N]) const
    {
        memcpy(dst, _data, sizeof(_data));
    }

    /** Copy to 1D array in column-major order. */
    void copyToColumnMajor(Type dst[M * N]) const
    {
        for (size_t i = 0; i < M; ++i) {
            for (size_t j = 0; j < N; ++j) {
                dst[i + j * M] = _data[i * N + j];
            }
        }
    }

    /* ---------------------------------------------------------------------
     * Row / Column Access
     * --------------------------------------------------------------------- */

    /** Pointer to the start of row i (N contiguous elements). */
    Type* row(size_t i)             { return &_data[i * N]; }
    const Type* row(size_t i) const { return &_data[i * N]; }

    /* ---------------------------------------------------------------------
     * Row / Column Swap
     * --------------------------------------------------------------------- */

    void swapRows(size_t r1, size_t r2)
    {
        MATRIX_ASSERT(r1 < M && r2 < M);
        if (r1 == r2) return;
        Type* row1 = &_data[r1 * N];
        Type* row2 = &_data[r2 * N];
        for (size_t j = 0; j < N; ++j) {
            Type tmp = row1[j];
            row1[j]  = row2[j];
            row2[j]  = tmp;
        }
    }

    void swapCols(size_t c1, size_t c2)
    {
        MATRIX_ASSERT(c1 < N && c2 < N);
        if (c1 == c2) return;
        for (size_t i = 0; i < M; ++i) {
            Type* row = &_data[i * N];
            Type tmp  = row[c1];
            row[c1]   = row[c2];
            row[c2]   = tmp;
        }
    }

    /* ---------------------------------------------------------------------
     * Slice (Sub-matrix View)
     * --------------------------------------------------------------------- */

    template <size_t P, size_t Q>
    Slice<Type, P, Q, M, N> slice(size_t row_start, size_t col_start);

    template <size_t P, size_t Q>
    const Slice<Type, P, Q, M, N> slice(size_t row_start, size_t col_start) const;

    /* ---------------------------------------------------------------------
     * Arithmetic: Matrix ¡À Matrix  (same dimensions)
     * --------------------------------------------------------------------- */

    Matrix<Type, M, N> operator+(const Matrix<Type, M, N>& other) const
    {
        Matrix<Type, M, N> res;
        for (size_t k = 0; k < M * N; ++k) {
            res._data[k] = _data[k] + other._data[k];
        }
        return res;
    }

    Matrix<Type, M, N> operator-(const Matrix<Type, M, N>& other) const
    {
        Matrix<Type, M, N> res;
        for (size_t k = 0; k < M * N; ++k) {
            res._data[k] = _data[k] - other._data[k];
        }
        return res;
    }

    Matrix<Type, M, N> operator-() const
    {
        Matrix<Type, M, N> res;
        for (size_t k = 0; k < M * N; ++k) {
            res._data[k] = -_data[k];
        }
        return res;
    }

    /* ---------------------------------------------------------------------
     * Arithmetic: Matrix Multiplication  (MxN) * (NxP) -> (MxP)
     * --------------------------------------------------------------------- */

    template <size_t P>
    Matrix<Type, M, P> operator*(const Matrix<Type, N, P>& other) const
    {
        Matrix<Type, M, P> res;
        res.setZero();
        for (size_t i = 0; i < M; ++i) {
            for (size_t k = 0; k < P; ++k) {
                Type sum = Type(0);
                for (size_t j = 0; j < N; ++j) {
                    sum += _data[i * N + j] * other._data[j * P + k];
                }
                res._data[i * P + k] = sum;
            }
        }
        return res;
    }

    /* ---------------------------------------------------------------------
     * Arithmetic: Compound Assignment
     * --------------------------------------------------------------------- */

    void operator+=(const Matrix<Type, M, N>& other)
    {
        for (size_t k = 0; k < M * N; ++k) {
            _data[k] += other._data[k];
        }
    }

    void operator-=(const Matrix<Type, M, N>& other)
    {
        for (size_t k = 0; k < M * N; ++k) {
            _data[k] -= other._data[k];
        }
    }

    template <size_t P>
    void operator*=(const Matrix<Type, N, P>& other)
    {
        *this = (*this) * other;
    }

    /* ---------------------------------------------------------------------
     * Arithmetic: Element-wise Multiply / Divide (Hadamard)
     * --------------------------------------------------------------------- */

    Matrix<Type, M, N> emult(const Matrix<Type, M, N>& other) const
    {
        Matrix<Type, M, N> res;
        for (size_t k = 0; k < M * N; ++k) {
            res._data[k] = _data[k] * other._data[k];
        }
        return res;
    }

    Matrix<Type, M, N> edivide(const Matrix<Type, M, N>& other) const
    {
        Matrix<Type, M, N> res;
        for (size_t k = 0; k < M * N; ++k) {
            res._data[k] = _data[k] / other._data[k];
        }
        return res;
    }

    /* ---------------------------------------------------------------------
     * Arithmetic: Scalar Operations
     * --------------------------------------------------------------------- */

    Matrix<Type, M, N> operator+(Type scalar) const
    {
        Matrix<Type, M, N> res;
        for (size_t k = 0; k < M * N; ++k) { res._data[k] = _data[k] + scalar; }
        return res;
    }

    Matrix<Type, M, N> operator-(Type scalar) const
    {
        Matrix<Type, M, N> res;
        for (size_t k = 0; k < M * N; ++k) { res._data[k] = _data[k] - scalar; }
        return res;
    }

    Matrix<Type, M, N> operator*(Type scalar) const
    {
        Matrix<Type, M, N> res;
        for (size_t k = 0; k < M * N; ++k) { res._data[k] = _data[k] * scalar; }
        return res;
    }

    Matrix<Type, M, N> operator/(Type scalar) const
    {
        Matrix<Type, M, N> res;
        for (size_t k = 0; k < M * N; ++k) { res._data[k] = _data[k] / scalar; }
        return res;
    }

    void operator+=(Type scalar)
    { for (size_t k = 0; k < M * N; ++k) { _data[k] += scalar; } }

    void operator-=(Type scalar)
    { for (size_t k = 0; k < M * N; ++k) { _data[k] -= scalar; } }

    void operator*=(Type scalar)
    { for (size_t k = 0; k < M * N; ++k) { _data[k] *= scalar; } }

    void operator/=(Type scalar)
    { for (size_t k = 0; k < M * N; ++k) { _data[k] /= scalar; } }

    /* ---------------------------------------------------------------------
     * Transpose  (MxN -> NxM)
     *   new(j,i) = old(i,j)  ->  dst[j * M + i] = src[i * N + j]
     * --------------------------------------------------------------------- */

    Matrix<Type, N, M> transpose() const
    {
        Matrix<Type, N, M> res;
        for (size_t i = 0; i < M; ++i) {
            for (size_t j = 0; j < N; ++j) {
                res._data[j * M + i] = _data[i * N + j];
            }
        }
        return res;
    }

    Matrix<Type, N, M> T() const { return transpose(); }

    /* ---------------------------------------------------------------------
     * Debug: String Output
     * --------------------------------------------------------------------- */

    void write_string(char* buf, size_t n) const
    {
        buf[0] = '\0';
        for (size_t i = 0; i < M; ++i) {
            for (size_t j = 0; j < N; ++j) {
                snprintf(buf + strlen(buf),
                              n - strlen(buf),
                              "\t%8.8g",
                              double(_data[i * N + j]));
            }
            snprintf(buf + strlen(buf),
                          n - strlen(buf), "\n");
        }
    }

    void print() const
    {
        static constexpr size_t BUF_SIZE = 15 * M * N + M + 1;
        static_assert(BUF_SIZE <= 1024,
            "Matrix::print() buffer exceeds 1024 bytes. "
            "Reduce matrix dimensions or use write_string() with a larger buffer.");
        char buf[BUF_SIZE];
        write_string(buf, BUF_SIZE);
        printf("%s\n", buf);
    }
};

/* =========================================================================
 * Commutative Scalar * Matrix (non-member)
 * ========================================================================= */

template <typename Type, size_t M, size_t N>
inline Matrix<Type, M, N> operator*(Type scalar, const Matrix<Type, M, N>& m)
{
    return m * scalar;
}

} /* namespace matrix */

#endif /* MATRIX_FOR_MCU_MATRIX_HPP_ */
