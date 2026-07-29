/**********************************************************************************************************************
 * \file Slice.hpp
 * \brief Zero-copy sub-matrix view.
 *
 * Slice<Type, P, Q, M, N> provides a PxQ window into an MxN backing Matrix.
 * It does NOT own data -- it stores a raw pointer to the backing matrix's
 * element (row_start, col_start) and a row stride.
 *
 * Key properties:
 *   - Zero heap allocation (just a pointer + stride stored on stack)
 *   - Writes through to the backing matrix (operator= modifies the original)
 *   - Compile-time bounds checking via static_assert
 *   - Slices should be used as temporaries -- they must not outlive the backing matrix
 *
 * \copyright Adapted from PX4 Matrix Library (BSD 3-Clause)
 *********************************************************************************************************************/

#ifndef MATRIX_FOR_MCU_SLICE_HPP_
#define MATRIX_FOR_MCU_SLICE_HPP_

#include "Matrix.hpp"

namespace matrix
{

/* =========================================================================
 * Slice<Type, P, Q, M, N>
 *
 *   P, Q  -- dimensions of this slice (the view)
 *   M, N  -- dimensions of the backing matrix
 * ========================================================================= */

template <typename Type, size_t P, size_t Q, size_t M, size_t N>
class Slice
{
    static_assert(P > 0 && Q > 0, "Slice dimensions must be positive");
    static_assert(P <= M, "Slice rows must not exceed backing matrix rows");
    static_assert(Q <= N, "Slice cols must not exceed backing matrix cols");

    Type* _data;         /* Pointer to element (0,0) of this slice in the backing matrix */
    size_t _stride;      /* Row stride = N (column count of the backing MxN matrix) */

public:

    /** Construct a slice from a backing Matrix.
     *  @param backing    The MxN matrix this slice views into.
     *  @param row_start  Row offset in the backing matrix (0-based).
     *  @param col_start  Column offset in the backing matrix (0-based). */
    Slice(Matrix<Type, M, N>& backing, size_t row_start, size_t col_start)
        : _data(&backing(row_start, col_start))
        , _stride(N)
    {
        MATRIX_ASSERT(row_start + P <= M);
        MATRIX_ASSERT(col_start + Q <= N);
    }

    /** Const version: construct from a const backing Matrix. */
    Slice(const Matrix<Type, M, N>& backing, size_t row_start, size_t col_start)
        : _data(const_cast<Type*>(&backing(row_start, col_start)))
        , _stride(N)
    {
        MATRIX_ASSERT(row_start + P <= M);
        MATRIX_ASSERT(col_start + Q <= N);
    }

    /** Element access: maps (i,j) in slice coordinates to backing matrix coordinates.
     *  backing(row_start + i, col_start + j) == _data[i * _stride + j] */
    inline Type& operator()(size_t i, size_t j)
    {
        return _data[i * _stride + j];
    }

    inline const Type& operator()(size_t i, size_t j) const
    {
        return _data[i * _stride + j];
    }

    /** Assign from a Matrix of the same PxQ dimensions. Writes THROUGH to backing. */
    Slice<Type, P, Q, M, N>& operator=(const Matrix<Type, P, Q>& other)
    {
        for (size_t i = 0; i < P; ++i) {
            for (size_t j = 0; j < Q; ++j) {
                (*this)(i, j) = other(i, j);
            }
        }
        return *this;
    }

    /** Assign from another Slice of the same PxQ dimensions (possibly with different backing). */
    template <size_t MM, size_t NN>
    Slice<Type, P, Q, M, N>& operator=(const Slice<Type, P, Q, MM, NN>& other)
    {
        for (size_t i = 0; i < P; ++i) {
            for (size_t j = 0; j < Q; ++j) {
                (*this)(i, j) = other(i, j);
            }
        }
        return *this;
    }
};

/* =========================================================================
 * Deferred Matrix Method Definitions
 *
 * These methods were declared but not defined in Matrix.hpp because they
 * require the Slice class to be complete. We define them here.
 * ========================================================================= */

template <typename Type, size_t M, size_t N>
template <size_t P, size_t Q>
Matrix<Type, M, N>::Matrix(const Slice<Type, M, N, P, Q>& in_slice)
{
    for (size_t i = 0; i < M; ++i) {
        for (size_t j = 0; j < N; ++j) {
            _data[i * N + j] = in_slice(i, j);
        }
    }
}

template <typename Type, size_t M, size_t N>
template <size_t P, size_t Q>
Slice<Type, P, Q, M, N> Matrix<Type, M, N>::slice(size_t row_start, size_t col_start)
{
    return Slice<Type, P, Q, M, N>(*this, row_start, col_start);
}

template <typename Type, size_t M, size_t N>
template <size_t P, size_t Q>
const Slice<Type, P, Q, M, N> Matrix<Type, M, N>::slice(size_t row_start, size_t col_start) const
{
    return Slice<Type, P, Q, M, N>(*this, row_start, col_start);
}

} /* namespace matrix */

#endif /* MATRIX_FOR_MCU_SLICE_HPP_ */
