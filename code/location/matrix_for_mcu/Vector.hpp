/**********************************************************************************************************************
 * \file Vector.hpp
 * \brief Column vector template class.
 *
 * Vector<Type, M> is an M-element column vector, implemented as an Mx1 Matrix.
 * It adds vector-specific operations: dot product, normalization, and single-index access.
 *
 * \copyright Adapted from PX4 Matrix Library (BSD 3-Clause)
 *********************************************************************************************************************/

#ifndef MATRIX_FOR_MCU_VECTOR_HPP_
#define MATRIX_FOR_MCU_VECTOR_HPP_

#include "Matrix.hpp"

namespace matrix
{

template <typename Type, size_t M>
class Vector : public Matrix<Type, M, 1>
{
public:
    /* ---------------------------------------------------------------------
     * Constructors
     * --------------------------------------------------------------------- */

    Vector() : Matrix<Type, M, 1>() {}

    /** Construct from a 1D array of M elements. */
    explicit Vector(const Type data_[M]) : Matrix<Type, M, 1>(data_) {}

    /** Construct from an Mx1 Matrix (enables implicit conversion from Matrix). */
    Vector(const Matrix<Type, M, 1>& other) : Matrix<Type, M, 1>(other) {}

    /** Copy constructor. */
    Vector(const Vector<Type, M>& other) : Matrix<Type, M, 1>(other) {}

    /** Inherit remaining constructors from Matrix. */
    using Matrix<Type, M, 1>::Matrix;

    /* ---------------------------------------------------------------------
     * Assignment (needed to return Vector& rather than Matrix&)
     * --------------------------------------------------------------------- */

    Vector<Type, M>& operator=(const Matrix<Type, M, 1>& other)
    {
        Matrix<Type, M, 1>::operator=(other);
        return *this;
    }

    Vector<Type, M>& operator=(const Vector<Type, M>& other)
    {
        Matrix<Type, M, 1>::operator=(other);
        return *this;
    }

    /* ---------------------------------------------------------------------
     * Single-Index Access
     * --------------------------------------------------------------------- */

    /** Single-index element access: maps v(i) to Matrix::operator()(i, 0). */
    inline const Type& operator()(size_t i) const
    {
        return Matrix<Type, M, 1>::operator()(i, 0);
    }

    inline Type& operator()(size_t i)
    {
        return Matrix<Type, M, 1>::operator()(i, 0);
    }

    /* ---------------------------------------------------------------------
     * Vector Operations
     * --------------------------------------------------------------------- */

    /** Dot (inner) product. */
    Type dot(const Vector<Type, M>& other) const
    {
        Type result = Type(0);
        for (size_t i = 0; i < M; ++i) {
            result += (*this)(i) * other(i);
        }
        return result;
    }

    /** Euclidean norm (length). */
    Type norm() const
    {
        return Matrix<Type, M, 1>::norm();
    }

    /** Squared Euclidean norm (faster, avoids sqrt). */
    Type norm_squared() const
    {
        return Matrix<Type, M, 1>::norm_squared();
    }

    /** Alias for norm(). */
    Type length() const
    {
        return norm();
    }

    /** Alias for norm_squared(). */
    Type length_squared() const
    {
        return norm_squared();
    }

    /** Return a normalized copy of this vector.
     *  If the vector is zero-length, returns a zero vector. */
    Vector<Type, M> unit() const
    {
        Type n = norm();
        if (n > Type(0)) {
            return Vector<Type, M>(*this / n);
        }
        return Vector<Type, M>();  /* zero vector */
    }

    /** Normalize this vector in-place.
     *  If zero-length, does nothing. */
    void normalize()
    {
        Type n = norm();
        if (n > Type(0)) {
            (*this) /= n;
        }
    }
};

} /* namespace matrix */

#endif /* MATRIX_FOR_MCU_VECTOR_HPP_ */
