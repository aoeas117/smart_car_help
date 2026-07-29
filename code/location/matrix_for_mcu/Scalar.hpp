/**********************************************************************************************************************
 * \file Scalar.hpp
 * \brief 1x1 matrix convenience wrapper.
 *
 * Scalar<Type> wraps a single numeric value in the Matrix interface,
 * allowing it to participate in matrix expressions.
 *
 * \copyright Adapted from PX4 Matrix Library (BSD 3-Clause)
 *********************************************************************************************************************/

#ifndef MATRIX_FOR_MCU_SCALAR_HPP_
#define MATRIX_FOR_MCU_SCALAR_HPP_

#include "Matrix.hpp"

namespace matrix
{

template <typename Type>
class Scalar : public Matrix<Type, 1, 1>
{
public:
    Scalar() : Matrix<Type, 1, 1>() {}

    Scalar(Type val)
    {
        Matrix<Type, 1, 1>::operator()(0, 0) = val;
    }

    Scalar(const Matrix<Type, 1, 1>& other) : Matrix<Type, 1, 1>(other) {}

    /** Implicit conversion to the underlying type. */
    operator Type() const
    {
        return Matrix<Type, 1, 1>::operator()(0, 0);
    }

    /** Convenience zero-arg accessor. */
    Type& operator()()
    {
        return Matrix<Type, 1, 1>::operator()(0, 0);
    }

    const Type& operator()() const
    {
        return Matrix<Type, 1, 1>::operator()(0, 0);
    }

    /** Assignment from raw type. */
    Scalar<Type>& operator=(Type val)
    {
        Matrix<Type, 1, 1>::operator()(0, 0) = val;
        return *this;
    }
};

} /* namespace matrix */

#endif /* MATRIX_FOR_MCU_SCALAR_HPP_ */
