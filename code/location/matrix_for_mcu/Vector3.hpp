/**********************************************************************************************************************
 * \file Vector3.hpp
 * \brief 3D vector specialization with cross product and skew-symmetric matrix.
 *
 * Vector3<Type> extends Vector<Type, 3> with:
 *   - cross()     : cross product
 *   - hat()/skew(): skew-symmetric 3x3 matrix (maps to cross product: [v]x * w = v x w)
 *   - vee()       : extract vector from skew-symmetric matrix (inverse of hat)
 *
 * \copyright Adapted from PX4 Matrix Library (BSD 3-Clause)
 *********************************************************************************************************************/

#ifndef MATRIX_FOR_MCU_VECTOR3_HPP_
#define MATRIX_FOR_MCU_VECTOR3_HPP_

#include "Vector.hpp"
#include "SquareMatrix.hpp"

namespace matrix
{

template <typename Type>
class Vector3 : public Vector<Type, 3>
{
public:
    Vector3() : Vector<Type, 3>() {}

    Vector3(const Type data_[3]) : Vector<Type, 3>(data_) {}

    Vector3(const Vector<Type, 3>& other) : Vector<Type, 3>(other) {}

    /** Construct from a 3x1 Matrix (enables single-step implicit conversion). */
    Vector3(const Matrix<Type, 3, 1>& other) : Vector<Type, 3>(other) {}

    /** Inherit remaining constructors from Vector. */
    using Vector<Type, 3>::Vector;

    /** Construct from three scalar components. */
    Vector3(Type x, Type y, Type z)
    {
        (*this)(0) = x;
        (*this)(1) = y;
        (*this)(2) = z;
    }

    /** Cross product: this x other. */
    Vector3<Type> cross(const Vector3<Type>& other) const
    {
        return Vector3<Type>(
            (*this)(1) * other(2) - (*this)(2) * other(1),
            (*this)(2) * other(0) - (*this)(0) * other(2),
            (*this)(0) * other(1) - (*this)(1) * other(0)
        );
    }

    /** Cross product operator (PX4-compatible % syntax). */
    Vector3<Type> operator%(const Vector3<Type>& other) const
    {
        return cross(other);
    }

    /** Hat operator: returns the skew-symmetric 3x3 matrix [v]x such that
     *  [v]x * w == v.cross(w) for any vector w.
     *
     *  Matrix form:
     *      [  0  -z   y ]
     *      [  z   0  -x ]
     *      [ -y   x   0 ]
     */
    SquareMatrix<Type, 3> hat() const
    {
        SquareMatrix<Type, 3> m;
        m.setZero();
        m(0,1) = -(*this)(2);  m(0,2) =  (*this)(1);
        m(1,0) =  (*this)(2);  m(1,2) = -(*this)(0);
        m(2,0) = -(*this)(1);  m(2,1) =  (*this)(0);
        return m;
    }

    /** Alias for hat(). */
    SquareMatrix<Type, 3> skew() const
    {
        return hat();
    }

    /** Static vee operator: extract a Vector3 from the upper-triangular part
     *  of a skew-symmetric 3x3 matrix (inverse of hat).
     *
     *  Given S = hat(v), vee(S) == v. */
    static Vector3<Type> vee(const SquareMatrix<Type, 3>& S)
    {
        return Vector3<Type>(
            S(2, 1),   /* x from S21 */
            S(0, 2),   /* y from S02 */
            S(1, 0)    /* z from S10 */
        );
    }
};

/* Convenience typedefs */
typedef Vector3<float>  Vector3f;
typedef Vector3<double> Vector3d;

} /* namespace matrix */

#endif /* MATRIX_FOR_MCU_VECTOR3_HPP_ */
