/**********************************************************************************************************************
 * \file Euler.hpp
 * \brief Euler angles with Body 3-2-1 (Z-Y-X) Tait-Bryan convention.
 *
 * Euler<Type> stores (phi=roll, theta=pitch, psi=yaw) as a Vector<Type, 3>.
 *
 * Convention: Body 3-2-1 intrinsic rotation (also called Z-Y-X or yaw-pitch-roll).
 * This is the standard aerospace convention:
 *   1. Rotate by psi   (yaw)   about body Z-axis
 *   2. Rotate by theta (pitch) about body Y-axis
 *   3. Rotate by phi   (roll)  about body X-axis
 *
 * \copyright Adapted from PX4 Matrix Library (BSD 3-Clause)
 *********************************************************************************************************************/

#ifndef MATRIX_FOR_MCU_EULER_HPP_
#define MATRIX_FOR_MCU_EULER_HPP_

#include "Vector.hpp"

namespace matrix
{

template <typename Type>
class Euler : public Vector<Type, 3>
{
public:
    Euler() : Vector<Type, 3>() {}

    Euler(Type roll, Type pitch, Type yaw)
    {
        (*this)(0) = roll;   /* phi   */
        (*this)(1) = pitch;  /* theta */
        (*this)(2) = yaw;    /* psi   */
    }

    Euler(const Vector<Type, 3>& other) : Vector<Type, 3>(other) {}

    /* ---------------------------------------------------------------------
     * Named Accessors: Standard Notation
     * --------------------------------------------------------------------- */

    Type& phi()   { return (*this)(0); }
    Type& theta() { return (*this)(1); }
    Type& psi()   { return (*this)(2); }

    const Type& phi()   const { return (*this)(0); }
    const Type& theta() const { return (*this)(1); }
    const Type& psi()   const { return (*this)(2); }

    /* ---------------------------------------------------------------------
     * Named Accessors: Descriptive Names
     * --------------------------------------------------------------------- */

    Type& roll()  { return (*this)(0); }
    Type& pitch() { return (*this)(1); }
    Type& yaw()   { return (*this)(2); }

    const Type& roll()  const { return (*this)(0); }
    const Type& pitch() const { return (*this)(1); }
    const Type& yaw()   const { return (*this)(2); }
};

typedef Euler<float>  Eulerf;
typedef Euler<double> Eulerd;

} /* namespace matrix */

#endif /* MATRIX_FOR_MCU_EULER_HPP_ */
