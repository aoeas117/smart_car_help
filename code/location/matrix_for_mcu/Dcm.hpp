/**********************************************************************************************************************
 * \file Dcm.hpp
 * \brief Direction Cosine Matrix (3x3 rotation matrix).
 *
 * Dcm<Type> represents a proper rotation in 3D space as a 3x3 orthonormal matrix.
 * Default construction yields the identity rotation.
 *
 * Supports conversion to/from Euler angles, and rotation of 3D vectors.
 * Conversion to/from Quaternion is declared here but defined in Quaternion.hpp
 * to resolve the circular dependency.
 *
 * \copyright Adapted from PX4 Matrix Library (BSD 3-Clause)
 *********************************************************************************************************************/

#ifndef MATRIX_FOR_MCU_DCM_HPP_
#define MATRIX_FOR_MCU_DCM_HPP_

#include "SquareMatrix.hpp"
#include "Vector3.hpp"
#include "Euler.hpp"

namespace matrix
{

/* Forward declaration for quaternion conversion methods */
template <typename Type>
class Quaternion;

template <typename Type>
class Dcm : public SquareMatrix<Type, 3>
{
public:
    /** Default constructor: identity rotation matrix. */
    Dcm()
    {
        this->setIdentity();
    }

    Dcm(const SquareMatrix<Type, 3>& m) : SquareMatrix<Type, 3>(m) {}

    Dcm(const Matrix<Type, 3, 3>& m) : SquareMatrix<Type, 3>(m) {}

    /** Expose base class constructors and operators (avoid name hiding). */
    using SquareMatrix<Type, 3>::SquareMatrix;
    using SquareMatrix<Type, 3>::operator*;

    /* ---------------------------------------------------------------------
     * Euler Angle Conversion
     * --------------------------------------------------------------------- */

    /** Create DCM from Euler angles using Body 3-2-1 (Z-Y-X) convention.
     *
     *  R = Rz(psi) * Ry(theta) * Rx(phi)
     *
     *  Result:
     *    [ costh*cospsi,  sinphi*sinth*cospsi - cosphi*sinpsi,  cosphi*sinth*cospsi + sinphi*sinpsi ]
     *    [ costh*sinpsi,  sinphi*sinth*sinpsi + cosphi*cospsi,  cosphi*sinth*sinpsi - sinphi*cospsi ]
     *    [    -sinth,                   sinphi*costh,                   cosphi*costh ] */
    static Dcm<Type> from_euler(const Euler<Type>& euler)
    {
        Type cp = cos(euler(0));  /* cos(phi/roll)   */
        Type sp = sin(euler(0));  /* sin(phi/roll)   */
        Type ct = cos(euler(1));  /* cos(theta/pitch) */
        Type st = sin(euler(1));  /* sin(theta/pitch) */
        Type cw = cos(euler(2));  /* cos(psi/yaw)    */
        Type sw = sin(euler(2));  /* sin(psi/yaw)    */

        Dcm<Type> R;
        R(0,0) = ct * cw;
        R(0,1) = sp * st * cw - cp * sw;
        R(0,2) = cp * st * cw + sp * sw;
        R(1,0) = ct * sw;
        R(1,1) = sp * st * sw + cp * cw;
        R(1,2) = cp * st * sw - sp * cw;
        R(2,0) = -st;
        R(2,1) = sp * ct;
        R(2,2) = cp * ct;
        return R;
    }

    /** Convert this DCM to Euler angles.
     *  Handles the gimbal lock singularity (pitch near ¡À90deg). */
    Euler<Type> to_euler() const
    {
        Type phi, theta, psi;

        Type st = -(*this)(2, 0);  /* sin(theta) = -R31 */

        /* Check for gimbal lock: |sin(theta)| near 1 */
        if (fabs(st) > Type(0.99999)) {
            /* Gimbal lock: set yaw = 0, compute roll */
            psi = Type(0);
            if (st > Type(0)) {
                /* theta = +pi/2 */
                phi = atan2((*this)(0, 1), (*this)(0, 2));
            } else {
                /* theta = -pi/2 */
                phi = atan2(-(*this)(0, 1), -(*this)(0, 2));
            }
            theta = (st > Type(0)) ? Type(PI_2_F) : -Type(PI_2_F);
        } else {
            theta = asin(st);
            phi   = atan2((*this)(2, 1), (*this)(2, 2));
            psi   = atan2((*this)(1, 0), (*this)(0, 0));
        }

        return Euler<Type>(phi, theta, psi);
    }

    /* ---------------------------------------------------------------------
     * Quaternion Conversion (declared, defined in Quaternion.hpp)
     * --------------------------------------------------------------------- */

    /** Create DCM from a Quaternion. */
    static Dcm<Type> from_quaternion(const Quaternion<Type>& q);

    /** Convert this DCM to a Quaternion. */
    Quaternion<Type> to_quaternion() const;

    /* ---------------------------------------------------------------------
     * Vector Rotation
     * --------------------------------------------------------------------- */

    /** Rotate a 3D vector by this rotation matrix: v' = R * v. */
    Vector3<Type> rotate(const Vector3<Type>& v) const
    {
        Vector3<Type> result;
        for (size_t i = 0; i < 3; ++i) {
            result(i) = Type(0);
            for (size_t j = 0; j < 3; ++j) {
                result(i) += (*this)(i, j) * v(j);
            }
        }
        return result;
    }

    /** Operator form of vector rotation: R * v. */
    Vector3<Type> operator*(const Vector3<Type>& v) const
    {
        return rotate(v);
    }

    /* ---------------------------------------------------------------------
     * Re-orthogonalization
     * --------------------------------------------------------------------- */

    /** Correct numerical drift in rotation matrix orthogonality using
     *  Gram-Schmidt process.
     *
     *  This should be called periodically when integrating angular velocity
     *  to prevent the DCM from losing orthogonality. */
    void reorthogonalize()
    {
        /* Extract column vectors */
        Vector3<Type> c0((*this)(0,0), (*this)(1,0), (*this)(2,0));
        Vector3<Type> c1((*this)(0,1), (*this)(1,1), (*this)(2,1));

        /* Gram-Schmidt: re-orthogonalize */
        Type err = c0.dot(c1);
        Vector3<Type> c0_orth = c0 - c1 * (err * Type(0.5));
        Vector3<Type> c1_orth = c1 - c0 * (err * Type(0.5));
        Vector3<Type> c2_orth = c0_orth.cross(c1_orth);

        /* Re-normalize */
        c0_orth.normalize();
        c1_orth.normalize();
        c2_orth.normalize();

        /* Write back as rows (so columns become orthogonal) */
        (*this)(0,0) = c0_orth(0); (*this)(0,1) = c1_orth(0); (*this)(0,2) = c2_orth(0);
        (*this)(1,0) = c0_orth(1); (*this)(1,1) = c1_orth(1); (*this)(1,2) = c2_orth(1);
        (*this)(2,0) = c0_orth(2); (*this)(2,1) = c1_orth(2); (*this)(2,2) = c2_orth(2);
    }
};

typedef Dcm<float>  Dcmf;
typedef Dcm<double> Dcmd;

} /* namespace matrix */

#endif /* MATRIX_FOR_MCU_DCM_HPP_ */
