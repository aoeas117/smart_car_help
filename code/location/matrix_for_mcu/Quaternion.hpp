/**********************************************************************************************************************
 * \file Quaternion.hpp
 * \brief Unit quaternion for attitude representation.
 *
 * Quaternion<Type> inherits Vector<Type, 4> with the Hamilton convention:
 *   q = [w, x, y, z]  where w is the scalar (real) part and (x,y,z) is the vector part.
 *
 * Identity quaternion: (1, 0, 0, 0) -- no rotation.
 *
 * Key operations:
 *   - Hamilton product (quaternion composition)
 *   - Conjugate / inverse
 *   - Vector rotation
 *   - Kinematic derivative (given angular velocity)
 *   - Conversion to/from DCM, Euler, and axis-angle
 *
 * Also defines the deferred Dcm::from_quaternion() and Dcm::to_quaternion() methods.
 *
 * \copyright Adapted from PX4 Matrix Library (BSD 3-Clause)
 *********************************************************************************************************************/

#ifndef MATRIX_FOR_MCU_QUATERNION_HPP_
#define MATRIX_FOR_MCU_QUATERNION_HPP_

#include "Vector.hpp"
#include "Vector3.hpp"
#include "Dcm.hpp"
#include "Euler.hpp"

namespace matrix
{

template <typename Type>
class Quaternion : public Vector<Type, 4>
{
public:
    /* ---------------------------------------------------------------------
     * Constructors
     * --------------------------------------------------------------------- */

    /** Default: identity quaternion (1, 0, 0, 0) -- no rotation. */
    Quaternion()
    {
        (*this)(0) = Type(1);  /* w */
        (*this)(1) = Type(0);  /* x */
        (*this)(2) = Type(0);  /* y */
        (*this)(3) = Type(0);  /* z */
    }

    /** Construct from four components (w, x, y, z). */
    Quaternion(Type w, Type x, Type y, Type z)
    {
        (*this)(0) = w;
        (*this)(1) = x;
        (*this)(2) = y;
        (*this)(3) = z;
    }

    Quaternion(const Vector<Type, 4>& other) : Vector<Type, 4>(other) {}

    Quaternion(const Quaternion<Type>& other) : Vector<Type, 4>(other) {}

    /** Explicit copy-assignment (required alongside user-provided copy-ctor
     *  to avoid -Wdeprecated-copy on GCC 9+). */
    Quaternion<Type>& operator=(const Quaternion<Type>& other)
    {
        Vector<Type, 4>::operator=(other);
        return *this;
    }

    /* Convenience: construct from raw float array */
    explicit Quaternion(const Type data_[4]) : Vector<Type, 4>(data_) {}

    /** Construct from DCM (rotation matrix). */
    explicit Quaternion(const Dcm<Type>& R)
    {
        from_dcm(*this, R);
    }

    /** Construct from Euler angles. */
    explicit Quaternion(const Euler<Type>& euler)
    {
        from_euler(*this, euler);
    }

    /** Construct the shortest rotation between two 3D vectors. */
    Quaternion(const Vector3<Type>& src, const Vector3<Type>& dst)
    {
        Vector3<Type> cross = src.cross(dst);
        Type src_norm = src.norm();
        Type dst_norm = dst.norm();
        Type dot_val = src.dot(dst);

        if (dot_val < Type(0)) {
            /* Angle > 90deg, use 180deg rotation about an orthogonal axis for stability */
            cross = src.cross(dst + src * dst_norm / src_norm);
        }

        Type w = src_norm * dst_norm + dot_val;
        Type x = cross(0);
        Type y = cross(1);
        Type z = cross(2);
        Type norm = sqrt(w*w + x*x + y*y + z*z);

        if (norm > Type(0)) {
            (*this)(0) = w / norm;
            (*this)(1) = x / norm;
            (*this)(2) = y / norm;
            (*this)(3) = z / norm;
        } else {
            /* Vectors are anti-parallel; identity is the fallback */
            (*this)(0) = Type(1);
            (*this)(1) = Type(0);
            (*this)(2) = Type(0);
            (*this)(3) = Type(0);
        }
    }

    /* ---------------------------------------------------------------------
     * Accessors
     * --------------------------------------------------------------------- */

    Type& w() { return (*this)(0); }
    Type& x() { return (*this)(1); }
    Type& y() { return (*this)(2); }
    Type& z() { return (*this)(3); }

    const Type& w() const { return (*this)(0); }
    const Type& x() const { return (*this)(1); }
    const Type& y() const { return (*this)(2); }
    const Type& z() const { return (*this)(3); }

    /* ---------------------------------------------------------------------
     * Hamilton Product (Quaternion Composition)
     * --------------------------------------------------------------------- */

    /** Intrinsic composition: q_this * q_other.
     *  Applies q_other, then q_this (in the body frame convention). */
    Quaternion<Type> operator*(const Quaternion<Type>& q) const
    {
        const Type& a = (*this)(0);  /* w1 */
        const Type& b = (*this)(1);  /* x1 */
        const Type& c = (*this)(2);  /* y1 */
        const Type& d = (*this)(3);  /* z1 */
        const Type& e = q(0);        /* w2 */
        const Type& f = q(1);        /* x2 */
        const Type& g = q(2);        /* y2 */
        const Type& h = q(3);        /* z2 */

        return Quaternion<Type>(
            a*e - b*f - c*g - d*h,   /* w */
            a*f + b*e + c*h - d*g,   /* x */
            a*g - b*h + c*e + d*f,   /* y */
            a*h + b*g - c*f + d*e    /* z */
        );
    }

    /** In-place Hamilton product. */
    void operator*=(const Quaternion<Type>& q)
    {
        *this = *this * q;
    }

    /* ---------------------------------------------------------------------
     * Conjugate / Inverse
     * --------------------------------------------------------------------- */

    /** Quaternion conjugate: (w, -x, -y, -z).
     *  For a unit quaternion, conjugate == inverse. */
    Quaternion<Type> conjugate() const
    {
        return Quaternion<Type>((*this)(0), -(*this)(1), -(*this)(2), -(*this)(3));
    }

    /** Quaternion inverse: for unit quaternion, same as conjugate. */
    Quaternion<Type> inverse() const
    {
        return conjugate();
    }

    /** In-place inversion. */
    void invert()
    {
        (*this)(1) = -(*this)(1);
        (*this)(2) = -(*this)(2);
        (*this)(3) = -(*this)(3);
    }

    /** Return an inverted copy (PX4-compatible name). */
    Quaternion<Type> inversed() const
    {
        return inverse();
    }

    /* ---------------------------------------------------------------------
     * Vector Rotation
     * --------------------------------------------------------------------- */

    /** Rotate a 3D vector: v' = q * v * q^-1.
     *  This is the primary use of quaternions for attitude. */
    Vector3<Type> rotate_vector(const Vector3<Type>& v) const
    {
        /* Efficient formula: v' = v + 2 * r x (r x v + w * v)
         * where q = [w, r], r = (x, y, z)
         *
         * Or more simply, use quaternion sandwich: q * p * q^-1
         * where p = [0, vx, vy, vz]
         */

        const Type& qw = (*this)(0);
        const Type& qx = (*this)(1);
        const Type& qy = (*this)(2);
        const Type& qz = (*this)(3);

        Type t2 = qw * qx;
        Type t3 = qw * qy;
        Type t4 = qw * qz;
        Type t5 = -qx * qx;
        Type t6 = qx * qy;
        Type t7 = qx * qz;
        Type t8 = -qy * qy;
        Type t9 = qy * qz;
        Type t10 = -qz * qz;

        Type vx = Type(2) * ((t8 + t10) * v(0) + (t6 - t4) * v(1) + (t3 + t7) * v(2)) + v(0);
        Type vy = Type(2) * ((t4 + t6) * v(0) + (t5 + t10) * v(1) + (t9 - t2) * v(2)) + v(1);
        Type vz = Type(2) * ((t7 - t3) * v(0) + (t2 + t9) * v(1) + (t5 + t8) * v(2)) + v(2);

        return Vector3<Type>(vx, vy, vz);
    }

    /** PX4-compatible name: conjugate() also rotates a vector (q * v * q^-1).
     *  Note: Despite the name, this is NOT the quaternion conjugate --
     *  in PX4, "conjugate(v)" means "rotate vector v by this quaternion". */
    Vector3<Type> conjugate(const Vector3<Type>& v) const
    {
        return rotate_vector(v);
    }

    /** Inverse rotation: v = q^-1 * v' * q. */
    Vector3<Type> conjugate_inversed(const Vector3<Type>& v) const
    {
        return inverse().rotate_vector(v);
    }

    /* ---------------------------------------------------------------------
     * Kinematic Derivative
     * --------------------------------------------------------------------- */

    /** Quaternion time derivative given body-frame angular velocity w.
     *
     *  dq/dt = 0.5 * q * [0, wx, wy, wz]
     *
     *  This is the standard quaternion kinematics equation for
     *  angular velocity expressed in the BODY frame. */
    Quaternion<Type> derivative(const Vector3<Type>& omega) const
    {
        const Type& qw = (*this)(0);
        const Type& qx = (*this)(1);
        const Type& qy = (*this)(2);
        const Type& qz = (*this)(3);

        Type half = Type(0.5);
        return Quaternion<Type>(
            half * (-qx*omega(0) - qy*omega(1) - qz*omega(2)),
            half * ( qw*omega(0) - qz*omega(1) + qy*omega(2)),
            half * ( qz*omega(0) + qw*omega(1) - qx*omega(2)),
            half * (-qy*omega(0) + qx*omega(1) + qw*omega(2))
        );
    }

    /** Alias for derivative1 (body-frame angular velocity).
     *  PX4-compatible name. */
    Quaternion<Type> derivative1(const Vector3<Type>& omega) const
    {
        return derivative(omega);
    }

    /** Quaternion derivative given world-frame angular velocity.
     *  dq/dt = 0.5 * [0, wx, wy, wz] * q   (left-multiplication) */
    Quaternion<Type> derivative2(const Vector3<Type>& omega) const
    {
        const Type& qw = (*this)(0);
        const Type& qx = (*this)(1);
        const Type& qy = (*this)(2);
        const Type& qz = (*this)(3);

        Type half = Type(0.5);
        return Quaternion<Type>(
            half * (-omega(0)*qx - omega(1)*qy - omega(2)*qz),
            half * ( omega(0)*qw + omega(1)*qz - omega(2)*qy),
            half * (-omega(0)*qz + omega(1)*qw + omega(2)*qx),
            half * ( omega(0)*qy - omega(1)*qx + omega(2)*qw)
        );
    }

    /* ---------------------------------------------------------------------
     * Conversion: DCM
     * --------------------------------------------------------------------- */

    /** Convert this quaternion to a DCM. */
    Dcm<Type> to_dcm() const
    {
        Dcm<Type> R;
        to_dcm(*this, R);
        return R;
    }

    /** Convert a quaternion to a DCM (writes to existing Dcm reference). */
    static void to_dcm(const Quaternion<Type>& q, Dcm<Type>& R)
    {
        Type q0 = q(0), q1 = q(1), q2 = q(2), q3 = q(3);
        Type q00 = q0*q0, q11 = q1*q1, q22 = q2*q2, q33 = q3*q3;
        Type q01 = q0*q1, q02 = q0*q2, q03 = q0*q3;
        Type q12 = q1*q2, q13 = q1*q3;
        Type q23 = q2*q3;

        R(0,0) = q00 + q11 - q22 - q33;
        R(0,1) = Type(2) * (q12 - q03);
        R(0,2) = Type(2) * (q13 + q02);
        R(1,0) = Type(2) * (q12 + q03);
        R(1,1) = q00 - q11 + q22 - q33;
        R(1,2) = Type(2) * (q23 - q01);
        R(2,0) = Type(2) * (q13 - q02);
        R(2,1) = Type(2) * (q23 + q01);
        R(2,2) = q00 - q11 - q22 + q33;
    }

    /** Set this quaternion from a DCM.
     *  Uses the classic algorithm that picks the largest component
     *  to avoid division by zero. */
    static void from_dcm(Quaternion<Type>& q, const Dcm<Type>& R)
    {
        Type trace = R(0,0) + R(1,1) + R(2,2);

        if (trace > Type(0)) {
            Type s = sqrt(trace + Type(1));
            q(0) = s * Type(0.5);
            s = Type(0.5) / s;
            q(1) = (R(2,1) - R(1,2)) * s;
            q(2) = (R(0,2) - R(2,0)) * s;
            q(3) = (R(1,0) - R(0,1)) * s;
        } else if (R(0,0) > R(1,1) && R(0,0) > R(2,2)) {
            Type s = sqrt(R(0,0) - R(1,1) - R(2,2) + Type(1));
            q(1) = s * Type(0.5);
            s = Type(0.5) / s;
            q(0) = (R(2,1) - R(1,2)) * s;
            q(2) = (R(0,1) + R(1,0)) * s;
            q(3) = (R(0,2) + R(2,0)) * s;
        } else if (R(1,1) > R(2,2)) {
            Type s = sqrt(R(1,1) - R(0,0) - R(2,2) + Type(1));
            q(2) = s * Type(0.5);
            s = Type(0.5) / s;
            q(0) = (R(0,2) - R(2,0)) * s;
            q(1) = (R(0,1) + R(1,0)) * s;
            q(3) = (R(1,2) + R(2,1)) * s;
        } else {
            Type s = sqrt(R(2,2) - R(0,0) - R(1,1) + Type(1));
            q(3) = s * Type(0.5);
            s = Type(0.5) / s;
            q(0) = (R(1,0) - R(0,1)) * s;
            q(1) = (R(0,2) + R(2,0)) * s;
            q(2) = (R(1,2) + R(2,1)) * s;
        }
    }

    /* ---------------------------------------------------------------------
     * Conversion: Euler
     * --------------------------------------------------------------------- */

    /** Convert this quaternion to Euler angles. */
    Euler<Type> to_euler() const
    {
        return to_dcm().to_euler();
    }

    /** Set from Euler angles. */
    static void from_euler(Quaternion<Type>& q, const Euler<Type>& euler)
    {
        from_dcm(q, Dcm<Type>::from_euler(euler));
    }

    /* ---------------------------------------------------------------------
     * Conversion: Axis-Angle
     * --------------------------------------------------------------------- */

    /** Convert this quaternion to axis-angle representation.
     *  @param axis  Output: the rotation axis (normalized vector).
     *  @param angle Output: the rotation angle in radians. */
    void to_axis_angle(Vector3<Type>& axis, Type& angle) const
    {
        Type qw = (*this)(0);
        Type q_norm_v = sqrt((*this)(1)*(*this)(1) + (*this)(2)*(*this)(2) + (*this)(3)*(*this)(3));

        angle = Type(2) * atan2(q_norm_v, qw);

        if (q_norm_v > Type(0)) {
            axis(0) = (*this)(1) / q_norm_v;
            axis(1) = (*this)(2) / q_norm_v;
            axis(2) = (*this)(3) / q_norm_v;
        } else {
            /* Zero rotation -- pick an arbitrary axis */
            axis(0) = Type(1);
            axis(1) = Type(0);
            axis(2) = Type(0);
        }
    }

    /** Set from axis-angle representation.
     *  @param axis   Rotation axis (should be normalized).
     *  @param angle  Rotation angle in radians. */
    static Quaternion<Type> from_axis_angle(const Vector3<Type>& axis, Type angle)
    {
        Type half_angle = angle * Type(0.5);
        Type s = sin(half_angle);
        return Quaternion<Type>(
            cos(half_angle),
            axis(0) * s,
            axis(1) * s,
            axis(2) * s
        );
    }

    /* ---------------------------------------------------------------------
     * Canonicalize
     * --------------------------------------------------------------------- */

    /** Ensure the quaternion is in canonical form: scalar part (w) >= 0.
     *  q and -q represent the same rotation, so this is a cosmetic normalization. */
    void canonicalize()
    {
        if ((*this)(0) < Type(0)) {
            (*this)(0) = -(*this)(0);
            (*this)(1) = -(*this)(1);
            (*this)(2) = -(*this)(2);
            (*this)(3) = -(*this)(3);
        }
    }
};

/* =========================================================================
 * Deferred Dcm Method Definitions
 *
 * These require Quaternion to be complete and are defined here to resolve
 * the circular dependency between Dcm and Quaternion.
 * ========================================================================= */

template <typename Type>
Dcm<Type> Dcm<Type>::from_quaternion(const Quaternion<Type>& q)
{
    Dcm<Type> R;
    Quaternion<Type>::to_dcm(q, R);
    return R;
}

template <typename Type>
Quaternion<Type> Dcm<Type>::to_quaternion() const
{
    Quaternion<Type> q;
    Quaternion<Type>::from_dcm(q, *this);
    return q;
}

/* =========================================================================
 * Convenience Typedefs
 * ========================================================================= */

typedef Quaternion<float>  Quatf;
typedef Quaternion<double> Quatd;

} /* namespace matrix */

#endif /* MATRIX_FOR_MCU_QUATERNION_HPP_ */
