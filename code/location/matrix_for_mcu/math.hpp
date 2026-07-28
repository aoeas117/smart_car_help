/**********************************************************************************************************************
 * \file math.hpp
 * \brief Scalar math helper functions and constants for the matrix library.
 *
 * All functions in this file are free template functions operating on scalar values.
 * They are used throughout the matrix library and available to client code.
 *
 * Constants favor float precision since the AURIX TC26B has a hardware single-precision FPU
 * while double-precision is software-emulated and slow.
 *
 * \copyright Adapted from PX4 Matrix Library (BSD 3-Clause)
 *********************************************************************************************************************/

#ifndef MATRIX_FOR_MCU_MATH_HPP_
#define MATRIX_FOR_MCU_MATH_HPP_

#include "stdlib_imports.hpp"

namespace matrix
{

/* =========================================================================
 * Mathematical Constants
 * ========================================================================= */

/* Single-precision constants (preferred on AURIX TC26B with hardware FPU) */
static constexpr float PI_F          = 3.14159265358979323846f;
static constexpr float PI_2_F        = 1.57079632679489661923f;  /* PI / 2   */
static constexpr float PI_4_F        = 0.78539816339744830962f;  /* PI / 4   */
static constexpr float TWO_PI_F      = 6.28318530717958647693f;  /* 2 * PI   */
static constexpr float PI_DIV_180_F  = 0.01745329251994329577f;  /* PI / 180 */
static constexpr float _180_DIV_PI_F = 57.2957795130823208768f;  /* 180 / PI */

/* Double-precision constants (for double template instantiations) */
static constexpr double PI_D          = 3.14159265358979323846;
static constexpr double PI_2_D        = 1.57079632679489661923;
static constexpr double PI_4_D        = 0.78539816339744830962;
static constexpr double TWO_PI_D      = 6.28318530717958647693;
static constexpr double PI_DIV_180_D  = 0.01745329251994329577;
static constexpr double _180_DIV_PI_D = 57.2957795130823208768;

/* =========================================================================
 * Wrapping Functions
 * ========================================================================= */

/**
 * Wrap an angle to the range [-pi, pi).
 *
 * Uses the identity: wrap_pi(x) = x - 2*pi * floor((x + pi) / (2*pi))
 * This is branch-free for the common case and works correctly for all float inputs.
 */
template <typename T>
inline T wrap_pi(T angle)
{
    const T two_pi = T(TWO_PI_F);
    return angle - two_pi * floor((angle + T(PI_F)) / two_pi);
}

/**
 * Wrap an angle to the range [0, 2*pi).
 */
template <typename T>
inline T wrap_2pi(T angle)
{
    const T two_pi = T(TWO_PI_F);
    return angle - two_pi * floor(angle / two_pi);
}

/**
 * Wrap an angle to the range [-180, 180) degrees.
 */
template <typename T>
inline T wrap_180(T angle)
{
    return angle - T(360.0) * floor((angle + T(180.0)) / T(360.0));
}

/**
 * Wrap an angle to the range [0, 360) degrees.
 */
template <typename T>
inline T wrap_360(T angle)
{
    return angle - T(360.0) * floor(angle / T(360.0));
}

/* =========================================================================
 * Floating-Point Comparison
 * ========================================================================= */

/**
 * Check if two floating-point values are equal within an absolute tolerance.
 *
 * On embedded platforms without <type_traits>, we provide separate interfaces
 * rather than trying to detect floating-point types at compile time.
 */
template <typename T>
inline bool isEqualF(T a, T b, T eps)
{
    /* Handle the exact-equality case first (also covers both being 0.0) */
    if (a == b) {
        return true;
    }
    /* Absolute difference check */
    return fabs(a - b) <= eps;
}

/**
 * Compare two float values with a default epsilon suitable for 32-bit floats.
 */
inline bool isEqualF(float a, float b)
{
    return isEqualF(a, b, 1e-5f);
}

/**
 * Compare two double values with a default epsilon suitable for 64-bit doubles.
 */
inline bool isEqualF(double a, double b)
{
    return isEqualF(a, b, 1e-10);
}

/**
 * Matrix equality comparison used by Matrix::operator==.
 *
 * This is the PX4-compatible interface: it compares element-wise with an epsilon
 * and returns true only if ALL elements are within tolerance.
 */
template <typename T>
inline bool matrixIsEqual(const T* a, const T* b, size_t count, T eps = T(1e-5))
{
    for (size_t i = 0; i < count; ++i) {
        if (!isEqualF(a[i], b[i], eps)) {
            return false;
        }
    }
    return true;
}

/* =========================================================================
 * Constrain / Clamp
 * ========================================================================= */

/**
 * Constrain a value between lower and upper bounds.
 */
template <typename T>
inline T constrain(T val, T lower, T upper)
{
    if (val < lower) return lower;
    if (val > upper) return upper;
    return val;
}

/**
 * Return the larger of two values.
 */
template <typename T>
inline T max(T a, T b)
{
    return (a > b) ? a : b;
}

/**
 * Return the smaller of two values.
 */
template <typename T>
inline T min(T a, T b)
{
    return (a < b) ? a : b;
}

/* =========================================================================
 * Sign Functions
 * ========================================================================= */

/**
 * Signum function: returns +1 for positive, -1 for negative, 0 for zero.
 */
template <typename T>
inline T sign(T val)
{
    if (val > T(0)) return T(1);
    if (val < T(0)) return T(-1);
    return T(0);
}

/**
 * Signum function that never returns zero: returns +1 for non-negative, -1 for negative.
 */
template <typename T>
inline T signNoZero(T val)
{
    return (val < T(0)) ? T(-1) : T(1);
}

/* =========================================================================
 * Angle Conversion
 * ========================================================================= */

/**
 * Convert degrees to radians.
 */
template <typename T>
inline T radians(T degrees)
{
    return degrees * T(PI_DIV_180_F);
}

/**
 * Convert radians to degrees.
 */
template <typename T>
inline T degrees(T radians)
{
    return radians * T(_180_DIV_PI_F);
}

/* =========================================================================
 * Floating-Point Classification
 * ========================================================================= */

/**
 * Check if a floating-point value is finite (not NaN, not Inf).
 *
 * On TASKING, <math.h> provides ::isfinite as a macro or global function.
 * On standard compilers, <cmath> provides std::isfinite (the C++ name).
 */
template <typename T>
inline bool is_finite(T val)
{
#if defined(__TASKING__) || defined(__CCT__)
    return isfinite(val);
#else
    return std::isfinite(val);
#endif
}

} /* namespace matrix */

#endif /* MATRIX_FOR_MCU_MATH_HPP_ */
