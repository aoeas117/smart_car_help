/**********************************************************************************************************************
 * \file stdlib_imports.hpp
 * \brief C standard library imports -- centralized for toolchain portability.
 *
 * On TASKING (__TASKING__ / __CCT__), the C++ STL wrappers (<c*> headers) are
 * incomplete and pull in missing std:: members (_iob, labs, ldiv_t, etc.).
 * We use the plain C headers exclusively on TASKING.
 *
 * On standard compilers (g++, clang++, HighTec GCC) the C++ wrappers work fine.
 *
 * All library code accesses these functions WITHOUT the std:: prefix so that
 * both include styles compile.
 *
 * \copyright Adapted from PX4 Matrix Library (BSD 3-Clause)
 *********************************************************************************************************************/

#ifndef MATRIX_FOR_MCU_STDLIB_IMPORTS_HPP_
#define MATRIX_FOR_MCU_STDLIB_IMPORTS_HPP_

/* ---------------------------------------------------------------------------
 * TASKING (cctc):  use C headers exclusively -- the C++ STL wrappers are
 *                  incomplete and cause "namespace std has no member" errors.
 * --------------------------------------------------------------------------- */
#if defined(__TASKING__) || defined(__CCT__)

#  include <stddef.h>    /* size_t, ptrdiff_t, NULL */
#  include <float.h>     /* FLT_EPSILON, DBL_EPSILON, FLT_MIN, FLT_MAX */
#  include <limits.h>    /* INT_MAX, etc. */
#  include <math.h>      /* sqrt, sin, cos, atan2, fabs, floor, isfinite ... */
#  include <stdlib.h>    /* abs */
#  include <string.h>    /* memset, memcpy, strlen */
#  include <stdio.h>     /* snprintf, printf */

#else
/* ---------------------------------------------------------------------------
 * Standard compilers:  use C++ wrappers.
 * --------------------------------------------------------------------------- */

#  include <cstddef>
#  include <cfloat>
#  include <climits>
#  include <cmath>
#  include <cstdlib>
#  include <cstring>
#  include <cstdio>

#endif

namespace matrix
{

/* Bring size_t into the matrix namespace.
 * Always sourced from <stddef.h> (C header) for maximum portability. */
typedef ::size_t size_t;

} /* namespace matrix */

/* ---------------------------------------------------------------------------
 * MATRIX_ASSERT -- runtime assertion (compile-time checks use static_assert)
 *
 * Default: no-op.  Define MATRIX_ASSERT_ENABLE before including to activate.
 * --------------------------------------------------------------------------- */
#ifndef MATRIX_ASSERT
#  ifdef MATRIX_ASSERT_ENABLE
#    include <assert.h>
#    define MATRIX_ASSERT(cond)  ((cond) ? (void)0 : __assert_fail(#cond, __FILE__, __LINE__, __func__))
#  else
#    define MATRIX_ASSERT(cond)  ((void)0)
#  endif
#endif

#endif /* MATRIX_FOR_MCU_STDLIB_IMPORTS_HPP_ */
