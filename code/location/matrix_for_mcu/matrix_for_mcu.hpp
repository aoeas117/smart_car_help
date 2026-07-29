/**********************************************************************************************************************
 * \file matrix_for_mcu.hpp
 * \brief Master include header for the AURIX Matrix Library.
 *
 * Include this single header to get the entire matrix library:
 *
 *   #include "matrix_for_mcu.hpp"
 *
 * All types live in the `matrix` namespace.
 *
 * Key types:
 *   - Matrix<Type, M, N>          : General MxN dense matrix
 *   - Vector<Type, M>             : M-element column vector
 *   - SquareMatrix<Type, M>       : MxM square matrix with inverse
 *   - Vector3<Type>               : 3D vector with cross/hat operations
 *   - Scalar<Type>                : 1x1 matrix (wraps a Type value)
 *   - Euler<Type>                 : Euler angles (roll, pitch, yaw)
 *   - Dcm<Type>                   : 3x3 rotation matrix
 *   - Quaternion<Type>            : Unit quaternion (attitude)
 *   - Slice<Type, P, Q, M, N>     : Zero-copy sub-matrix view
 *
 * Convenience typedefs (float):
 *   - Matrix<...>f, Vector2f/3f, SquareMatrix2f/3f/4f/6f,
 *     Eulerf, Dcmf, Quatf
 *
 * See the individual header files for detailed API documentation.
 *
 * \copyright Adapted from PX4 Matrix Library (BSD 3-Clause)
 *********************************************************************************************************************/

#ifndef MATRIX_FOR_MCU_HPP_
#define MATRIX_FOR_MCU_HPP_

/* -------------------------------------------------------------------------
 * Order matters: each file depends on those above it.
 * ------------------------------------------------------------------------- */

/* Level 0: C standard library imports */
#include "stdlib_imports.hpp"

/* Level 1: Scalar math helpers */
#include "math.hpp"

/* Level 2: Core matrix template */
#include "Matrix.hpp"

/* Level 3: Zero-copy sub-matrix view (needs Matrix) */
#include "Slice.hpp"

/* Level 3: Column vector (needs Matrix) */
#include "Vector.hpp"

/* Level 4: Scalar convenience wrapper (needs Matrix) */
#include "Scalar.hpp"

/* Level 4: Square matrix with inverse (needs Matrix + Vector) */
#include "SquareMatrix.hpp"

/* Level 5: 3D vector specializations (needs Vector + SquareMatrix) */
#include "Vector3.hpp"

/* Level 5: Euler angles (needs Vector) */
#include "Euler.hpp"

/* Level 6: Direction cosine matrix (needs SquareMatrix + Vector3 + Euler) */
#include "Dcm.hpp"

/* Level 7: Quaternion + deferred Dcm methods (needs everything above) */
#include "Quaternion.hpp"

#endif /* MATRIX_FOR_MCU_HPP_ */
