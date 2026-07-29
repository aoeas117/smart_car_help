/**********************************************************************************************************************
 * \file mag_control.h
 * \brief 磁力计倾角检查 -- 对比 PX4 `mag_control.cpp`。
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_MAG_CONTROL_H_
#define EKF2_MAG_CONTROL_H_

#include "estimator_interface.h"
#include "matrix_for_mcu.hpp"

namespace ekf2
{

/** 倾角检查 -- 倾角过大时暂停磁力计融合。
 *  PX4 在 |roll| > 70deg 或 |pitch| > 70deg 时暂停磁力计融合。 */
inline bool magInclinationOk(float roll_rad, float pitch_rad)
{
    const float max_tilt = 1.22173f;   // 70deg -> rad
    return (roll_rad < max_tilt && roll_rad > -max_tilt
         && pitch_rad < max_tilt && pitch_rad > -max_tilt);
}

} // namespace ekf2

#endif /* EKF2_MAG_CONTROL_H_ */
