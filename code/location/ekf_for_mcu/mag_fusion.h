/**********************************************************************************************************************
 * \file mag_fusion.h
 * \brief 3ά������ʸ���ں� -- �Ա� PX4 `mag_fusion.cpp`��
 *
 *  �۲���:  z = �궨��Ĵ����ƶ��� (��������ϵ) [uT]
 *  Ԥ����:  h = R(q)^T . mag_NED
 *  �ſɱ�:  H = [[h]x | 0_{3x3} | 0_{3x3} | 0_{3x3} | 0_{3x3}]  (3x15)
 *
 *  ���״̬ EKF �Ĺؼ�����:
 *    H = [h]x ������ת����, delta_theta �Ǿ�ȷ��, ����Ԫ��������
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_MAG_FUSION_H_
#define EKF2_MAG_FUSION_H_

#include "ekf.h"
#include "mag_control.h"

namespace ekf2
{

inline bool fuseMag(Ekf& ekf, const MagSample& mag)
{
    if (!(ekf.params.fusion_mask & FUSE_MAG)) return false;
    if (mag.quality == Quality::FAULT)        return false;

    // ---- 姿态检查 (复用 Ekf 内置欧拉角计算) ----
    if (!magInclinationOk(ekf.eulerRoll(), ekf.eulerPitch())) return false;

    // ---- �궨���� ----
    Vec3 z(mag.data.field_ga[0], mag.data.field_ga[1], mag.data.field_ga[2]);
    ekf.calib.mag.correct(z);

    // ---- Ԥ����:  h = R(q)^T . mag_NED ----
    Vec3 mag_ref = ekf.earthMagField();
    Dcm  Rq = ekf.getQuat().to_dcm();
    Vec3 h = Rq.transpose() * mag_ref;

    // ---- �ſɱ�:  H = [[h]x | 0_{3x12}]
    //     [h]x = [[  0, -hz,  hy],
    //             [ hz,   0, -hx],
    //             [-hy,  hx,   0]]
    //
    //   ȡ ƫh/ƫ(delta_theta) �ľ�ȷ��ʽ -- �޽��ơ�
    MatMN<3> H;
    H.setZero();
    H(0, ErrState::DTHY) = -h(2);   H(0, ErrState::DTHZ) =  h(1);
    H(1, ErrState::DTHX) =  h(2);   H(1, ErrState::DTHZ) = -h(0);
    H(2, ErrState::DTHX) = -h(1);   H(2, ErrState::DTHY) =  h(0);

    // ---- �۲����� ----
    T r_xy = ekf.params.sensor.mag_xy * ekf.params.sensor.mag_xy;
    T r_z  = ekf.params.sensor.mag_z  * ekf.params.sensor.mag_z;
    Mat3 R;
    R.setZero();
    R(0,0) = r_xy;  R(1,1) = r_xy;  R(2,2) = r_z;

    bool accepted = ekf.fuseInnovation<3>(z, h, H, R, ekf.ctrl.gate_mag);

    if (accepted) ekf.ctrl.sensor.clearFault(ekf.ctrl.sensor.mag);
    else          ekf.ctrl.sensor.recordFault(ekf.ctrl.sensor.mag);

    return accepted;
}

} // namespace ekf2

#endif /* EKF2_MAG_FUSION_H_ */
