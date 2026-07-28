/**********************************************************************************************************************
 * \file        control.h
 * \brief       EKF2 ���Ʋ��� (PX4 EKF2 ��׼�㷨)
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_CONTROL_H_
#define EKF2_CONTROL_H_

#include "estimator_interface.h"
#include "matrix_for_mcu.hpp"

namespace ekf2
{

using MatNN = matrix::SquareMatrix<float, N_ERR>;

/* =========================================================================
 *  ���Ʋ���
 * ========================================================================= */

struct GateResult {
    bool    passed;               // true = ͨ�����޼��
    float   test_ratio;           // eps / gate_sq
    float   innovation_norm;      // sqrt(y^T * S^{-1} * y) or sqrt(SUM y[i]^2 / S[i][i])
    uint8_t consecutive_fails;    // ����ʧ�ܴ���
};

class InnovationGate
{
public:
    float   gate_sq;                      // ����ֵƽ��
    uint8_t max_consecutive_fails;        // �������ʧ�ܴ���
    uint8_t fail_count;                   // ��ǰʧ�ܴ���

    // ��ʼ�����޺��������ʧ�ܴ���(! ����ʧЧ������ init() �ж��θ�ֵ)
    InnovationGate(float gate = 5.0f, uint8_t max_fail = 5)
        : gate_sq(gate * gate), max_consecutive_fails(max_fail), fail_count(0)
    {}

    // ��� y^T * S^{-1} * y < gate_sq, ��ʹ�öԽ���Ԫ�� (O(M))
    GateResult checkDiagonal(const float y[], const float S_diag[], uint8_t M)
    {
        GateResult r{};
        r.innovation_norm = 0.0f;
        float eps = 0.0f;
        for (uint8_t i = 0; i < M; ++i) {
            r.innovation_norm += y[i] * y[i];
            if (S_diag[i] > 1e-12f) { eps += (y[i] * y[i]) / S_diag[i]; }
        }
        r.innovation_norm = sqrtf(r.innovation_norm);
        r.test_ratio       = eps / gate_sq;
        r.consecutive_fails = (eps <= gate_sq) ? (fail_count = 0) : ++fail_count;
        r.passed            = (fail_count < max_consecutive_fails);
        return r;
    }

    // 重置失败计数
    void reset() { fail_count = 0; }
    
    // ��ʼ�����޺��������ʧ�ܴ���
    void init(float gate, uint8_t max_fail) {
        gate_sq = gate * gate; max_consecutive_fails = max_fail; fail_count = 0;
    }
};

/* =========================================================================
 *  Э���������
 * ========================================================================= */
/* P 矩阵数值稳定化 (纯静态方法) */
namespace CovarianceMonitor {

inline void forceSymmetry(float P[], uint8_t N) {
    for (uint8_t i = 0; i < N; ++i)
        for (uint8_t j = i + 1; j < N; ++j) {
            float avg = 0.5f * (P[i*N+j] + P[j*N+i]);
            P[i*N+j] = avg; P[j*N+i] = avg;
        }
}

inline void forceSymmetry(MatNN& P) {
    for (uint8_t i = 0; i < N_ERR; ++i)
        for (uint8_t j = i + 1; j < N_ERR; ++j) {
            float avg = 0.5f * (P(i,j) + P(j,i));
            P(i,j) = avg; P(j,i) = avg;
        }
}

inline void clampNegativeDiag(MatNN& P, float min_val = 1e-4f) {
    static const float mins[N_ERR] = {
        1e-4f,1e-4f,1e-4f, 0.01f,0.01f,0.01f, 0.01f,0.01f,0.01f, 1e-6f,1e-6f,1e-6f, 1e-4f,1e-4f,1e-4f,
    };
    for (uint8_t i = 0; i < N_ERR; ++i) {
        float lim = (mins[i] > min_val) ? mins[i] : min_val;
        if (P(i,i) < lim) P(i,i) = lim;
    }
}

} // namespace CovarianceMonitor

/* =========================================================================
 *  3.  ������״̬����
 * ========================================================================= */

struct SensorStatus {
    bool    present; bool healthy;
    uint8_t timeout_count; uint8_t fault_count;
    us_t    last_timestamp;
    SensorStatus() : present(false), healthy(false), timeout_count(0), fault_count(0), last_timestamp(0) {}
};

class SensorHealth
{
public:
    SensorStatus gps, mag;
    us_t gps_timeout_us = 200000;       // 200 ms
    us_t mag_timeout_us = 100000;       // 100 ms
    SensorHealth() {}

    // ����������ι�룬����״̬
    bool feed(SensorStatus& s, us_t ts) {
        s.last_timestamp = ts; s.timeout_count = 0; s.present = s.healthy = true;
        return false;
    }

    // ��鴫������ʱ������״̬
    void checkTimeouts(us_t now_us) {
        auto chk = [now_us](SensorStatus& s, us_t to) {
            if (!s.present) return;
            if ((now_us - s.last_timestamp) > to) { s.timeout_count++; if (s.timeout_count > 10) s.healthy = false; }
        };
        chk(gps, gps_timeout_us); chk(mag, mag_timeout_us);
    }

    // ��¼���������ϣ�����״̬
    void recordFault(SensorStatus& s) { s.fault_count++; if (s.fault_count > 10) s.healthy = false; }
    
    // ������������ϣ�����״̬
    void clearFault(SensorStatus& s)  { s.fault_count = 0; s.healthy = true; }
};

/* =========================================================================
 *  4.  ??????????? (INIT -> TILT -> HEADING -> NAV -> FAULT)
 * ========================================================================= */

class FilterModeCtrl
{
public:
    FilterMode mode              = MODE_INIT;
    float still_threshold_rad    = 0.05f;       // ?????????? [rad/s]
    float still_duration_s       = 0.5f;        // ???�r???? [s]
    float still_timer            = 0.0f;
    FilterModeCtrl() {}

    void update(float dt, float gyro_norm)
    {
        switch (mode) {
        case MODE_INIT: still_timer = 0.0f; mode = MODE_TILT_ALIGN; break;
        case MODE_TILT_ALIGN:
            if (gyro_norm < still_threshold_rad) { still_timer += dt; }
            else { still_timer = 0.0f; }
            break;
        case MODE_NAVIGATION: case MODE_FAULT: break;
        }
    }
    void setFault()  { mode = MODE_FAULT; }
    void recover()   { mode = MODE_TILT_ALIGN; still_timer = 0.0f; }
    bool inNav()      const { return mode == MODE_NAVIGATION; }
    bool isAligning() const { return mode == MODE_TILT_ALIGN; }
};

/* =========================================================================
 *  5.  ???????
 * ========================================================================= */

struct ControlBlock {
    InnovationGate    gate_pos, gate_vel, gate_mag, gate_wheel_odom, gate_gravity;
    InnovationGate    gate_zupt, gate_zarut, gate_yaw;
    SensorHealth      sensor;
    FilterModeCtrl    mode_ctrl;
    ControlBlock()
        : gate_pos(5.0f,5), gate_vel(5.0f,5), gate_mag(5.0f,5), gate_wheel_odom(5.0f,5), gate_gravity(5.0f,5)
        , gate_zupt(5.0f,3), gate_zarut(5.0f,3), gate_yaw(4.0f,3) {}
};

} // namespace ekf2
#endif /* EKF2_CONTROL_H_ */
