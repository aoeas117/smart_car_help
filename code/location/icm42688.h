/**********************************************************************************************************************
 * \file icm42688.h
 * \brief TDK ICM-42688-P 6-axis IMU driver (zf_driver SPI, AURIX TC26x).
 *
 * Features:
 *   - SPI up to 24 MHz, auto bank-switching
 *   - Gyro:  +/- 2000 dps, 16-bit
 *   - Accel: +/- 16 g,    18-bit
 *   - ODR:  100 Hz ~ 8 kHz configurable
 *   - Output: delta-angle [rad] + delta-velocity [m/s] (EKF-ready)
 *
 * Dependencies:
 *   - zf_driver_spi.h   (spi_init, spi_write_8bit_registers, spi_read_8bit_registers)
 *   - zf_driver_delay.h (delay_us)
 *   - zf_driver_timer.h (get_us)  -- or STM timer
 *
 * Hardware connection (SPI, 4-wire):
 *   SCLK  -> QSPIx_SCLK
 *   MOSI  -> QSPIx_MOSI
 *   MISO  -> QSPIx_MISO
 *   CS    -> QSPIx_CS (or GPIO)
 *   INT1  -> GPIO (optional, data-ready interrupt)
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef ICM42688_H_
#define ICM42688_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. Register Map (Bank 0)
 * ========================================================================= */

#define IMU_ACC_SAMPLE          (0x00)
#define IMU_GYR_SAMPLE          (0x00)

#define IMU_IIC_ADDR            (0x68)

#define IMU_ACCEL_DATA_XH       (0x1F)
#define IMU_ACCEL_DATA_XL       (0x20)
#define IMU_ACCEL_DATA_YH       (0x21)
#define IMU_ACCEL_DATA_YL       (0x22)
#define IMU_ACCEL_DATA_ZH       (0x23)
#define IMU_ACCEL_DATA_ZL       (0x24)

#define IMU_TEMP_DATAH          (0x1D)
#define IMU_TEMP_DATAL          (0x1E)

#define IMU_GYRO_DATA_XH        (0x25)
#define IMU_GYRO_DATA_XL        (0x26)
#define IMU_GYRO_DATA_YH        (0x27)
#define IMU_GYRO_DATA_YL        (0x28)
#define IMU_GYRO_DATA_ZH        (0x29)
#define IMU_GYRO_DATA_ZL        (0x2A)

#define IMU_XG_ST_DATA          (0x5F)
#define IMU_YG_ST_DATA          (0x60)
#define IMU_ZG_ST_DATA          (0x61)
#define IMU_XA_ST_DATA          (0x3B)
#define IMU_YA_ST_DATA          (0x3C)
#define IMU_ZA_ST_DATA          (0x3D)

#define IMU_DEVICE_CONFIG       (0x11)
#define IMU_DRIVE_CONFIG        (0x13)
#define IMU_INT_CONFIG          (0x14)
#define IMU_INT_CONFIG0         (0x63)
#define IMU_INT_CONFIG1         (0x64)

#define IMU_FIFO_CONFIG         (0x16)
#define IMU_FIFO_CONFIG1        (0x5F)
#define IMU_FIFO_CONFIG2        (0x60)
#define IMU_FIFO_CONFIG3        (0x61)
#define IMU_FIFO_COUNTH         (0x2E)
#define IMU_FIFO_COUNTL         (0x2F)

#define IMU_INTF_CONFIG0        (0x4C)
#define IMU_INTF_CONFIG1        (0x4D)
#define IMU_TMST_CONFIG         (0x54)
#define IMU_FSYNC_CONFIG        (0x62)
#define IMU_PWR_MGMT0           (0x4E)
#define IMU_SELF_TEST_CONFIG    (0x70)
#define IMU_SENSOR_CONFIG0      (0x03)
#define IMU_APEX_CONFIG0        (0x56)
#define IMU_SMD_CONFIG          (0x57)
#define IMU_GYRO_CONFIG0        (0x4F)
#define IMU_GYRO_CONFIG1        (0x51)
#define IMU_ACCEL_CONFIG0       (0x50)
#define IMU_ACCEL_CONFIG1       (0x53)
/* UI 滤波带宽寄存器 —— [7:4]=ACCEL_UI_FILT_BW  [3:0]=GYRO_UI_FILT_BW。
 * 驱动原来把带宽写到 0x51/0x53 的 bit[7:5], 那是 TEMP_FILT_BW 和保留位,
 * 既没配到带宽还清掉了必须保持的滤波阶数。详见 icm42688.c 第 7 节。 */
#define IMU_GYRO_ACCEL_CONFIG0  (0x52)

#define IMU_SIGNAL_PATH_RESET   (0x48)

#define IMU_OFFEST_USER0        (0x77)
#define IMU_OFFEST_USER1        (0x78)
#define IMU_OFFEST_USER2        (0x79)
#define IMU_OFFEST_USER3        (0x7A)
#define IMU_OFFEST_USER4        (0x7B)
#define IMU_OFFEST_USER5        (0x7C)
#define IMU_OFFEST_USER6        (0x7D)
#define IMU_OFFEST_USER7        (0x7E)
#define IMU_OFFEST_USER8        (0x7F)

#define IMU_ACCEL_WOM_X_THR     (0x4A)
#define IMU_ACCEL_WOM_Y_THR     (0x4B)
#define IMU_ACCEL_WOM_Z_THR     (0x4C)


#define IMU_INT_STATUS          (0x2D)


#define IMU_PWR_MGMT0           (0x4E)


#define IMU_WHO_AM_I            (0x75)
#define IMU_ID                  (0x47)

#define IMU_TIMEOUT_COUNT 0x00FF
/* 配置寄存器"写-回读-重试"的最大次数。每次重试之间等 200us,
 * 20 次 = 4ms, 远超手册要求的窗口; 到这个数还写不进去就是硬件/接线问题,
 * 应当报错返回而不是死等 (原来那两个循环没有超时, 失败时静默死锁)。 */
#define IMU_CFG_RETRY_MAX 20u

/* =========================================================================
 * 2. Configuration Constants
 * ========================================================================= */

// ---- Gyro Full-Scale (GYRO_CONFIG0, bits 5:4) ----
typedef enum {
    ICM42688_GYRO_FS_2000  = 0x00,   // +/- 2000 dps  (default)
    ICM42688_GYRO_FS_1000  = 0x01,   // +/- 1000 dps
    ICM42688_GYRO_FS_500   = 0x02,   // +/- 500  dps
    ICM42688_GYRO_FS_250   = 0x03,   // +/- 250  dps
} icm42688_gyro_fs_t;
#define ICM42688_GYRO_SCALE_2000   (2000.0f / 32768.0f)  // [dps/LSB]
#define ICM42688_GYRO_SCALE_1000   (1000.0f / 32768.0f)
#define ICM42688_GYRO_SCALE_500    ( 500.0f / 32768.0f)
#define ICM42688_GYRO_SCALE_250    ( 250.0f / 32768.0f)

// ---- Accel Full-Scale (ACCEL_CONFIG0, bits 5:4) ----
typedef enum {
    ICM42688_ACCEL_FS_16   = 0x00,   // +/- 16 g  (default)
    ICM42688_ACCEL_FS_8    = 0x01,   // +/- 8  g
    ICM42688_ACCEL_FS_4    = 0x02,   // +/- 4  g
    ICM42688_ACCEL_FS_2    = 0x03,   // +/- 2  g
} icm42688_accel_fs_t;
#define ICM42688_ACCEL_SCALE_16    (16.0f / 32768.0f)   // [g/LSB]
#define ICM42688_ACCEL_SCALE_8     ( 8.0f / 32768.0f)
#define ICM42688_ACCEL_SCALE_4     ( 4.0f / 32768.0f)
#define ICM42688_ACCEL_SCALE_2     ( 2.0f / 32768.0f)

// ---- ODR (Output Data Rate) selection ----
typedef enum {
    ICM42688_ODR_32KHZ     = 0x01,
    ICM42688_ODR_16KHZ     = 0x02,
    ICM42688_ODR_8KHZ      = 0x03,
    ICM42688_ODR_4KHZ      = 0x04,
    ICM42688_ODR_2KHZ      = 0x05,
    ICM42688_ODR_1KHZ      = 0x06,   // 1 kHz (default)
    ICM42688_ODR_200HZ     = 0x07,
    ICM42688_ODR_100HZ     = 0x08,
    ICM42688_ODR_50HZ      = 0x09,
    ICM42688_ODR_25HZ      = 0x0A,
    ICM42688_ODR_12_5HZ    = 0x0B,
    ICM42688_ODR_500HZ     = 0x0F,
} icm42688_odr_t;

/* ---- Gyro LPF ----
 * !! 这两组枚举名 (_16KHZ .. _125HZ) 与 ICM-42688-P 的 UI 滤波语义对不上:
 *    真正的 UI 带宽在 GYRO_ACCEL_CONFIG0(0x52), 取值是 ODR 的分频比
 *    (0=ODR/2, 1=ODR/4, ... 7=ODR/40), 不是绝对赫兹。
 *    这两个字段目前 *未被使用* —— 驱动改为直接写 0x52 的默认值 0x11。
 *    要真正开放带宽配置, 需按分频比重新定义枚举并对数据手册核对。 */
// ---- Gyro LPF (LEGACY / UNUSED — see note above) ----
typedef enum {
    ICM42688_GYRO_LPF_16KHZ = 0x00,
    ICM42688_GYRO_LPF_8KHZ  = 0x01,
    ICM42688_GYRO_LPF_4KHZ  = 0x02,
    ICM42688_GYRO_LPF_2KHZ  = 0x03,
    ICM42688_GYRO_LPF_1KHZ  = 0x04,
    ICM42688_GYRO_LPF_500HZ = 0x05,
    ICM42688_GYRO_LPF_250HZ = 0x06,
    ICM42688_GYRO_LPF_125HZ = 0x07,
} icm42688_gyro_lpf_t;

// ---- Accel LPF (ACCEL_CONFIG1, bits 7:5) ----
typedef enum {
    ICM42688_ACCEL_LPF_16KHZ = 0x00,
    ICM42688_ACCEL_LPF_8KHZ  = 0x01,
    ICM42688_ACCEL_LPF_4KHZ  = 0x02,
    ICM42688_ACCEL_LPF_2KHZ  = 0x03,
    ICM42688_ACCEL_LPF_1KHZ  = 0x04,
    ICM42688_ACCEL_LPF_500HZ = 0x05,
    ICM42688_ACCEL_LPF_250HZ = 0x06,
    ICM42688_ACCEL_LPF_125HZ = 0x07,
} icm42688_accel_lpf_t;

// ---- Power Mode (PWR_MGMT0, bits 3:2) ----
typedef enum {
    ICM42688_MODE_SLEEP   = 0x00,
    ICM42688_MODE_STANDBY = 0x01,
    ICM42688_MODE_LN      = 0x03,   // Low-Noise mode (recommended)
} icm42688_mode_t;

/* =========================================================================
 * 3. Configuration Structure
 * ========================================================================= */

typedef struct {
    icm42688_gyro_fs_t   gyro_fs;        // Gyro full-scale
    icm42688_accel_fs_t  accel_fs;       // Accel full-scale
    icm42688_odr_t       odr;            // Output data rate
    icm42688_gyro_lpf_t  gyro_lpf;       // Gyro low-pass filter bandwidth
    icm42688_accel_lpf_t accel_lpf;      // Accel low-pass filter bandwidth
    icm42688_mode_t      mode;           // Power mode (LN recommended)
    bool                  fifo_enable;    // Enable hardware FIFO
    bool                  int_enable;     // Enable data-ready interrupt on INT1
} icm42688_config_t;

/* =========================================================================
 * 4. Raw Data Structure (raw ADC values)
 * ========================================================================= */

typedef struct {
    int16_t gyro_x;          // Gyro raw ADC X [LSB]
    int16_t gyro_y;
    int16_t gyro_z;
    int16_t accel_x;         // Accel raw ADC X [LSB] (upper 16 bits of 18-bit)
    int16_t accel_y;
    int16_t accel_z;
    int16_t temp;            // Temperature raw ADC
    uint8_t int_status;      // Copy of INT_STATUS register
} icm42688_raw_data_t;

/* =========================================================================
 * 5. Physical Data Structure (converted to SI units)
 * ========================================================================= */

typedef struct {
    float gyro_rad[3];       // Angular rate [rad/s]  (body frame, x-forward)
    float accel_ms2[3];      // Specific force [m/s^2] (body frame, x-forward)
    float temp_degc;         // Temperature [degC]
    uint32_t timestamp_us;   // Sample timestamp [us]
} icm42688_phy_data_t;

/* =========================================================================
 * 6. Device Handle
 * ========================================================================= */

typedef struct {
    icm42688_config_t config;
    float gyro_scale;        // [dps/LSB]  computed from full-scale setting
    float accel_scale;       // [g/LSB]    computed from full-scale setting
    float gyro_scale_rad;    // [rad/s/LSB]
    float accel_scale_ms2;   // [m/s^2/LSB]
} icm42688_t;

/* =========================================================================
 * 7. API
 * ========================================================================= */

/**
 * Initialise the ICM-42688 with the given configuration.
 * @param dev     Pointer to device handle (caller-allocated)
 * @param config  Pointer to configuration (NULL = use defaults)
 * @return true on success
 */
bool icm42688_init(icm42688_t* dev, const icm42688_config_t* config);

/**
 * Read one sample of raw sensor data (blocking, ~20 us @ 24 MHz SPI).
 */
bool icm42688_read_raw(const icm42688_t* dev, icm42688_raw_data_t* raw);

/**
 * Convert raw ADC data to physical units.
 */
void icm42688_raw_to_phy(const icm42688_t* dev,
                         const icm42688_raw_data_t* raw,
                         icm42688_phy_data_t* phy);

/**
 * Convenience:  read + convert in one call.
 */
bool icm42688_read_phy(const icm42688_t* dev, icm42688_phy_data_t* phy);

/**
 * Check if new data is ready (via INT_STATUS register).
 */
bool icm42688_data_ready(const icm42688_t* dev);

/**
 * Read temperature in degrees Celsius.
 */
float icm42688_read_temp(const icm42688_t* dev);

/**
 * Put the device into sleep mode (lowest power).
 */
void icm42688_sleep(const icm42688_t* dev);

/**
 * Wake the device from sleep.
 */
void icm42688_wake(const icm42688_t* dev);

/**
 * Get the current ODR in Hz (for computing dt between samples).
 */
float icm42688_get_odr_hz(const icm42688_t* dev);

#ifdef __cplusplus
}
#endif

#endif /* ICM42688_H_ */
