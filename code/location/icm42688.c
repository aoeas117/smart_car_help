/**********************************************************************************************************************

 * \file icm42688.c

  * SPI读写细节参考项目目录 icm42688.c.tmp 参考实现:

 *

  *   - 批量读取加速度计/陀螺仪/温度数据

  * 外部接口保持 user/icm42688.h 的函数签名不变.

  *   - spi_write_8bit_register 写入寄存器

  *   - spi_read_8bit_registers 读取字节

  *   - 批量读取加速度计/陀螺仪/温度数据

 *

  * 外部接口保持 user/icm42688.h 的函数签名不变.

 *

 * \copyright BSD 3-Clause

 *********************************************************************************************************************/



#include "icm42688.h"

#include "zf_driver_spi.h"

#include "zf_driver_delay.h"

#include "zf_driver_timer.h"

#include "zf_driver_gpio.h"

#include <string.h>

#include <math.h>



#ifndef M_PI

#define M_PI 3.14159265358979323846

#endif



#define SPI_N           SPI_1

#define SPI_BAUD        10000000u

#define SCK_PIN         SPI1_SCLK_P11_6

#define MOSI_PIN        SPI1_MOSI_P11_9

#define MISO_PIN        SPI1_MISO_P11_3

#define CS_PIN          P11_2





#define CS_LOW()        gpio_low(CS_PIN)    /* 拉低片选 */

#define CS_HIGH()       gpio_high(CS_PIN)   /* 拉高片选 */



/** 写入寄存器: CS拉低 -> 写地址+数据 -> CS拉高 */

static void write_reg(uint8_t reg, uint8_t data)

{

    CS_LOW();

    spi_write_8bit_register(SPI_N, reg, data);

    CS_HIGH();

}



/** 读取寄存器: CS拉低 -> 发送地址(读标志位) -> 读1字节 -> CS拉高 */

static uint8_t read_reg(uint8_t reg)

{

    uint8_t buf[2] = {0};

    CS_LOW();

    spi_read_8bit_registers(SPI_N, reg | 0x80, buf, 1);

    CS_HIGH();

    return buf[0];

}



/** 批量读取: CS拉低 -> 发送地址(读标志位) -> 读len字节 -> CS拉高 */

static void read_regs(uint8_t reg, uint8_t* data, uint32_t len)

{

    CS_LOW();

    spi_read_8bit_registers(SPI_N, reg | 0x80, data, len);

    CS_HIGH();

}



/** 加速度计量程: 返回 [g/LSB] */

static float accel_scale_g(icm42688_accel_fs_t fs)

{

    switch (fs) {

        case ICM42688_ACCEL_FS_2:  return ICM42688_ACCEL_SCALE_2;

        case ICM42688_ACCEL_FS_4:  return ICM42688_ACCEL_SCALE_4;

        case ICM42688_ACCEL_FS_8:  return ICM42688_ACCEL_SCALE_8;

        default:                    return ICM42688_ACCEL_SCALE_16;

    }

}



/** 陀螺仪量程: 返回 [dps/LSB] */

static float gyro_scale_dps(icm42688_gyro_fs_t fs)

{

    switch (fs) {

        case ICM42688_GYRO_FS_250:  return ICM42688_GYRO_SCALE_250;

        case ICM42688_GYRO_FS_500:  return ICM42688_GYRO_SCALE_500;

        case ICM42688_GYRO_FS_1000: return ICM42688_GYRO_SCALE_1000;

        default:                     return ICM42688_GYRO_SCALE_2000;

    }

}



/** 输出数据率: 返回 [Hz] */

static float odr_hz(icm42688_odr_t odr)

{

    switch (odr) {

        case ICM42688_ODR_32KHZ:  return 32000.0f;

        case ICM42688_ODR_16KHZ:  return 16000.0f;

        case ICM42688_ODR_8KHZ:   return 8000.0f;

        case ICM42688_ODR_4KHZ:   return 4000.0f;

        case ICM42688_ODR_2KHZ:   return 2000.0f;

        case ICM42688_ODR_1KHZ:   return 1000.0f;

        case ICM42688_ODR_500HZ:  return 500.0f;

        case ICM42688_ODR_200HZ:  return 200.0f;

        case ICM42688_ODR_100HZ:  return 100.0f;

        case ICM42688_ODR_50HZ:   return 50.0f;

        case ICM42688_ODR_25HZ:   return 25.0f;

        case ICM42688_ODR_12_5HZ: return 12.5f;

        default:                  return 1000.0f;

    }

}



/* =====================================================================

  * 默认配置

 * ===================================================================== */



static const icm42688_config_t kDefaultConfig = {

    .gyro_fs     = ICM42688_GYRO_FS_2000,

    .accel_fs    = ICM42688_ACCEL_FS_16,

    .odr         = ICM42688_ODR_1KHZ,

    .gyro_lpf    = ICM42688_GYRO_LPF_250HZ,

    .accel_lpf   = ICM42688_ACCEL_LPF_250HZ,

    .mode        = ICM42688_MODE_LN,

    .fifo_enable = false,

    .int_enable  = false,

};



bool icm42688_init(icm42688_t* dev, const icm42688_config_t* config)

{

    uint8_t whoami;

    uint16_t timeout;



    /* 检查输入 */

    if (!dev) return false;



    /* 获取初始配置 */

    if (config) dev->config = *config;

    else        dev->config = kDefaultConfig;



    /* 1.等待上电 */

    system_delay_ms(20);



    /* 2. SPI + GPIO */

    spi_init(SPI_N, SPI_MODE0, SPI_BAUD, SCK_PIN, MOSI_PIN, MISO_PIN, SPI_CS_NULL);

    gpio_init(CS_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);



    /* 3. 自检 */

    whoami  = 0;

    timeout = 0;

    while (whoami != IMU_ID)

    {

        if (++timeout > IMU_TIMEOUT_COUNT) return false;

        whoami = read_reg(IMU_WHO_AM_I);

        system_delay_ms(10);

        printf("who am I is:[%d]\r\n",whoami);

    }



    /* 4. IMU配置写入 */

    write_reg(IMU_DEVICE_CONFIG, 0x01);

    system_delay_ms(20);



    /* 5.IMU使能 */

    write_reg(IMU_PWR_MGMT0, 0x0F);



    /* 6. 配置陀螺仪 */

    {

        uint8_t g0 = ((dev->config.gyro_fs & 0x03) << 5)

                   |  (dev->config.odr    & 0x0F);

        write_reg(IMU_GYRO_CONFIG0, g0);

        while (read_reg(IMU_GYRO_CONFIG0) != g0)

            write_reg(IMU_GYRO_CONFIG0, g0);

        write_reg(IMU_GYRO_CONFIG1, (dev->config.gyro_lpf & 0x07) << 5);

    }



    /* 7.配置加速度计 */

    {

        uint8_t a0 = ((dev->config.accel_fs & 0x03) << 5)

                   |  (dev->config.odr     & 0x0F);

        write_reg(IMU_ACCEL_CONFIG0, a0);

        while (read_reg(IMU_ACCEL_CONFIG0) != a0)

            write_reg(IMU_ACCEL_CONFIG0, a0);

        write_reg(IMU_ACCEL_CONFIG1, (dev->config.accel_lpf & 0x07) << 5);

    }



    /* 8.获取比例因数 */

    dev->gyro_scale      = gyro_scale_dps(dev->config.gyro_fs);

    dev->accel_scale     = accel_scale_g(dev->config.accel_fs);

    dev->gyro_scale_rad  = dev->gyro_scale * (float)(M_PI / 180.0);

    dev->accel_scale_ms2 = dev->accel_scale * 9.80665f;



    return true;

}



/* =====================================================================

 /** 陀螺仪量程: 返回 [dps/LSB] */

 *

  * ICM-42688-P 寄存器映射 (H-L-H-L, 低位在低地址):

 *   0x1F=ACCEL_X_H  0x20=ACCEL_X_L

 *   0x21=ACCEL_Y_H  0x22=ACCEL_Y_L

 *   0x23=ACCEL_Z_H  0x24=ACCEL_Z_L

 *   0x25=GYRO_X_H   0x26=GYRO_X_L

 *   0x27=GYRO_Y_H   0x28=GYRO_Y_L

 *   0x29=GYRO_Z_H   0x2A=GYRO_Z_L

 *   0x1D=TEMP_H     0x1E=TEMP_L

 * ===================================================================== */



bool icm42688_read_raw(const icm42688_t* dev, icm42688_raw_data_t* raw)

{

    uint8_t buf[6];



    if (!dev || !raw) return false;



    /** 加速度计量程: 返回 [g/LSB] */

    read_regs(IMU_ACCEL_DATA_XH, buf, 6);

    raw->accel_x = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);

    raw->accel_y = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);

    raw->accel_z = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);



    /** 陀螺仪量程: 返回 [dps/LSB] */

    read_regs(IMU_GYRO_DATA_XH, buf, 6);

    raw->gyro_x  = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);

    raw->gyro_y  = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);

    raw->gyro_z  = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);



        /* 温度: 从TEMP_DATAH(0x1D)读2字节 */

    {

        uint8_t tbuf[2];

        read_regs(IMU_TEMP_DATAH, tbuf, 2);

        raw->temp = (int16_t)(((uint16_t)tbuf[0] << 8) | tbuf[1]);

    }



    raw->int_status = 0;

    return true;

}



/* =====================================================================

  * 原始数据转换 -- ADC值转换为物理量 (SI单位)

 * ===================================================================== */



void icm42688_raw_to_phy(const icm42688_t* dev,

                         const icm42688_raw_data_t* raw,

                         icm42688_phy_data_t* phy)

{

    if (!dev || !raw || !phy) return;



        /* 陀螺仪: LSB -> rad/s */

    phy->gyro_rad[0]   = raw->gyro_x  * dev->gyro_scale_rad;

    phy->gyro_rad[1]   = raw->gyro_y  * dev->gyro_scale_rad;

    phy->gyro_rad[2]   = raw->gyro_z  * dev->gyro_scale_rad;



        /* 加速度计: LSB -> m/s^2 */

    phy->accel_ms2[0]  = raw->accel_x * dev->accel_scale_ms2;

    phy->accel_ms2[1]  = raw->accel_y * dev->accel_scale_ms2;

    phy->accel_ms2[2]  = raw->accel_z * dev->accel_scale_ms2;



        /* 温度: T[degC] = TEMP / 132.48 + 25.0 */

    phy->temp_degc     = (float)raw->temp / 132.48f + 25.0f;



        /* 时间戳(微秒) */

    phy->timestamp_us  = system_getval_us();

}



/* =====================================================================

  * 便捷接口

 * ===================================================================== */



bool icm42688_read_phy(const icm42688_t* dev, icm42688_phy_data_t* phy)

{

    icm42688_raw_data_t raw;

    return icm42688_read_raw(dev, &raw)

        ? (icm42688_raw_to_phy(dev, &raw, phy), true) : false;

}



bool icm42688_data_ready(const icm42688_t* dev)

{

    if (!dev) return false;

    return (read_reg(IMU_INT_STATUS) & 0x08) != 0;  /* bit3 = Data Ready */

}



float icm42688_read_temp(const icm42688_t* dev)

{

    uint8_t tbuf[2];

    if (!dev) return -273.0f;

    read_regs(IMU_TEMP_DATAH, tbuf, 2);

    return (float)((int16_t)(((uint16_t)tbuf[0] << 8) | tbuf[1])) / 132.48f + 25.0f;

}



/* =====================================================================

  * 电源管理

 * ===================================================================== */



void icm42688_sleep(const icm42688_t* dev)

{

    if (!dev) return;

        write_reg(IMU_PWR_MGMT0, 0x00);  /* 全部关闭, 进入睡眠 */

}



void icm42688_wake(const icm42688_t* dev)

{

    if (!dev) return;

        write_reg(IMU_PWR_MGMT0, 0x0F);  /* LN模式, 全部使能 */

    system_delay_us(200);

}



/* =====================================================================

  * 查询接口

 * ===================================================================== */



float icm42688_get_odr_hz(const icm42688_t* dev)

{

    if (!dev) return 1000.0f;

    return odr_hz(dev->config.odr);

}

