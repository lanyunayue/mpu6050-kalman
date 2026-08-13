/**
 ******************************************************************************
 * @file    mpu6050.h
 * @brief   MPU6050 六轴传感器驱动头文件
 * @author  巫伟鑫
 * @date    2024-07-15
 * @version V1.0.0
 *
 * @details
 * 本文件提供 MPU6050 传感器的驱动接口声明，包括：
 * - 传感器初始化与配置
 * - 加速度计、陀螺仪原始数据读取
 * - 温度传感器数据读取
 * - 低通滤波、量程配置
 *
 * @note
 * - 本驱动采用平台无关设计，移植时需实现 I2C 读写回调函数
 * - 支持 MPU6050 / MPU6000 系列芯片
 ******************************************************************************
 */

#ifndef __MPU6050_H
#define __MPU6050_H

#ifdef __cplusplus
extern "C" {
#endif

/* 包含头文件 ---------------------------------------------------------------*/
#include <stdint.h>

/* 宏定义 -------------------------------------------------------------------*/

/** @defgroup MPU6050 设备地址
  * @{
  */
#define MPU6050_ADDR_AD0_LOW      0x68   /* AD0引脚接地时的7位地址 */
#define MPU6050_ADDR_AD0_HIGH     0x69   /* AD0引脚接VCC时的7位地址 */
#define MPU6050_DEFAULT_ADDR      MPU6050_ADDR_AD0_LOW
/**
  * @}
  */

/** @defgroup MPU6050 寄存器地址
  * @{
  */
#define MPU6050_REG_SMPLRT_DIV    0x19   /* 采样率分频器 */
#define MPU6050_REG_CONFIG        0x1A   /* 配置寄存器（DLPF） */
#define MPU6050_REG_GYRO_CFG      0x1B   /* 陀螺仪配置 */
#define MPU6050_REG_ACCEL_CFG     0x1C   /* 加速度计配置 */
#define MPU6050_REG_FIFO_EN       0x23   /* FIFO 使能 */
#define MPU6050_REG_ACCEL_XOUT_H  0x3B   /* 加速度计X轴高位 */
#define MPU6050_REG_ACCEL_XOUT_L  0x3C
#define MPU6050_REG_ACCEL_YOUT_H  0x3D
#define MPU6050_REG_ACCEL_YOUT_L  0x3E
#define MPU6050_REG_ACCEL_ZOUT_H  0x3F
#define MPU6050_REG_ACCEL_ZOUT_L  0x40
#define MPU6050_REG_TEMP_OUT_H    0x41   /* 温度传感器高位 */
#define MPU6050_REG_TEMP_OUT_L    0x42
#define MPU6050_REG_GYRO_XOUT_H   0x43   /* 陀螺仪X轴高位 */
#define MPU6050_REG_GYRO_XOUT_L   0x44
#define MPU6050_REG_GYRO_YOUT_H   0x45
#define MPU6050_REG_GYRO_YOUT_L   0x46
#define MPU6050_REG_GYRO_ZOUT_H   0x47
#define MPU6050_REG_GYRO_ZOUT_L   0x48
#define MPU6050_REG_PWR_MGMT_1    0x6B   /* 电源管理1 */
#define MPU6050_REG_PWR_MGMT_2    0x6C   /* 电源管理2 */
#define MPU6050_REG_WHO_AM_I      0x75   /* 设备ID */
/**
  * @}
  */

/** @defgroup 加速度计量程配置
  * @{
  */
typedef enum {
    MPU6050_ACCEL_RANGE_2G  = 0x00,   /* ±2g */
    MPU6050_ACCEL_RANGE_4G  = 0x08,   /* ±4g */
    MPU6050_ACCEL_RANGE_8G  = 0x10,   /* ±8g */
    MPU6050_ACCEL_RANGE_16G = 0x18    /* ±16g */
} mpu6050_accel_range_t;
/**
  * @}
  */

/** @defgroup 陀螺仪量程配置
  * @{
  */
typedef enum {
    MPU6050_GYRO_RANGE_250   = 0x00,  /* ±250°/s */
    MPU6050_GYRO_RANGE_500   = 0x08,  /* ±500°/s */
    MPU6050_GYRO_RANGE_1000  = 0x10,  /* ±1000°/s */
    MPU6050_GYRO_RANGE_2000  = 0x18   /* ±2000°/s */
} mpu6050_gyro_range_t;
/**
  * @}
  */

/** @defgroup 数字低通滤波(DLPF)配置
  * @{
  */
typedef enum {
    MPU6050_DLPF_BW_260_HZ   = 0x00,  /* 加速度:260Hz, 陀螺仪:256Hz */
    MPU6050_DLPF_BW_184_HZ   = 0x01,  /* 加速度:184Hz, 陀螺仪:188Hz */
    MPU6050_DLPF_BW_94_HZ    = 0x02,  /* 加速度:94Hz, 陀螺仪:98Hz */
    MPU6050_DLPF_BW_44_HZ    = 0x03,  /* 加速度:44Hz, 陀螺仪:42Hz */
    MPU6050_DLPF_BW_21_HZ    = 0x04,  /* 加速度:21Hz, 陀螺仪:20Hz */
    MPU6050_DLPF_BW_10_HZ    = 0x05,  /* 加速度:10Hz, 陀螺仪:10Hz */
    MPU6050_DLPF_BW_5_HZ     = 0x06   /* 加速度:5Hz, 陀螺仪:5Hz */
} mpu6050_dlpf_t;
/**
  * @}
  */

/** @defgroup 时钟源配置
  * @{
  */
typedef enum {
    MPU6050_CLK_INTERNAL     = 0x00,  /* 内部 8MHz 振荡器 */
    MPU6050_CLK_PLL_X_GYRO   = 0x01,  /* PLL 参考 X 轴陀螺仪 */
    MPU6050_CLK_PLL_Y_GYRO   = 0x02,  /* PLL 参考 Y 轴陀螺仪 */
    MPU6050_CLK_PLL_Z_GYRO   = 0x03,  /* PLL 参考 Z 轴陀螺仪 */
    MPU6050_CLK_PLL_EXT_32K  = 0x04,  /* PLL 参考外部 32.768kHz */
    MPU6050_CLK_PLL_EXT_19M  = 0x05,  /* PLL 参考外部 19.2MHz */
    MPU6050_CLK_STOP         = 0x07   /* 关闭时钟（休眠模式） */
} mpu6050_clk_source_t;
/**
  * @}
  */

/* 类型定义 -----------------------------------------------------------------*/

/**
 * @brief MPU6050 原始数据结构体
 */
typedef struct {
    int16_t accel_x;   /* 加速度计 X 轴原始数据 */
    int16_t accel_y;   /* 加速度计 Y 轴原始数据 */
    int16_t accel_z;   /* 加速度计 Z 轴原始数据 */
    int16_t gyro_x;    /* 陀螺仪 X 轴原始数据 */
    int16_t gyro_y;    /* 陀螺仪 Y 轴原始数据 */
    int16_t gyro_z;    /* 陀螺仪 Z 轴原始数据 */
    int16_t temp;      /* 温度原始数据 */
} mpu6050_raw_data_t;

/**
 * @brief MPU6050 物理量数据结构体（已转换为实际单位）
 */
typedef struct {
    float accel_x_g;    /* 加速度计 X 轴 (g) */
    float accel_y_g;    /* 加速度计 Y 轴 (g) */
    float accel_z_g;    /* 加速度计 Z 轴 (g) */
    float gyro_x_dps;   /* 陀螺仪 X 轴 (°/s) */
    float gyro_y_dps;   /* 陀螺仪 Y 轴 (°/s) */
    float gyro_z_dps;   /* 陀螺仪 Z 轴 (°/s) */
    float temperature;  /* 温度 (℃) */
} mpu6050_data_t;

/**
 * @brief 陀螺仪零偏校准值结构体
 */
typedef struct {
    float gyro_x_offset;  /* X轴零偏 (°/s) */
    float gyro_y_offset;  /* Y轴零偏 (°/s) */
    float gyro_z_offset;  /* Z轴零偏 (°/s) */
} mpu6050_gyro_offset_t;

/**
 * @brief I2C 读写回调函数类型
 * @param dev_addr  设备地址（7位）
 * @param reg_addr  寄存器地址
 * @param data      数据缓冲区指针
 * @param len       数据长度
 * @return 0: 成功, 其他: 失败
 */
typedef int8_t (*mpu6050_i2c_write_t)(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
typedef int8_t (*mpu6050_i2c_read_t)(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);

/**
 * @brief MPU6050 设备句柄结构体
 */
typedef struct {
    uint8_t                   dev_addr;       /* 设备地址 */
    mpu6050_accel_range_t     accel_range;    /* 加速度计量程 */
    mpu6050_gyro_range_t      gyro_range;     /* 陀螺仪量程 */
    mpu6050_i2c_write_t       i2c_write;      /* I2C 写回调 */
    mpu6050_i2c_read_t        i2c_read;       /* I2C 读回调 */
    mpu6050_gyro_offset_t     gyro_offset;    /* 陀螺仪零偏 */
    float                     accel_sensitivity;  /* 加速度计灵敏度 (LSB/g) */
    float                     gyro_sensitivity;   /* 陀螺仪灵敏度 (LSB/(°/s)) */
} mpu6050_t;

/* 函数声明 -----------------------------------------------------------------*/

/**
 * @brief  初始化 MPU6050 传感器
 * @param  mpu        MPU6050 设备句柄指针
 * @param  dev_addr   设备地址（7位）
 * @param  i2c_write  I2C 写回调函数
 * @param  i2c_read   I2C 读回调函数
 * @return 0: 成功, -1: 设备未找到, -2: 配置失败
 */
int8_t mpu6050_init(mpu6050_t *mpu, uint8_t dev_addr,
                    mpu6050_i2c_write_t i2c_write,
                    mpu6050_i2c_read_t i2c_read);

/**
 * @brief  设置加速度计量程
 * @param  mpu    MPU6050 设备句柄指针
 * @param  range  量程枚举值
 * @return 0: 成功, -1: 失败
 */
int8_t mpu6050_set_accel_range(mpu6050_t *mpu, mpu6050_accel_range_t range);

/**
 * @brief  设置陀螺仪量程
 * @param  mpu    MPU6050 设备句柄指针
 * @param  range  量程枚举值
 * @return 0: 成功, -1: 失败
 */
int8_t mpu6050_set_gyro_range(mpu6050_t *mpu, mpu6050_gyro_range_t range);

/**
 * @brief  设置数字低通滤波带宽
 * @param  mpu  MPU6050 设备句柄指针
 * @param  dlpf DLPF 配置枚举值
 * @return 0: 成功, -1: 失败
 */
int8_t mpu6050_set_dlpf(mpu6050_t *mpu, mpu6050_dlpf_t dlpf);

/**
 * @brief  设置采样率分频
 * @param  mpu       MPU6050 设备句柄指针
 * @param  divider   分频值 (0-255)，采样率 = 陀螺仪输出速率 / (1 + divider)
 * @return 0: 成功, -1: 失败
 */
int8_t mpu6050_set_sample_rate_divider(mpu6050_t *mpu, uint8_t divider);

/**
 * @brief  设置时钟源
 * @param  mpu       MPU6050 设备句柄指针
 * @param  clk_src   时钟源枚举值
 * @return 0: 成功, -1: 失败
 */
int8_t mpu6050_set_clock_source(mpu6050_t *mpu, mpu6050_clk_source_t clk_src);

/**
 * @brief  读取 MPU6050 原始数据
 * @param  mpu   MPU6050 设备句柄指针
 * @param  raw   原始数据结构体指针
 * @return 0: 成功, -1: 失败
 */
int8_t mpu6050_read_raw(mpu6050_t *mpu, mpu6050_raw_data_t *raw);

/**
 * @brief  读取 MPU6050 物理量数据（自动转换单位）
 * @param  mpu   MPU6050 设备句柄指针
 * @param  data  物理量数据结构体指针
 * @return 0: 成功, -1: 失败
 */
int8_t mpu6050_read_data(mpu6050_t *mpu, mpu6050_data_t *data);

/**
 * @brief  陀螺仪零偏校准
 * @param  mpu              MPU6050 设备句柄指针
 * @param  samples          采样次数（建议 500~2000）
 * @param  offset           输出的零偏校准值指针
 * @return 0: 成功, -1: 失败
 * @note   校准时请保持传感器静止
 */
int8_t mpu6050_calibrate_gyro(mpu6050_t *mpu, uint16_t samples,
                              mpu6050_gyro_offset_t *offset);

/**
 * @brief  读取设备 ID（WHO_AM_I 寄存器）
 * @param  mpu       MPU6050 设备句柄指针
 * @param  device_id 输出的设备 ID 指针
 * @return 0: 成功, -1: 失败
 */
int8_t mpu6050_get_device_id(mpu6050_t *mpu, uint8_t *device_id);

/**
 * @brief  软件复位 MPU6050
 * @param  mpu  MPU6050 设备句柄指针
 * @return 0: 成功, -1: 失败
 */
int8_t mpu6050_reset(mpu6050_t *mpu);

/**
 * @brief  设置休眠模式
 * @param  mpu     MPU6050 设备句柄指针
 * @param  enable  1: 进入休眠, 0: 退出休眠
 * @return 0: 成功, -1: 失败
 */
int8_t mpu6050_set_sleep(mpu6050_t *mpu, uint8_t enable);

#ifdef __cplusplus
}
#endif

#endif /* __MPU6050_H */
