/**
 ******************************************************************************
 * @file    mpu6050.c
 * @brief   MPU6050 六轴传感器驱动实现
 * @author  巫伟鑫
 * @date    2024-07-15
 * @version V1.0.0
 *
 * @details
 * 本文件实现 MPU6050 传感器的所有驱动功能，采用平台无关设计，
 * 通过 I2C 读写回调函数与底层硬件解耦，方便移植到任意 MCU 平台。
 *
 * @note
 * - 使用前请确保已正确实现 I2C 读写回调函数
 * - 温度计算公式: Temp(C) = Temp_raw / 340 + 36.53
 ******************************************************************************
 */

#include "mpu6050.h"
#include <string.h>

/* 私有宏定义 ---------------------------------------------------------------*/

/** @defgroup 温度传感器相关常量
  * @{
  */
#define MPU6050_TEMP_SENSITIVITY     340.0f   /* 温度灵敏度 (LSB/℃) */
#define MPU6050_TEMP_OFFSET          36.53f   /* 温度偏移量 (℃) */
/**
  * @}
  */

/** @defgroup 加速度计灵敏度 (LSB/g)
  * @{
  */
#define MPU6050_ACCEL_SENS_2G        16384.0f
#define MPU6050_ACCEL_SENS_4G        8192.0f
#define MPU6050_ACCEL_SENS_8G        4096.0f
#define MPU6050_ACCEL_SENS_16G       2048.0f
/**
  * @}
  */

/** @defgroup 陀螺仪灵敏度 (LSB/(°/s))
  * @{
  */
#define MPU6050_GYRO_SENS_250        131.0f
#define MPU6050_GYRO_SENS_500        65.5f
#define MPU6050_GYRO_SENS_1000       32.8f
#define MPU6050_GYRO_SENS_2000       16.4f
/**
  * @}
  */

/* 私有函数声明 -------------------------------------------------------------*/
static int8_t mpu6050_write_reg(mpu6050_t *mpu, uint8_t reg, uint8_t value);
static int8_t mpu6050_read_reg(mpu6050_t *mpu, uint8_t reg, uint8_t *value);
static int8_t mpu6050_read_regs(mpu6050_t *mpu, uint8_t reg, uint8_t *buf, uint16_t len);
static void mpu6050_update_sensitivity(mpu6050_t *mpu);

/* 函数实现 -----------------------------------------------------------------*/

/**
 * @brief  写单个寄存器
 * @param  mpu    MPU6050 设备句柄
 * @param  reg    寄存器地址
 * @param  value  要写入的值
 * @return 0: 成功, -1: 失败
 */
static int8_t mpu6050_write_reg(mpu6050_t *mpu, uint8_t reg, uint8_t value)
{
    if (mpu == NULL || mpu->i2c_write == NULL) {
        return -1;
    }
    return mpu->i2c_write(mpu->dev_addr, reg, &value, 1);
}

/**
 * @brief  读单个寄存器
 * @param  mpu    MPU6050 设备句柄
 * @param  reg    寄存器地址
 * @param  value  读取值存储指针
 * @return 0: 成功, -1: 失败
 */
static int8_t mpu6050_read_reg(mpu6050_t *mpu, uint8_t reg, uint8_t *value)
{
    if (mpu == NULL || mpu->i2c_read == NULL) {
        return -1;
    }
    return mpu->i2c_read(mpu->dev_addr, reg, value, 1);
}

/**
 * @brief  连续读多个寄存器
 * @param  mpu  MPU6050 设备句柄
 * @param  reg  起始寄存器地址
 * @param  buf  数据缓冲区
 * @param  len  读取长度
 * @return 0: 成功, -1: 失败
 */
static int8_t mpu6050_read_regs(mpu6050_t *mpu, uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (mpu == NULL || mpu->i2c_read == NULL) {
        return -1;
    }
    return mpu->i2c_read(mpu->dev_addr, reg, buf, len);
}

/**
 * @brief  更新灵敏度系数（量程改变后调用）
 * @param  mpu  MPU6050 设备句柄
 */
static void mpu6050_update_sensitivity(mpu6050_t *mpu)
{
    /* 根据当前加速度计量程设置灵敏度 */
    switch (mpu->accel_range) {
        case MPU6050_ACCEL_RANGE_2G:
            mpu->accel_sensitivity = MPU6050_ACCEL_SENS_2G;
            break;
        case MPU6050_ACCEL_RANGE_4G:
            mpu->accel_sensitivity = MPU6050_ACCEL_SENS_4G;
            break;
        case MPU6050_ACCEL_RANGE_8G:
            mpu->accel_sensitivity = MPU6050_ACCEL_SENS_8G;
            break;
        case MPU6050_ACCEL_RANGE_16G:
            mpu->accel_sensitivity = MPU6050_ACCEL_SENS_16G;
            break;
        default:
            mpu->accel_sensitivity = MPU6050_ACCEL_SENS_2G;
            break;
    }

    /* 根据当前陀螺仪量程设置灵敏度 */
    switch (mpu->gyro_range) {
        case MPU6050_GYRO_RANGE_250:
            mpu->gyro_sensitivity = MPU6050_GYRO_SENS_250;
            break;
        case MPU6050_GYRO_RANGE_500:
            mpu->gyro_sensitivity = MPU6050_GYRO_SENS_500;
            break;
        case MPU6050_GYRO_RANGE_1000:
            mpu->gyro_sensitivity = MPU6050_GYRO_SENS_1000;
            break;
        case MPU6050_GYRO_RANGE_2000:
            mpu->gyro_sensitivity = MPU6050_GYRO_SENS_2000;
            break;
        default:
            mpu->gyro_sensitivity = MPU6050_GYRO_SENS_250;
            break;
    }
}

/**
 * @brief  初始化 MPU6050 传感器
 */
int8_t mpu6050_init(mpu6050_t *mpu, uint8_t dev_addr,
                    mpu6050_i2c_write_t i2c_write,
                    mpu6050_i2c_read_t i2c_read)
{
    uint8_t device_id = 0;
    int8_t ret;

    /* 参数检查 */
    if (mpu == NULL || i2c_write == NULL || i2c_read == NULL) {
        return -1;
    }

    /* 初始化设备句柄 */
    memset(mpu, 0, sizeof(mpu6050_t));
    mpu->dev_addr  = dev_addr;
    mpu->i2c_write = i2c_write;
    mpu->i2c_read  = i2c_read;
    mpu->accel_range = MPU6050_ACCEL_RANGE_2G;
    mpu->gyro_range  = MPU6050_GYRO_RANGE_250;

    /* 读取设备 ID，验证芯片是否连接正常 */
    ret = mpu6050_get_device_id(mpu, &device_id);
    if (ret != 0 || device_id != 0x68) {
        return -1;  /* 设备未找到或通信失败 */
    }

    /* 软件复位，恢复默认配置 */
    ret = mpu6050_reset(mpu);
    if (ret != 0) {
        return -2;
    }

    /* 配置时钟源为 X 轴陀螺仪 PLL（比内部时钟精度更高） */
    ret = mpu6050_set_clock_source(mpu, MPU6050_CLK_PLL_X_GYRO);
    if (ret != 0) {
        return -2;
    }

    /* 设置默认 DLPF 带宽 */
    ret = mpu6050_set_dlpf(mpu, MPU6050_DLPF_BW_44_HZ);
    if (ret != 0) {
        return -2;
    }

    /* 设置默认采样率分频（采样率 = 1kHz / (1+4) = 200Hz） */
    ret = mpu6050_set_sample_rate_divider(mpu, 4);
    if (ret != 0) {
        return -2;
    }

    /* 设置默认加速度计量程 */
    ret = mpu6050_set_accel_range(mpu, MPU6050_ACCEL_RANGE_2G);
    if (ret != 0) {
        return -2;
    }

    /* 设置默认陀螺仪量程 */
    ret = mpu6050_set_gyro_range(mpu, MPU6050_GYRO_RANGE_250);
    if (ret != 0) {
        return -2;
    }

    /* 更新灵敏度系数 */
    mpu6050_update_sensitivity(mpu);

    return 0;
}

/**
 * @brief  设置加速度计量程
 */
int8_t mpu6050_set_accel_range(mpu6050_t *mpu, mpu6050_accel_range_t range)
{
    int8_t ret;
    uint8_t reg_val;

    if (mpu == NULL) {
        return -1;
    }

    /* 先读取当前寄存器值 */
    ret = mpu6050_read_reg(mpu, MPU6050_REG_ACCEL_CFG, &reg_val);
    if (ret != 0) {
        return -1;
    }

    /* 清除量程位（bit4-bit3），设置新值 */
    reg_val &= ~(0x18);
    reg_val |= (uint8_t)range;

    ret = mpu6050_write_reg(mpu, MPU6050_REG_ACCEL_CFG, reg_val);
    if (ret != 0) {
        return -1;
    }

    /* 更新句柄中的量程和灵敏度 */
    mpu->accel_range = range;
    mpu6050_update_sensitivity(mpu);

    return 0;
}

/**
 * @brief  设置陀螺仪量程
 */
int8_t mpu6050_set_gyro_range(mpu6050_t *mpu, mpu6050_gyro_range_t range)
{
    int8_t ret;
    uint8_t reg_val;

    if (mpu == NULL) {
        return -1;
    }

    /* 先读取当前寄存器值 */
    ret = mpu6050_read_reg(mpu, MPU6050_REG_GYRO_CFG, &reg_val);
    if (ret != 0) {
        return -1;
    }

    /* 清除量程位（bit4-bit3），设置新值 */
    reg_val &= ~(0x18);
    reg_val |= (uint8_t)range;

    ret = mpu6050_write_reg(mpu, MPU6050_REG_GYRO_CFG, reg_val);
    if (ret != 0) {
        return -1;
    }

    /* 更新句柄中的量程和灵敏度 */
    mpu->gyro_range = range;
    mpu6050_update_sensitivity(mpu);

    return 0;
}

/**
 * @brief  设置数字低通滤波带宽
 */
int8_t mpu6050_set_dlpf(mpu6050_t *mpu, mpu6050_dlpf_t dlpf)
{
    int8_t ret;
    uint8_t reg_val;

    if (mpu == NULL) {
        return -1;
    }

    /* 先读取当前寄存器值 */
    ret = mpu6050_read_reg(mpu, MPU6050_REG_CONFIG, &reg_val);
    if (ret != 0) {
        return -1;
    }

    /* 清除 DLPF 位（bit2-bit0），设置新值 */
    reg_val &= ~(0x07);
    reg_val |= (uint8_t)dlpf;

    return mpu6050_write_reg(mpu, MPU6050_REG_CONFIG, reg_val);
}

/**
 * @brief  设置采样率分频
 */
int8_t mpu6050_set_sample_rate_divider(mpu6050_t *mpu, uint8_t divider)
{
    if (mpu == NULL) {
        return -1;
    }
    return mpu6050_write_reg(mpu, MPU6050_REG_SMPLRT_DIV, divider);
}

/**
 * @brief  设置时钟源
 */
int8_t mpu6050_set_clock_source(mpu6050_t *mpu, mpu6050_clk_source_t clk_src)
{
    int8_t ret;
    uint8_t reg_val;

    if (mpu == NULL) {
        return -1;
    }

    /* 先读取当前寄存器值 */
    ret = mpu6050_read_reg(mpu, MPU6050_REG_PWR_MGMT_1, &reg_val);
    if (ret != 0) {
        return -1;
    }

    /* 清除时钟源位（bit2-bit0），设置新值 */
    reg_val &= ~(0x07);
    reg_val |= (uint8_t)clk_src;

    return mpu6050_write_reg(mpu, MPU6050_REG_PWR_MGMT_1, reg_val);
}

/**
 * @brief  读取 MPU6050 原始数据
 */
int8_t mpu6050_read_raw(mpu6050_t *mpu, mpu6050_raw_data_t *raw)
{
    int8_t ret;
    uint8_t buf[14];  /* 加速度(6) + 温度(2) + 陀螺仪(6) = 14字节 */

    if (mpu == NULL || raw == NULL) {
        return -1;
    }

    /* 连续读取 14 个寄存器（从 ACCEL_XOUT_H 开始） */
    ret = mpu6050_read_regs(mpu, MPU6050_REG_ACCEL_XOUT_H, buf, 14);
    if (ret != 0) {
        return -1;
    }

    /* 组合高、低字节（大端模式） */
    raw->accel_x = (int16_t)((buf[0]  << 8) | buf[1]);
    raw->accel_y = (int16_t)((buf[2]  << 8) | buf[3]);
    raw->accel_z = (int16_t)((buf[4]  << 8) | buf[5]);
    raw->temp    = (int16_t)((buf[6]  << 8) | buf[7]);
    raw->gyro_x  = (int16_t)((buf[8]  << 8) | buf[9]);
    raw->gyro_y  = (int16_t)((buf[10] << 8) | buf[11]);
    raw->gyro_z  = (int16_t)((buf[12] << 8) | buf[13]);

    return 0;
}

/**
 * @brief  读取 MPU6050 物理量数据（自动转换单位）
 */
int8_t mpu6050_read_data(mpu6050_t *mpu, mpu6050_data_t *data)
{
    int8_t ret;
    mpu6050_raw_data_t raw;

    if (mpu == NULL || data == NULL) {
        return -1;
    }

    /* 先读取原始数据 */
    ret = mpu6050_read_raw(mpu, &raw);
    if (ret != 0) {
        return -1;
    }

    /* 加速度计转换为 g 值 */
    data->accel_x_g = (float)raw.accel_x / mpu->accel_sensitivity;
    data->accel_y_g = (float)raw.accel_y / mpu->accel_sensitivity;
    data->accel_z_g = (float)raw.accel_z / mpu->accel_sensitivity;

    /* 陀螺仪转换为 °/s，并减去零偏 */
    data->gyro_x_dps = (float)raw.gyro_x / mpu->gyro_sensitivity - mpu->gyro_offset.gyro_x_offset;
    data->gyro_y_dps = (float)raw.gyro_y / mpu->gyro_sensitivity - mpu->gyro_offset.gyro_y_offset;
    data->gyro_z_dps = (float)raw.gyro_z / mpu->gyro_sensitivity - mpu->gyro_offset.gyro_z_offset;

    /* 温度转换为摄氏度 */
    data->temperature = (float)raw.temp / MPU6050_TEMP_SENSITIVITY + MPU6050_TEMP_OFFSET;

    return 0;
}

/**
 * @brief  陀螺仪零偏校准
 */
int8_t mpu6050_calibrate_gyro(mpu6050_t *mpu, uint16_t samples,
                              mpu6050_gyro_offset_t *offset)
{
    int8_t ret;
    int32_t sum_x = 0, sum_y = 0, sum_z = 0;
    uint16_t i;
    mpu6050_raw_data_t raw;

    if (mpu == NULL || offset == NULL || samples == 0) {
        return -1;
    }

    /* 累积采样数据 */
    for (i = 0; i < samples; i++) {
        ret = mpu6050_read_raw(mpu, &raw);
        if (ret != 0) {
            return -1;
        }
        sum_x += raw.gyro_x;
        sum_y += raw.gyro_y;
        sum_z += raw.gyro_z;
    }

    /* 计算平均值作为零偏（转换为 °/s 单位） */
    offset->gyro_x_offset = (float)(sum_x / samples) / mpu->gyro_sensitivity;
    offset->gyro_y_offset = (float)(sum_y / samples) / mpu->gyro_sensitivity;
    offset->gyro_z_offset = (float)(sum_z / samples) / mpu->gyro_sensitivity;

    /* 将零偏保存到设备句柄中 */
    mpu->gyro_offset = *offset;

    return 0;
}

/**
 * @brief  读取设备 ID
 */
int8_t mpu6050_get_device_id(mpu6050_t *mpu, uint8_t *device_id)
{
    if (mpu == NULL || device_id == NULL) {
        return -1;
    }
    return mpu6050_read_reg(mpu, MPU6050_REG_WHO_AM_I, device_id);
}

/**
 * @brief  软件复位 MPU6050
 */
int8_t mpu6050_reset(mpu6050_t *mpu)
{
    int8_t ret;
    uint32_t timeout = 100000;  /* 超时计数 */
    uint8_t reg_val;

    if (mpu == NULL) {
        return -1;
    }

    /* 写入复位位（bit7 = 1），触发软件复位 */
    ret = mpu6050_write_reg(mpu, MPU6050_REG_PWR_MGMT_1, 0x80);
    if (ret != 0) {
        return -1;
    }

    /* 等待复位完成（复位位会自动清零） */
    while (timeout--) {
        ret = mpu6050_read_reg(mpu, MPU6050_REG_PWR_MGMT_1, &reg_val);
        if (ret == 0 && !(reg_val & 0x80)) {
            return 0;  /* 复位完成 */
        }
    }

    return -1;  /* 复位超时 */
}

/**
 * @brief  设置休眠模式
 */
int8_t mpu6050_set_sleep(mpu6050_t *mpu, uint8_t enable)
{
    int8_t ret;
    uint8_t reg_val;

    if (mpu == NULL) {
        return -1;
    }

    /* 读取当前值 */
    ret = mpu6050_read_reg(mpu, MPU6050_REG_PWR_MGMT_1, &reg_val);
    if (ret != 0) {
        return -1;
    }

    /* 设置或清除休眠位（bit6） */
    if (enable) {
        reg_val |= 0x40;   /* 置位 SLEEP */
    } else {
        reg_val &= ~0x40;  /* 清除 SLEEP */
    }

    return mpu6050_write_reg(mpu, MPU6050_REG_PWR_MGMT_1, reg_val);
}
