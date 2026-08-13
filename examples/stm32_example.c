/**
 ******************************************************************************
 * @file    stm32_example.c
 * @brief   MPU6050 + 卡尔曼滤波 STM32 平台使用示例
 * @author  巫伟鑫
 * @date    2024-07-15
 * @version V1.0.0
 *
 * @details
 * 本示例演示如何在 STM32 平台上使用 MPU6050 驱动和卡尔曼滤波库
 * 实现姿态角（俯仰角 pitch、横滚角 roll）的实时解算。
 *
 * 硬件连接：
 *   - MPU6050 VCC  -> 3.3V
 *   - MPU6050 GND  -> GND
 *   - MPU6050 SDA  -> PB7  (I2C1_SDA)
 *   - MPU6050 SCL  -> PB6  (I2C1_SCL)
 *   - MPU6050 AD0  -> GND  (地址 0x68)
 *
 * 开发环境：
 *   - STM32F103C8T6 / STM32F407 等主流 STM32 芯片
 *   - HAL 库 / LL 库均可
 *   - 采样周期建议 5ms (200Hz)
 ******************************************************************************
 */

#include "stm32f1xx_hal.h"
#include "mpu6050.h"
#include "kalman_filter.h"
#include <math.h>

/* 全局变量 -----------------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;           /* I2C 句柄 */
mpu6050_t mpu6050;                 /* MPU6050 设备句柄 */
kalman_filter_t kf_pitch;          /* 俯仰角卡尔曼滤波器 */
kalman_filter_t kf_roll;           /* 横滚角卡尔曼滤波器 */

float pitch_angle = 0.0f;          /* 俯仰角 (°) */
float roll_angle  = 0.0f;          /* 横滚角 (°) */

#define SAMPLE_PERIOD_MS   5       /* 采样周期 (ms) */
#define SAMPLE_DT          0.005f  /* 采样时间间隔 (s) */

/* 函数声明 -----------------------------------------------------------------*/

static void SystemClock_Config(void);
static void MX_I2C1_Init(void);
static void MX_GPIO_Init(void);

/* I2C 读写回调函数（适配 STM32 HAL 库） */
static int8_t i2c_write(uint8_t dev_addr, uint8_t reg_addr,
                         uint8_t *data, uint16_t len);
static int8_t i2c_read(uint8_t dev_addr, uint8_t reg_addr,
                        uint8_t *data, uint16_t len);

/* 姿态角计算辅助函数 */
static float calculate_pitch_angle(float accel_x, float accel_y, float accel_z);
static float calculate_roll_angle(float accel_x, float accel_y, float accel_z);

/* I2C 回调实现 -------------------------------------------------------------*/

/**
 * @brief  I2C 写回调（MPU6050 驱动需要的平台接口）
 * @param  dev_addr  设备地址（7位）
 * @param  reg_addr  寄存器地址
 * @param  data      数据缓冲区
 * @param  len       数据长度
 * @return 0: 成功, -1: 失败
 */
static int8_t i2c_write(uint8_t dev_addr, uint8_t reg_addr,
                         uint8_t *data, uint16_t len)
{
    /* HAL_I2C_Mem_Write 需要 8 位设备地址（左移一位） */
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(
        &hi2c1,
        (uint16_t)(dev_addr << 1),  /* 8 位写地址 */
        (uint16_t)reg_addr,
        I2C_MEMADD_SIZE_8BIT,
        data,
        len,
        100   /* 超时 100ms */
    );

    return (status == HAL_OK) ? 0 : -1;
}

/**
 * @brief  I2C 读回调（MPU6050 驱动需要的平台接口）
 * @param  dev_addr  设备地址（7位）
 * @param  reg_addr  寄存器地址
 * @param  data      数据缓冲区
 * @param  len       数据长度
 * @return 0: 成功, -1: 失败
 */
static int8_t i2c_read(uint8_t dev_addr, uint8_t reg_addr,
                        uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c1,
        (uint16_t)(dev_addr << 1),  /* 8 位读地址 = (7位地址 << 1) | 1 */
        (uint16_t)reg_addr,
        I2C_MEMADD_SIZE_8BIT,
        data,
        len,
        100   /* 超时 100ms */
    );

    return (status == HAL_OK) ? 0 : -1;
}

/* 姿态角计算 ---------------------------------------------------------------*/

/**
 * @brief  根据加速度计数据计算俯仰角 pitch
 * @param  accel_x  X 轴加速度 (g)
 * @param  accel_y  Y 轴加速度 (g)
 * @param  accel_z  Z 轴加速度 (g)
 * @return 俯仰角 (°)
 *
 * @note  加速度计在静止时可通过重力分量计算角度
 *        pitch = atan2(ax, sqrt(ay^2 + az^2)) * 180/pi
 */
static float calculate_pitch_angle(float accel_x, float accel_y, float accel_z)
{
    float denominator = sqrtf(accel_y * accel_y + accel_z * accel_z);
    if (denominator < 0.001f) {
        return 0.0f;  /* 防止除零 */
    }
    return atan2f(accel_x, denominator) * 57.2957795f;  /* 弧度转角度 */
}

/**
 * @brief  根据加速度计数据计算横滚角 roll
 * @param  accel_x  X 轴加速度 (g)
 * @param  accel_y  Y 轴加速度 (g)
 * @param  accel_z  Z 轴加速度 (g)
 * @return 横滚角 (°)
 *
 * @note  roll = atan2(ay, sqrt(ax^2 + az^2)) * 180/pi
 */
static float calculate_roll_angle(float accel_x, float accel_y, float accel_z)
{
    float denominator = sqrtf(accel_x * accel_x + accel_z * accel_z);
    if (denominator < 0.001f) {
        return 0.0f;  /* 防止除零 */
    }
    return atan2f(accel_y, denominator) * 57.2957795f;  /* 弧度转角度 */
}

/* 初始化函数 ---------------------------------------------------------------*/

/**
 * @brief  MPU6050 + 卡尔曼滤波初始化
 * @return 0: 成功, 其他: 失败
 */
int8_t mpu6050_kalman_init(void)
{
    int8_t ret;
    mpu6050_data_t data;
    float init_pitch, init_roll;

    /* 1. 初始化 MPU6050 */
    ret = mpu6050_init(&mpu6050, MPU6050_DEFAULT_ADDR, i2c_write, i2c_read);
    if (ret != 0) {
        return -1;  /* MPU6050 初始化失败 */
    }

    /* 2. 配置传感器参数 */
    mpu6050_set_accel_range(&mpu6050, MPU6050_ACCEL_RANGE_2G);
    mpu6050_set_gyro_range(&mpu6050, MPU6050_GYRO_RANGE_250);
    mpu6050_set_dlpf(&mpu6050, MPU6050_DLPF_BW_44_HZ);
    mpu6050_set_sample_rate_divider(&mpu6050, 4);  /* 200Hz 采样率 */

    /* 3. 陀螺仪零偏校准（保持传感器静止） */
    {
        mpu6050_gyro_offset_t offset;
        mpu6050_calibrate_gyro(&mpu6050, 1000, &offset);
    }

    /* 4. 读取初始角度（用加速度计计算） */
    mpu6050_read_data(&mpu6050, &data);
    init_pitch = calculate_pitch_angle(data.accel_x_g,
                                       data.accel_y_g,
                                       data.accel_z_g);
    init_roll  = calculate_roll_angle(data.accel_x_g,
                                      data.accel_y_g,
                                      data.accel_z_g);

    /* 5. 初始化卡尔曼滤波器 */
    kalman_filter_init(&kf_pitch, init_pitch, SAMPLE_DT);
    kalman_filter_init(&kf_roll,  init_roll,  SAMPLE_DT);

    /* 6. 可选：调整噪声参数（根据实际硬件情况） */
    kalman_filter_set_params(&kf_pitch, 0.001f, 0.003f, 0.03f);
    kalman_filter_set_params(&kf_roll,  0.001f, 0.003f, 0.03f);

    return 0;
}

/* 主循环中的数据处理 -------------------------------------------------------*/

/**
 * @brief  姿态角更新函数（应在定时器中断或主循环中周期调用）
 * @note   调用周期必须等于 SAMPLE_DT
 */
void attitude_update(void)
{
    mpu6050_data_t data;
    float accel_pitch, accel_roll;

    /* 1. 读取 MPU6050 数据 */
    if (mpu6050_read_data(&mpu6050, &data) != 0) {
        return;  /* 读取失败，跳过本次更新 */
    }

    /* 2. 用加速度计计算角度（作为观测值） */
    accel_pitch = calculate_pitch_angle(data.accel_x_g,
                                        data.accel_y_g,
                                        data.accel_z_g);
    accel_roll  = calculate_roll_angle(data.accel_x_g,
                                       data.accel_y_g,
                                       data.accel_z_g);

    /* 3. 卡尔曼滤波更新（融合陀螺仪和加速度计数据）
     *    陀螺仪数据作为预测输入，加速度计角度作为观测输入 */
    pitch_angle = kalman_filter_update(&kf_pitch,
                                       data.gyro_y_dps,  /* 俯仰角速度对应 Y 轴陀螺仪 */
                                       accel_pitch);

    roll_angle  = kalman_filter_update(&kf_roll,
                                       data.gyro_x_dps,  /* 横滚角速度对应 X 轴陀螺仪 */
                                       accel_roll);
}

/* STM32 硬件初始化 ---------------------------------------------------------*/

/**
 * @brief I2C1 初始化
 */
static void MX_I2C1_Init(void)
{
    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = 400000;     /* 400kHz 快速模式 */
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = 0;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c1);
}

/**
 * @brief GPIO 初始化（I2C 引脚配置）
 */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PB6 -> I2C1_SCL, PB7 -> I2C1_SDA */
    GPIO_InitStruct.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull  = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* 主函数 -------------------------------------------------------------------*/

/**
 * @brief  主函数示例
 */
int main(void)
{
    /* HAL 库初始化 */
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();

    /* MPU6050 + 卡尔曼滤波初始化 */
    if (mpu6050_kalman_init() != 0) {
        /* 初始化失败处理（例如：亮红灯提示） */
        Error_Handler();
    }

    /* 主循环 */
    while (1) {
        /* 每隔 SAMPLE_PERIOD_MS 调用一次姿态更新 */
        static uint32_t last_time = 0;
        if (HAL_GetTick() - last_time >= SAMPLE_PERIOD_MS) {
            last_time = HAL_GetTick();
            attitude_update();

            /* 此时 pitch_angle 和 roll_angle 为最新的滤波后角度
             * 可用于串口输出、OLED 显示、控制等 */
        }

        /* 其他任务... */
    }
}

/**
 * @brief  系统时钟配置（示例：STM32F103 72MHz）
 */
static void SystemClock_Config(void)
{
    /* 此处省略具体时钟配置代码
     * 请根据实际芯片型号配置系统时钟 */
}

/**
 * @brief  错误处理函数
 */
void Error_Handler(void)
{
    while (1) {
        /* 错误指示，例如闪烁 LED */
    }
}
