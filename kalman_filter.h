/**
 ******************************************************************************
 * @file    kalman_filter.h
 * @brief   卡尔曼滤波算法头文件（针对 MPU6050 姿态解算优化）
 * @author  巫伟鑫
 * @date    2024-07-15
 * @version V1.0.0
 *
 * @details
 * 本文件提供一维卡尔曼滤波器的接口声明，主要用于：
 * - MPU6050 加速度计与陀螺仪数据融合
 * - 姿态角（俯仰角 pitch、横滚角 roll）的最优估计
 * - 传感器噪声抑制
 *
 * @note
 * - 本实现为简化的一维卡尔曼滤波，适用于单轴角度估计
 * - 对于完整的三维姿态解算，建议使用 Mahony 互补滤波或 EKF
 ******************************************************************************
 */

#ifndef __KALMAN_FILTER_H
#define __KALMAN_FILTER_H

#ifdef __cplusplus
extern "C" {
#endif

/* 包含头文件 ---------------------------------------------------------------*/
#include <stdint.h>

/* 类型定义 -----------------------------------------------------------------*/

/**
 * @brief 一维卡尔曼滤波器状态结构体
 *
 * @details
 * 状态方程:  x = F * x + B * u + w   (过程噪声 w ~ N(0, Q))
 * 观测方程:  z = H * x + v           (观测噪声 v ~ N(0, R))
 *
 * 针对姿态角估计的简化模型：
 *   状态量 x = [角度, 陀螺仪零偏]^T
 *   观测方程中使用加速度计计算的角度作为观测值
 */
typedef struct {
    float angle;        /* 后验估计角度 (°) */
    float gyro_bias;    /* 陀螺仪零偏估计值 (°/s) */

    float P[2][2];      /* 后验估计误差协方差矩阵 */
    float Q_angle;      /* 角度过程噪声协方差 */
    float Q_bias;       /* 零偏过程噪声协方差 */
    float R_measure;    /* 测量噪声协方差（加速度计角度测量噪声） */

    float dt;           /* 采样时间间隔 (s) */
} kalman_filter_t;

/* 函数声明 -----------------------------------------------------------------*/

/**
 * @brief  初始化卡尔曼滤波器
 * @param  kf         卡尔曼滤波器句柄指针
 * @param  init_angle 初始角度 (°)
 * @param  dt         采样时间间隔 (s)
 * @return 0: 成功, -1: 失败
 *
 * @details
 * 使用默认的噪声参数初始化滤波器：
 * - Q_angle   = 0.001   （角度过程噪声，越小越信任预测）
 * - Q_bias    = 0.003   （零偏过程噪声）
 * - R_measure = 0.03    （测量噪声，越小越信任观测）
 *
 * 用户可根据实际情况通过 kalman_filter_set_params 调整
 */
int8_t kalman_filter_init(kalman_filter_t *kf, float init_angle, float dt);

/**
 * @brief  设置卡尔曼滤波器噪声参数
 * @param  kf          卡尔曼滤波器句柄指针
 * @param  q_angle     角度过程噪声协方差
 * @param  q_bias      零偏过程噪声协方差
 * @param  r_measure   测量噪声协方差
 * @return 0: 成功, -1: 失败
 */
int8_t kalman_filter_set_params(kalman_filter_t *kf, float q_angle,
                                float q_bias, float r_measure);

/**
 * @brief  卡尔曼滤波更新（单步预测+校正）
 * @param  kf          卡尔曼滤波器句柄指针
 * @param  gyro_rate   陀螺仪角速度测量值 (°/s)
 * @param  accel_angle 加速度计计算的角度 (°)
 * @return 滤波后的最优角度估计值 (°)
 *
 * @details
 * 执行一步卡尔曼滤波：
 * 1. 预测步骤：根据陀螺仪角速度预测角度
 * 2. 更新步骤：用加速度计角度进行观测校正
 *
 * 使用示例：
 *   angle = kalman_filter_update(&kf, gyro_dps, accel_calc_angle);
 */
float kalman_filter_update(kalman_filter_t *kf, float gyro_rate, float accel_angle);

/**
 * @brief  重置卡尔曼滤波器
 * @param  kf         卡尔曼滤波器句柄指针
 * @param  init_angle 重置后的初始角度 (°)
 * @return 0: 成功, -1: 失败
 *
 * @note  重置后误差协方差矩阵恢复为初始值
 */
int8_t kalman_filter_reset(kalman_filter_t *kf, float init_angle);

/**
 * @brief  获取当前估计的陀螺仪零偏
 * @param  kf    卡尔曼滤波器句柄指针
 * @return 估计的陀螺仪零偏值 (°/s)
 */
float kalman_filter_get_bias(const kalman_filter_t *kf);

/**
 * @brief  获取当前估计角度
 * @param  kf    卡尔曼滤波器句柄指针
 * @return 当前估计角度 (°)
 */
float kalman_filter_get_angle(const kalman_filter_t *kf);

#ifdef __cplusplus
}
#endif

#endif /* __KALMAN_FILTER_H */
