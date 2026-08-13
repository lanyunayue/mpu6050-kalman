/**
 ******************************************************************************
 * @file    kalman_filter.c
 * @brief   卡尔曼滤波算法实现（针对 MPU6050 姿态解算优化）
 * @author  巫伟鑫
 * @date    2024-07-15
 * @version V1.0.0
 *
 * @details
 * 本文件实现了一维卡尔曼滤波器，用于融合 MPU6050 的加速度计和陀螺仪数据，
 * 以获得更加平滑、准确的姿态角估计。
 *
 * 算法原理：
 * - 预测：利用陀螺仪角速度积分预测角度
 * - 校正：利用加速度计测量的角度（通过重力向量计算）校正预测值
 * - 卡尔曼增益：动态平衡预测和观测的权重
 *
 * 状态变量:
 *   x = [角度; 陀螺仪零偏]
 *   状态转移矩阵 F = [1, -dt; 0, 1]
 *   观测矩阵 H = [1, 0]
 *
 * @note
 * - 本实现针对单轴角度估计，使用时每个轴需独立一个滤波器实例
 * - 适用于俯仰角(pitch)和横滚角(roll)的估计，偏航角(yaw)需磁力计辅助
 ******************************************************************************
 */

#include "kalman_filter.h"
#include <string.h>

/* 函数实现 -----------------------------------------------------------------*/

/**
 * @brief  初始化卡尔曼滤波器
 */
int8_t kalman_filter_init(kalman_filter_t *kf, float init_angle, float dt)
{
    if (kf == NULL || dt <= 0.0f) {
        return -1;
    }

    /* 清零状态 */
    memset(kf, 0, sizeof(kalman_filter_t));

    /* 初始化状态量 */
    kf->angle     = init_angle;   /* 初始角度 */
    kf->gyro_bias = 0.0f;         /* 初始零偏估计为 0 */
    kf->dt        = dt;           /* 采样时间间隔 */

    /* 默认噪声参数（经验值，可根据实际硬件调整） */
    kf->Q_angle   = 0.001f;       /* 角度过程噪声协方差 */
    kf->Q_bias    = 0.003f;       /* 零偏过程噪声协方差 */
    kf->R_measure = 0.03f;        /* 测量噪声协方差 */

    /* 初始化误差协方差矩阵 P
     * 初始时对角元素设为较大值，表示对初始状态不确定
     * 随着滤波迭代，P 会逐渐收敛 */
    kf->P[0][0] = 1.0f;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = 1.0f;

    return 0;
}

/**
 * @brief  设置卡尔曼滤波器噪声参数
 */
int8_t kalman_filter_set_params(kalman_filter_t *kf, float q_angle,
                                float q_bias, float r_measure)
{
    if (kf == NULL) {
        return -1;
    }

    kf->Q_angle   = q_angle;
    kf->Q_bias    = q_bias;
    kf->R_measure = r_measure;

    return 0;
}

/**
 * @brief  卡尔曼滤波更新（预测 + 校正）
 *
 * @details
 * 完整的卡尔曼滤波五步：
 *
 * 【预测】
 * 1. 状态预测:  x' = F * x + B * u
 *    angle' = angle + (gyro_rate - gyro_bias) * dt
 *    bias'  = bias
 *
 * 2. 协方差预测:  P' = F * P * F^T + Q
 *
 * 【校正】
 * 3. 卡尔曼增益:  K = P' * H^T * (H * P' * H^T + R)^(-1)
 *
 * 4. 状态更新:  x = x' + K * (z - H * x')
 *
 * 5. 协方差更新:  P = (I - K * H) * P'
 */
float kalman_filter_update(kalman_filter_t *kf, float gyro_rate, float accel_angle)
{
    float y;          /* 观测残差（创新） */
    float S;          /* 残差协方差 */
    float K[2];       /* 卡尔曼增益 */
    float P00_temp, P01_temp;  /* 临时变量，用于协方差更新 */

    /* ==========================================
     * 第一步：状态预测（Predict）
     * ========================================== */

    /* 根据陀螺仪角速度预测角度
     * x_hat = F * x + B * u
     * 其中 u = gyro_rate (陀螺仪测量的角速度) */
    kf->angle += (gyro_rate - kf->gyro_bias) * kf->dt;
    /* 零偏假设不变（随机游走模型） */

    /* ==========================================
     * 第二步：协方差预测（Predict）
     * ========================================== */

    /* P' = F * P * F^T + Q
     *
     * F = [1, -dt;   F^T = [1, 0;
     *      0,  1  ]         -dt, 1]
     *
     * 手动展开 2x2 矩阵运算： */
    kf->P[0][0] += kf->dt * (kf->dt * kf->P[1][1] - kf->P[0][1] - kf->P[1][0]) + kf->Q_angle;
    kf->P[0][1] -= kf->dt * kf->P[1][1];
    kf->P[1][0] -= kf->dt * kf->P[1][1];
    kf->P[1][1] += kf->Q_bias;

    /* ==========================================
     * 第三步：计算卡尔曼增益（Update）
     * ========================================== */

    /* 计算残差（观测值 - 预测值）
     * y = z - H * x'
     * H = [1, 0], 即直接取角度状态 */
    y = accel_angle - kf->angle;

    /* 计算残差协方差
     * S = H * P' * H^T + R
     * H = [1, 0], 所以 S = P'[0][0] + R */
    S = kf->P[0][0] + kf->R_measure;

    /* 计算卡尔曼增益
     * K = P' * H^T * S^(-1)
     * 因为 S 是标量，S^(-1) = 1/S */
    K[0] = kf->P[0][0] / S;
    K[1] = kf->P[1][0] / S;

    /* ==========================================
     * 第四步：状态更新（Update）
     * ========================================== */

    /* x = x' + K * y
     * 更新角度和零偏估计 */
    kf->angle     += K[0] * y;
    kf->gyro_bias += K[1] * y;

    /* ==========================================
     * 第五步：协方差更新（Update）
     * ========================================== */

    /* P = (I - K * H) * P'
     *
     * I - K*H = [1-K[0], 0;
     *            -K[1],  1]
     *
     * 手动展开矩阵乘法： */
    P00_temp = kf->P[0][0];
    P01_temp = kf->P[0][1];

    kf->P[0][0] -= K[0] * P00_temp;
    kf->P[0][1] -= K[0] * P01_temp;
    kf->P[1][0] -= K[1] * P00_temp;
    kf->P[1][1] -= K[1] * P01_temp;

    /* 返回最优角度估计 */
    return kf->angle;
}

/**
 * @brief  重置卡尔曼滤波器
 */
int8_t kalman_filter_reset(kalman_filter_t *kf, float init_angle)
{
    if (kf == NULL) {
        return -1;
    }

    /* 保存 dt 和噪声参数，重置其他状态 */
    float dt = kf->dt;
    float q_angle = kf->Q_angle;
    float q_bias = kf->Q_bias;
    float r_measure = kf->R_measure;

    /* 重新初始化 */
    memset(kf, 0, sizeof(kalman_filter_t));
    kf->angle     = init_angle;
    kf->gyro_bias = 0.0f;
    kf->dt        = dt;
    kf->Q_angle   = q_angle;
    kf->Q_bias    = q_bias;
    kf->R_measure = r_measure;

    /* 重置误差协方差 */
    kf->P[0][0] = 1.0f;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = 1.0f;

    return 0;
}

/**
 * @brief  获取当前估计的陀螺仪零偏
 */
float kalman_filter_get_bias(const kalman_filter_t *kf)
{
    if (kf == NULL) {
        return 0.0f;
    }
    return kf->gyro_bias;
}

/**
 * @brief  获取当前估计角度
 */
float kalman_filter_get_angle(const kalman_filter_t *kf)
{
    if (kf == NULL) {
        return 0.0f;
    }
    return kf->angle;
}
