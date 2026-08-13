# mpu6050-kalman

MPU6050 六轴传感器驱动 + 卡尔曼滤波算法 C 语言库，平台无关设计，可移植到任意 MCU。

## 项目简介

本项目提供了一套完整的 MPU6050 传感器解决方案，包括：

- **MPU6050 驱动**：平台无关设计，通过 I2C 回调函数与底层硬件解耦，支持加速度计、陀螺仪、温度传感器的配置与数据读取。
- **卡尔曼滤波**：针对 MPU6050 姿态解算优化的一维卡尔曼滤波器，融合加速度计与陀螺仪数据，输出平滑的姿态角估计。
- **STM32 示例**：提供基于 STM32 HAL 库的完整使用示例，包含姿态角解算流程。

## 特性

- 平台无关，易移植到 STM32 / ESP32 / GD32 / Arduino 等任意平台
- 完整的 MPU6050 寄存器操作封装
- 支持加速度计/陀螺仪可配置量程
- 数字低通滤波（DLPF）可配置
- 陀螺仪零偏自动校准
- 卡尔曼滤波融合加速度计与陀螺仪数据
- 详细的中文注释，易于理解和修改
- 无外部依赖，仅使用标准 C 库

## 文件结构

```
mpu6050-kalman/
├── README.md              # 项目说明文档
├── LICENSE                # MIT 开源协议
├── mpu6050.h              # MPU6050 驱动头文件
├── mpu6050.c              # MPU6050 驱动实现
├── kalman_filter.h        # 卡尔曼滤波头文件
├── kalman_filter.c        # 卡尔曼滤波实现
└── examples/
    └── stm32_example.c    # STM32 平台使用示例
```

## 快速开始

### 1. 添加文件到工程

将以下文件添加到你的工程中：

- `mpu6050.h` / `mpu6050.c`
- `kalman_filter.h` / `kalman_filter.c`

### 2. 实现 I2C 回调函数

MPU6050 驱动使用回调函数模式，你需要实现两个平台相关的 I2C 读写函数：

```c
/* I2C 写回调 */
int8_t my_i2c_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len)
{
    /* 调用你的平台 I2C 写函数
     * 返回 0 表示成功，-1 表示失败 */
}

/* I2C 读回调 */
int8_t my_i2c_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len)
{
    /* 调用你的平台 I2C 读函数
     * 返回 0 表示成功，-1 表示失败 */
}
```

### 3. 初始化 MPU6050

```c
#include "mpu6050.h"

mpu6050_t mpu;

/* 初始化 */
int8_t ret = mpu6050_init(&mpu, MPU6050_DEFAULT_ADDR, my_i2c_write, my_i2c_read);
if (ret != 0) {
    /* 初始化失败 */
}

/* 配置量程 */
mpu6050_set_accel_range(&mpu, MPU6050_ACCEL_RANGE_2G);
mpu6050_set_gyro_range(&mpu, MPU6050_GYRO_RANGE_250);

/* 陀螺仪零偏校准（校准时保持传感器静止） */
mpu6050_gyro_offset_t offset;
mpu6050_calibrate_gyro(&mpu, 1000, &offset);
```

### 4. 读取数据

```c
mpu6050_data_t data;
mpu6050_read_data(&mpu, &data);

/* data.accel_x_g     加速度 X 轴 (g) */
/* data.gyro_z_dps    陀螺仪 Z 轴 (°/s) */
/* data.temperature   温度 (℃) */
```

### 5. 使用卡尔曼滤波

```c
#include "kalman_filter.h"
#include <math.h>

kalman_filter_t kf_pitch;

/* 初始角度可由加速度计计算得到 */
float init_pitch = atan2f(accel_x, sqrtf(accel_y*accel_y + accel_z*accel_z)) * 57.2958f;

/* 初始化滤波器，dt 为采样周期（秒） */
kalman_filter_init(&kf_pitch, init_pitch, 0.005f);

/* 周期调用更新（在定时器或主循环中） */
float pitch = kalman_filter_update(&kf_pitch, gyro_rate_dps, accel_calc_angle);
```

## API 说明

### MPU6050 驱动 API

| 函数名 | 功能 | 参数 | 返回值 |
|--------|------|------|--------|
| `mpu6050_init` | 初始化 MPU6050 | 设备句柄、地址、I2C读写回调 | 0成功, -1设备未找到, -2配置失败 |
| `mpu6050_set_accel_range` | 设置加速度计量程 | 设备句柄、量程枚举 | 0成功, -1失败 |
| `mpu6050_set_gyro_range` | 设置陀螺仪量程 | 设备句柄、量程枚举 | 0成功, -1失败 |
| `mpu6050_set_dlpf` | 设置数字低通滤波 | 设备句柄、DLPF枚举 | 0成功, -1失败 |
| `mpu6050_set_sample_rate_divider` | 设置采样率分频 | 设备句柄、分频值 | 0成功, -1失败 |
| `mpu6050_read_raw` | 读取原始数据 | 设备句柄、原始数据指针 | 0成功, -1失败 |
| `mpu6050_read_data` | 读取物理量数据 | 设备句柄、数据指针 | 0成功, -1失败 |
| `mpu6050_calibrate_gyro` | 陀螺仪零偏校准 | 设备句柄、采样次数、输出偏移 | 0成功, -1失败 |
| `mpu6050_reset` | 软件复位 | 设备句柄 | 0成功, -1失败 |
| `mpu6050_set_sleep` | 设置休眠模式 | 设备句柄、使能标志 | 0成功, -1失败 |

### 卡尔曼滤波 API

| 函数名 | 功能 | 参数 | 返回值 |
|--------|------|------|--------|
| `kalman_filter_init` | 初始化滤波器 | 滤波器句柄、初始角度、采样周期 | 0成功, -1失败 |
| `kalman_filter_set_params` | 设置噪声参数 | 句柄、Q_angle、Q_bias、R_measure | 0成功, -1失败 |
| `kalman_filter_update` | 执行一步滤波更新 | 句柄、陀螺仪角速度、加速度计角度 | 滤波后角度 |
| `kalman_filter_reset` | 重置滤波器 | 句柄、初始角度 | 0成功, -1失败 |
| `kalman_filter_get_angle` | 获取当前角度 | 滤波器句柄 | 当前估计角度 |
| `kalman_filter_get_bias` | 获取估计零偏 | 滤波器句柄 | 陀螺仪零偏估计值 |

## 参数调优指南

### 卡尔曼滤波噪声参数

卡尔曼滤波的效果取决于三个关键噪声参数：

- **Q_angle（角度过程噪声）**：越小表示越信任陀螺仪预测，输出越平滑，但响应变慢。默认 0.001
- **Q_bias（零偏过程噪声）**：陀螺仪零偏的随机游走噪声，影响零偏估计速度。默认 0.003
- **R_measure（测量噪声）**：越小表示越信任加速度计观测，响应越快但噪声大。默认 0.03

调优建议：

1. 如果角度响应太慢，减小 Q_angle 或增大 R_measure
2. 如果角度噪声太大，增大 Q_angle 或减小 R_measure
3. 如果陀螺仪零偏估计收敛太慢，增大 Q_bias

### 采样频率

- 推荐采样频率：100Hz ~ 500Hz（周期 10ms ~ 2ms）
- 采样频率越高，陀螺仪积分精度越好，但计算量也越大
- 卡尔曼滤波的 dt 参数必须与实际采样周期严格一致

## 注意事项

1. **校准时必须静止**：执行 `mpu6050_calibrate_gyro` 时请确保传感器保持静止，否则零偏校准结果不准确。
2. **I2C 地址**：MPU6050 的 I2C 地址由 AD0 引脚决定，AD0 接地为 0x68，接 VCC 为 0x69。
3. **供电电压**：MPU6050 供电电压为 3.3V，请勿接 5V 以免烧毁芯片。
4. **偏航角限制**：本项目的卡尔曼滤波仅适用于俯仰角（pitch）和横滚角（roll）的估计。偏航角（yaw）由于加速度计无法提供参考，需要磁力计辅助才能实现绝对角度估计。
5. **快速运动**：当传感器存在较大的线加速度时，加速度计计算的角度会有误差，此时卡尔曼滤波会自动降低加速度计的权重。
6. **数值稳定性**：本实现使用 float 浮点运算，在资源受限的 MCU 上请确认硬件浮点单元（FPU）是否启用。

## 移植说明

移植到其他平台只需实现 I2C 读写回调函数即可。以下是常见平台的回调函数实现思路：

**ESP32 (ESP-IDF)：**

```c
#include "driver/i2c.h"

int8_t i2c_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (dev_addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_addr, true);
    i2c_master_write(cmd, data, len, true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_NUM_0, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return (ret == ESP_OK) ? 0 : -1;
}
```

**Arduino：**

```c
#include <Wire.h>

int8_t i2c_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len)
{
    Wire.beginTransmission(dev_addr);
    Wire.write(reg_addr);
    Wire.write(data, len);
    return (Wire.endTransmission() == 0) ? 0 : -1;
}
```

## 许可证

MIT License - 详见 [LICENSE](LICENSE) 文件

## 作者

- **巫伟鑫** - 初始版本
- 日期：2024-07-15
