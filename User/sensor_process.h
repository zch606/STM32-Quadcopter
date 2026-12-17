/* HW-290B九轴纯数据处理：校准与换算，不访问硬件或RTOS。 */
#ifndef SENSOR_PROCESS_H
#define SENSOR_PROCESS_H

#include <stdint.h>

#define SENSOR_PROCESS_AXES 3u
/* 成都成华区采用的当地重力工程估计值；不是现场重力仪实测值。 */
#define SENSOR_GRAVITY_MPS2 9.7922f

/* 原始计数只保留一份；HW-290B驱动和诊断遥测共用此类型。 */
typedef struct {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
} SensorMpuRaw; // 六个原始整数：ax、ay、az、gx、gy、gz

typedef struct {
    uint8_t power;
    uint8_t accel_range;
    uint8_t gyro_range;
    uint8_t dlpf;
    uint8_t divider;
} SensorMpuRegisterConfig; // 从芯片读回的配置寄存器

typedef struct {
    float accel_mps2[SENSOR_PROCESS_AXES];
    float gyro_radps[SENSOR_PROCESS_AXES];
    uint8_t valid;
} SensorMpuSample; // 最终结果：m/s²、rad/s，以及 valid

typedef struct {
    float magnetic[3];      /* 三轴偏置/比例补偿后的无量纲磁场，尚未逐样本单位化。 */
    uint8_t valid;          /* 仅表示本次换算成功；来源新鲜度另由读取任务管理。 */
} SensorMagSample;

typedef struct {
    float accel_bias_counts[SENSOR_PROCESS_AXES];
    float accel_scale_mps2_per_count[SENSOR_PROCESS_AXES];
    float gyro_bias_counts[SENSOR_PROCESS_AXES];
    uint8_t accel_valid;
    uint8_t gyro_valid;
} SensorMpuCalibration;  // 只保存传感器校准参数；机身前/左/上与MPU轴同向。

typedef struct {
    int64_t sum[SENSOR_PROCESS_AXES];
    int16_t min[SENSOR_PROCESS_AXES];
    int16_t max[SENSOR_PROCESS_AXES];
    uint32_t count;
} SensorGyroBiasAccumulator;

/* 上电校准的状态放在原处理模块，不另建任务或文件。
 * 时间均来自TIM5；done后不再学习零偏，避免把飞行运动当成偏置。 */
typedef struct {
    SensorGyroBiasAccumulator gyro;
    float accel_reference[3];
    uint32_t started_us;
    uint32_t first_sample_us;
    uint32_t last_sample_us;
    uint8_t done;
} SensorGyroStartupCalibration;

/* 等待2秒后，至少200次有效读取且采集至少2秒；时间/数量双重约束。
 * 稳定性阈值是当前学习版初值，板上可依据静止噪声调整。 */
#define SENSOR_GYRO_SETTLE_US       2000000u
#define SENSOR_GYRO_COLLECT_US      2000000u
#define SENSOR_GYRO_MIN_SAMPLES     200u
#define SENSOR_GYRO_MIN_INTERVAL_US 10000u
#define SENSOR_GYRO_MAX_GAP_US      50000u
#define SENSOR_GYRO_MAX_SPREAD      16u  /* 约0.98度/秒，原始计数极差。 */
#define SENSOR_GYRO_MAX_ABS_COUNTS  164  /* 约10度/秒，包含零偏的粗检查。 */

/* 只解析0x3B起始的14字节，跳过中间2字节温度，不访问硬件。 */
uint8_t SensorProcess_DecodeMpuRaw(const uint8_t bytes[14], SensorMpuRaw *raw);
/* 检查寄存器回读配置是否与当前MPU换算参数一致。 */
uint8_t SensorProcess_MpuConfigMatches(const SensorMpuRegisterConfig *config);
/* 加载2026-11-09已确认的组员六面参数并置accel_valid=1；gyro偏置清零、
 * gyro_valid=0，完整MPU样本仍等待本次上电静止gyro校准。参数编译在固件，
 * 不提供运行时Flash写入；更换传感器或加速度量程后需重新标定。 */
void SensorProcess_MpuCalibrationInit(SensorMpuCalibration *calibration);
/* 开始一次静止陀螺仪零偏统计，清空样本数、总和及极值。 */
void SensorProcess_GyroBiasInit(SensorGyroBiasAccumulator *accumulator);
/* 每次上电初始化一次；不改变已加载的加速度参数。 */
void SensorProcess_GyroStartupInit(SensorGyroStartupCalibration *state,
                                  uint32_t now_us);
/* 每次MPU读取后调用；失败传read_ok=0且raw可为空。
 * 不合格则清空当前窗口自动重采，完成返回1；否则返回0。 */
uint8_t SensorProcess_GyroStartupUpdate(SensorGyroStartupCalibration *state,
                                       const SensorMpuRaw *raw, uint8_t read_ok,
                                       uint32_t now_us,
                                       SensorMpuCalibration *calibration);
/* 累积一次陀螺仪原始样本，并更新各轴最大值和最小值。 */
uint8_t SensorProcess_GyroBiasAccumulate(SensorGyroBiasAccumulator *accumulator,
                                         const SensorMpuRaw *raw);
/* 检查样本数与波动范围，合格时用均值生成陀螺仪零偏。 */
uint8_t SensorProcess_GyroBiasFinalize(const SensorGyroBiasAccumulator *accumulator,
                                       uint32_t min_samples, uint16_t max_spread_counts,
                                       SensorMpuCalibration *calibration);
#ifdef FC_HOST_TEST
/* 六面顺序固定为+X,-X,+Y,-Y,+Z,-Z；调用方负责确保每面静止。 */
uint8_t SensorProcess_AccelSixFaceCompute(const float faces[6][3],
                                           SensorMpuCalibration *calibration);
#endif
/* HW-290B/MPU按+X前、+Y左、+Z上安装；同名传感器轴即机身轴。 */
/* 使用已验证校准值，将原始计数换算成机身轴SI单位样本。 */
uint8_t SensorProcess_ApplyMpu(const SensorMpuRaw *raw,
                               const SensorMpuCalibration *calibration,
                               SensorMpuSample *output);

/* HMC同名轴与机身轴一致。raw为XYZ顺序；只在驱动读取成功时调用。
 * 采用test7的固定六参数；输出保留模长，姿态融合时再单位化。 */
uint8_t SensorProcess_ApplyMag(const int16_t raw[3], SensorMagSample *output);

#endif
