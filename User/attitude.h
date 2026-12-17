/* 姿态估计：Madgwick九轴及六轴退化、初始化及角度转换集中于本模块。
 * 接收已校准的MPU/HMC数据，不访问硬件、RTOS或蓝牙。 */
#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdint.h>
#include "sensor_process.h"

/* 学习版初始增益，尚非本机调参最优值；β不是百分比权重。 */
#define ATTITUDE_DEFAULT_BETA       0.05f
#define ATTITUDE_DEFAULT_ZETA       0.0001f /* 六轴残余零偏的慢积分增益，待实测。 */
#define ATTITUDE_DEFAULT_BIAS_ENABLED 0u
#define ATTITUDE_BIAS_LIMIT_RADPS   0.034906585f /* 每轴±2°/s，仅为保护上限。 */
#define ATTITUDE_BIAS_VALID         0x01u
#define ATTITUDE_BIAS_APPLIED       0x02u
#define ATTITUDE_BIAS_UPDATED       0x04u
#define ATTITUDE_BIAS_SATURATED     0x08u
#define ATTITUDE_MAX_GAP_US         50000u
#define ATTITUDE_ACCEL_MIN_RATIO    0.8f
#define ATTITUDE_ACCEL_MAX_RATIO    1.2f
#define ATTITUDE_RAD_TO_DEG         57.2957795131f

/* 本轮状态位可组合；初始化/恢复重建时会重置相对yaw参考。 */
#define ATTITUDE_FLAG_MAG_USED       0x20u
#define ATTITUDE_FLAG_MAG_UNAVAILABLE 0x40u
#define ATTITUDE_FLAG_ACCEL_USED     0x01u
#define ATTITUDE_FLAG_REINITIALIZED  0x02u
#define ATTITUDE_FLAG_GYRO_ONLY      0x04u
#define ATTITUDE_FLAG_INPUT_INVALID  0x08u
#define ATTITUDE_FLAG_TIME_INVALID   0x10u

typedef struct {
    float q_db[4];          /* Hamilton [w,x,y,z]，机身B -> 固定世界D，水平零为[1,0,0,0]。 */
    float roll_rad;         /* B为前/左/上；D固定且Z向上。+roll右倾、+pitch前倾。 */
    float pitch_rad;
    float relative_yaw_rad; /* +yaw俯视逆时针；正式九轴中零为磁北，逆时针为正；字段名兼容既有调用。 */
    float dt_s;             /* 本次实际积分间隔；初始化为0。 */
    uint32_t input_sequence;
    uint32_t sample_time_us; /* 对应MPU读取完成时刻，不是蓝牙输出时间。 */
    uint8_t valid;          /* 本轮可用；失败保留数值但清零有效位。 */
    uint8_t flags;
} AttitudeSnapshot;

typedef struct {
    float residual_radps[3]; /* 上电校准后剩余的机体系零偏，不是完整原始零偏。 */
    float used_gyro_radps[3]; /* 本次姿态真正采用的角速度；不覆盖传感器SI值。 */
    float zeta;
    uint8_t enabled, flags;
} AttitudeBiasState;

typedef struct {
    AttitudeSnapshot output;
    float beta;
    AttitudeBiasState bias; /* Sensor任务私有，不直接跨任务访问。 */
    uint32_t last_seen_sequence; /* 防止重复消费同一成功读取。 */
    uint8_t has_seen_sequence;
    uint8_t initialized;
    uint8_t needs_reinit;        /* 长间隔锁存，不能因计数器回绕复活旧状态。 */
} AttitudeContext;

/* 清空状态；beta需为有限非负数。成功返回1，非法参数返回0。 */
uint8_t Attitude_Reset(AttitudeContext *state, float beta);
/* 只接受0/1。改变状态清残余估计，不Reset姿态；重复同值保持学习进度。 */
uint8_t Attitude_SetBiasCompensation(AttitudeContext *state, uint8_t enabled);
/* 生成F4十S32诊断副本；源号保留U32位模式，浮点量按注释约定缩放。 */
void Attitude_BiasToWire(const AttitudeContext *state, int32_t wire[10]);
/* 用可信加速度初始化倾角和时间，yaw置0；首次样本不做积分。 */
uint8_t Attitude_InitFromAccel(AttitudeContext *state,
    const float accel_mps2[3], uint32_t sequence, uint32_t time_us);
#ifdef FC_HOST_TEST
/* 每轮调用：无效样本sample可为空；使用当前TIM5时刻检测长间隔。
 * 返回1表示新初始化/更新，0表示失败或重复；结果同时看output.valid。 */
uint8_t Attitude_Update(AttitudeContext *state, const SensorMpuSample *sample,
    uint32_t sequence, uint32_t time_us);
#endif
/* 正式九轴入口：磁场由调用方检查250ms新鲜度；空/无效时暂退六轴。
 * 首次初始化须有可信磁场，世界X为磁北、Y为西、Z为上；yaw仍逆时针为正。 */
uint8_t Attitude_Update9(AttitudeContext *state, const SensorMpuSample *sample,
    const SensorMagSample *mag, uint32_t sequence, uint32_t time_us);
#ifdef FC_HOST_TEST
/* 单步纯数学核：输入单位四元数/rad/s/秒，输出候选四元数。
 * accel模长不可信时只用陀螺，flags返回实际使用模式；不改输入q。 */
uint8_t Attitude_MadgwickStep(const float q_db[4],
    const float accel_mps2[3], const float gyro_radps[3], float beta,
    float dt_s, float next_q_db[4], uint8_t *flags);
#endif
/* 直接从q_DB提取欧拉角，不转换参考系；q与-q结果等价。 */
uint8_t Attitude_ToEuler(const float q_db[4], float euler_rad[3]);

#endif
