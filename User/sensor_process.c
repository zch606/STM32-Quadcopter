/* HW-290B纯数据处理：MPU解析/SI换算与HMC三轴校准。 */
#include "sensor_process.h"

#include <float.h>
#include <limits.h>

#define MPU_GYRO_COUNTS_PER_DPS   16.4f
#define DEG_TO_RAD                0.017453292519943295f
#ifdef FC_HOST_TEST
#define ACCEL_MIN_SPAN_COUNTS     2048.0f
#endif

/* 判断浮点参数是否为有限数，防止NaN或无穷大进入姿态计算。 */
static uint8_t SensorProcess_Finite(float value)
{
    return (uint8_t)((value == value) && (value <= FLT_MAX) &&
                     (value >= -FLT_MAX));
}

/* 将高字节、低字节组成有符号16位原始值；显式处理负数符号。 */
static int16_t SensorProcess_SignedWord(uint8_t high, uint8_t low)
{
    uint16_t word = (uint16_t)(((uint16_t)high << 8) | (uint16_t)low);
    if (word < 0x8000u) return (int16_t)word;
    return (int16_t)((int32_t)word - 65536);
}

/* 拆包MPU从0x3B开始的14字节：加速度XYZ、跳过温度、陀螺仪XYZ。
 * 成功返回1；参数为空返回0，不读取硬件，也不进行单位换算。 */
uint8_t SensorProcess_DecodeMpuRaw(const uint8_t bytes[14], SensorMpuRaw *raw)
{
    if ((bytes == (const uint8_t *)0) || (raw == (SensorMpuRaw *)0)) return 0u;
    raw->ax = SensorProcess_SignedWord(bytes[0], bytes[1]);
    raw->ay = SensorProcess_SignedWord(bytes[2], bytes[3]);
    raw->az = SensorProcess_SignedWord(bytes[4], bytes[5]);
    raw->gx = SensorProcess_SignedWord(bytes[8], bytes[9]);
    raw->gy = SensorProcess_SignedWord(bytes[10], bytes[11]);
    raw->gz = SensorProcess_SignedWord(bytes[12], bytes[13]);
    return 1u;
}

/* 检查MPU关键寄存器的回读结果是否与当前换算系数对应。
 * 除量程/滤波/分频外还检查休眠和自测位，任一不符返回0。 */
uint8_t SensorProcess_MpuConfigMatches(const SensorMpuRegisterConfig *config)
{
    if (config == (const SensorMpuRegisterConfig *)0) return 0u;
    /* 连同自测/休眠等工作位核对，避免“量程正确但传感器仍异常”。 */
    return (uint8_t)(((config->power & 0xEFu) == 0x01u) &&
                     ((config->accel_range & 0xF8u) == 0x10u) &&
                     ((config->gyro_range & 0xF8u) == 0x18u) &&
                     ((config->dlpf & 0x07u) == 0x03u) &&
                     (config->divider == 0x07u));
}

/* 加载2026-11-09共同确认的组员六面标定结果。
 * a_mps2=(raw_count-bias_count)*scale，g采用9.7922 m/s²。
 * 参数固定编入程序；更换器件/量程需重标定。
 * 加速度参数已知不代表本次gyro完成，上电仍清gyro偏置与有效位。 */
void SensorProcess_MpuCalibrationInit(SensorMpuCalibration *calibration)
{
    static const float accel_bias[3] = {3.646875f, 0.575000f, 40.912500f};
    static const float accel_scale[3] = {
        0.002394138856f, 0.002407946405f, 0.002392959584f
    }; /* 单位：(m/s²)/count；对应MPU加速度±8g配置。 */
    uint8_t i;
    if (calibration == (SensorMpuCalibration *)0) return;
    for (i = 0u; i < SENSOR_PROCESS_AXES; i++) {
        calibration->accel_bias_counts[i] = accel_bias[i];
        calibration->accel_scale_mps2_per_count[i] = accel_scale[i];
        calibration->gyro_bias_counts[i] = 0.0f;
    }
    calibration->accel_valid = 1u;
    calibration->gyro_valid = 0u;
}

/* 磁场采用已确认的test7六参数，输出无量纲，不假定绝对单位为uT。
 * 此处保留补偿后的实际模长，不能通过强制单位化掩盖模长波动。 */
uint8_t SensorProcess_ApplyMag(const int16_t raw[3], SensorMagSample *output)
{
    static const float bias[3] = {-39.985512f, -17.289049f, -6.066817f};
    static const float scale[3] = {0.005609789845f, 0.005774259164f, 0.006570335361f};
    uint8_t i;
    if (output == (SensorMagSample *)0) return 0u;
    output->valid = 0u;
    for (i = 0u; i < 3u; i++) output->magnetic[i] = 0.0f;
    if (raw == (const int16_t *)0) return 0u;
    for (i = 0u; i < 3u; i++) {
        /* 包括拒绝驱动的-4096溢出标记，失败不发布半个磁场向量。 */
        if ((raw[i] < -2048) || (raw[i] > 2047)) return 0u;
    }
    for (i = 0u; i < 3u; i++)
        output->magnetic[i] = ((float)raw[i] - bias[i]) * scale[i];
    output->valid = 1u;
    return 1u;
}

/* 清空一次静止陀螺仪零偏采集的计数、总和和各轴极值。 */
void SensorProcess_GyroBiasInit(SensorGyroBiasAccumulator *accumulator)
{
    uint8_t i;
    if (accumulator == (SensorGyroBiasAccumulator *)0) return;
    for (i = 0u; i < SENSOR_PROCESS_AXES; i++) {
        accumulator->sum[i] = 0;
        accumulator->min[i] = INT16_MAX;
        accumulator->max[i] = INT16_MIN;
    }
    accumulator->count = 0u;
}

/* 将一组陀螺仪原始计数加入零偏统计；同时记录极值用于粗略运动检查。
 * 此函数无法证明机体确实静止，采样场景仍需由调用方保证。 */
uint8_t SensorProcess_GyroBiasAccumulate(SensorGyroBiasAccumulator *accumulator,
                                         const SensorMpuRaw *raw)
{
    int16_t value[3];
    uint8_t i;
    if ((accumulator == (SensorGyroBiasAccumulator *)0) ||
        (raw == (const SensorMpuRaw *)0) || (accumulator->count == UINT32_MAX)) return 0u;
    value[0] = raw->gx; value[1] = raw->gy; value[2] = raw->gz;
    for (i = 0u; i < SENSOR_PROCESS_AXES; i++) {
        accumulator->sum[i] += value[i];
        if (value[i] < accumulator->min[i]) accumulator->min[i] = value[i];
        if (value[i] > accumulator->max[i]) accumulator->max[i] = value[i];
    }
    accumulator->count++;
    return 1u;
}

/* 样本数足够且每轴波动未超阈值时，以均值生成陀螺仪零偏。
 * 失败返回0且不覆盖已有零偏；阈值单位是原始计数，不是°/s。 */
uint8_t SensorProcess_GyroBiasFinalize(const SensorGyroBiasAccumulator *accumulator,
                                       uint32_t min_samples, uint16_t max_spread_counts,
                                       SensorMpuCalibration *calibration)
{
    float bias[3];
    uint8_t i;
    if ((accumulator == (const SensorGyroBiasAccumulator *)0) ||
        (calibration == (SensorMpuCalibration *)0) || (min_samples == 0u) ||
        (accumulator->count < min_samples)) return 0u;
    for (i = 0u; i < SENSOR_PROCESS_AXES; i++) {
        if (((int32_t)accumulator->max[i] - (int32_t)accumulator->min[i]) >
            (int32_t)max_spread_counts) return 0u;
        bias[i] = (float)accumulator->sum[i] / (float)accumulator->count;
    }
    for (i = 0u; i < SENSOR_PROCESS_AXES; i++) calibration->gyro_bias_counts[i] = bias[i];
    calibration->gyro_valid = 1u;
    return 1u;
}

/* 只重置采集窗口，不重启上电等待，也不修改加速度参数。 */
static void SensorProcess_GyroStartupReset(SensorGyroStartupCalibration *state)
{
    SensorProcess_GyroBiasInit(&state->gyro);
    state->first_sample_us = 0u;
    state->last_sample_us = 0u;
}

void SensorProcess_GyroStartupInit(SensorGyroStartupCalibration *state,
                                  uint32_t now_us)
{
    uint8_t i;
    if (state == (SensorGyroStartupCalibration *)0) return;
    SensorProcess_GyroStartupReset(state);
    for (i = 0u; i < SENSOR_PROCESS_AXES; i++) state->accel_reference[i] = 0.0f;
    state->started_us = now_us;
    state->done = 0u;
}

/* 非阻塞上电零偏学习：等待稳定→连续合格窗口→均值→一次性冻结。
 * 仅用现有ACC/GYR作基本运动筛查，无法证明绕重力轴的恒速慢转为静止。
 * 因此启动时机体必须实际静止；2秒等待也不等于充分热稳定。 */
uint8_t SensorProcess_GyroStartupUpdate(SensorGyroStartupCalibration *state,
                                       const SensorMpuRaw *raw, uint8_t read_ok,
                                       uint32_t now_us,
                                       SensorMpuCalibration *calibration)
{
    int16_t accel[3], gyro[3];
    float a[3], norm_squared = 0.0f, difference;
    uint8_t i;
    if ((state == (SensorGyroStartupCalibration *)0) ||
        (calibration == (SensorMpuCalibration *)0)) return 0u;
    /* 完成后保持参数，不在普通读取失败或机体运动时重新校准。 */
    if (state->done != 0u) return calibration->gyro_valid;
    calibration->gyro_valid = 0u;
    if ((read_ok == 0u) || (raw == (const SensorMpuRaw *)0)) {
        SensorProcess_GyroStartupReset(state);
        return 0u;
    }
    /* 无符号减法兼容TIM5回绕；等待结束后依靠窗口时间，不反复看启动时间。 */
    if ((state->gyro.count == 0u) &&
        ((uint32_t)(now_us - state->started_us) < SENSOR_GYRO_SETTLE_US)) return 0u;
    if (state->gyro.count != 0u) {
        uint32_t gap = now_us - state->last_sample_us;
        if (gap > SENSOR_GYRO_MAX_GAP_US) SensorProcess_GyroStartupReset(state);
        else if (gap < SENSOR_GYRO_MIN_INTERVAL_US) return 0u;
    }
    accel[0] = raw->ax; accel[1] = raw->ay; accel[2] = raw->az;
    gyro[0] = raw->gx; gyro[1] = raw->gy; gyro[2] = raw->gz;
    for (i = 0u; i < SENSOR_PROCESS_AXES; i++) {
        if ((gyro[i] > SENSOR_GYRO_MAX_ABS_COUNTS) ||
            (gyro[i] < -SENSOR_GYRO_MAX_ABS_COUNTS)) {
            SensorProcess_GyroStartupReset(state);
            return 0u;
        }
        /* 此处只判断静止，使用名义±8g比例，不要求六面标定已经完成。
         * 不能将这一临时换算传给姿态或把accel_valid设为1。 */
        a[i] = (float)accel[i] * (SENSOR_GRAVITY_MPS2 / 4096.0f);
        if (SensorProcess_Finite(a[i]) == 0u) {
            SensorProcess_GyroStartupReset(state);
            return 0u;
        }
        norm_squared += a[i] * a[i];
        /* 与本窗口第一组加速度逐轴比较，允许任意静止摆放方向。
         * 每轴变化超过0.03g，说明姿态/振动不够稳定，整窗丢弃。 */
        difference = a[i] - state->accel_reference[i];
        if ((state->gyro.count != 0u) &&
            ((difference > 0.03f * SENSOR_GRAVITY_MPS2) ||
             (difference < -0.03f * SENSOR_GRAVITY_MPS2))) {
            SensorProcess_GyroStartupReset(state);
            return 0u;
        }
    }
    /* 静止比力模长应接近g：采用0.9g～1.1g的基本检查，无需开方。 */
    if ((norm_squared < 0.81f * SENSOR_GRAVITY_MPS2 * SENSOR_GRAVITY_MPS2) ||
        (norm_squared > 1.21f * SENSOR_GRAVITY_MPS2 * SENSOR_GRAVITY_MPS2)) {
        SensorProcess_GyroStartupReset(state);
        return 0u;
    }
    if (state->gyro.count == 0u) {
        state->first_sample_us = now_us;
        for (i = 0u; i < SENSOR_PROCESS_AXES; i++) state->accel_reference[i] = a[i];
    }
    if (SensorProcess_GyroBiasAccumulate(&state->gyro, raw) == 0u) {
        SensorProcess_GyroStartupReset(state);
        return 0u;
    }
    state->last_sample_us = now_us;
    for (i = 0u; i < SENSOR_PROCESS_AXES; i++) {
        if (((int32_t)state->gyro.max[i] - (int32_t)state->gyro.min[i]) >
            (int32_t)SENSOR_GYRO_MAX_SPREAD) {
            SensorProcess_GyroStartupReset(state);
            return 0u;
        }
    }
    if ((state->gyro.count >= SENSOR_GYRO_MIN_SAMPLES) &&
        ((uint32_t)(now_us - state->first_sample_us) >= SENSOR_GYRO_COLLECT_US) &&
        (SensorProcess_GyroBiasFinalize(&state->gyro, SENSOR_GYRO_MIN_SAMPLES,
                                       SENSOR_GYRO_MAX_SPREAD, calibration) != 0u)) {
        state->done = 1u;
        return 1u;
    }
    return 0u;
}

#ifdef FC_HOST_TEST
//加速度计的校准

/* 用六个静止朝向的各轴平均原始值计算加速度零偏和比例。
 * faces顺序为+X/-X/+Y/-Y/+Z/-Z；跨度过小或出现非法数则拒绝更新。 */
uint8_t SensorProcess_AccelSixFaceCompute(const float faces[6][3],
                                           SensorMpuCalibration *calibration)
{
    float bias[3], scale[3], span;
    uint8_t i, j;
    if ((faces == (const float (*)[3])0) ||
        (calibration == (SensorMpuCalibration *)0)) return 0u;
    for (i = 0u; i < 6u; i++) {
        for (j = 0u; j < SENSOR_PROCESS_AXES; j++) {
            if (SensorProcess_Finite(faces[i][j]) == 0u) return 0u;
        }
    }
    for (i = 0u; i < SENSOR_PROCESS_AXES; i++) {
        span = faces[2u * i][i] - faces[2u * i + 1u][i];
        if ((SensorProcess_Finite(span) == 0u) ||
            (span < ACCEL_MIN_SPAN_COUNTS)) return 0u;
        bias[i] = (faces[2u * i][i] + faces[2u * i + 1u][i]) * 0.5f;
        scale[i] = (2.0f * SENSOR_GRAVITY_MPS2) / span;
        if ((SensorProcess_Finite(bias[i]) == 0u) ||
            (SensorProcess_Finite(scale[i]) == 0u)) return 0u;
    }
    for (i = 0u; i < SENSOR_PROCESS_AXES; i++) {
        calibration->accel_bias_counts[i] = bias[i];
        calibration->accel_scale_mps2_per_count[i] = scale[i];
    }
    calibration->accel_valid = 1u;
    return 1u;
}
#endif

//数据输出

/* 按用户确认的安装方向，HW-290B/MPU的+X/+Y/+Z分别指机身前/左/上。
 * 机体系与MPU传感器系同名同向，因此不做轴交换或符号取反。
 * 只在零偏和比例校准均有效时输出SI单位；失败时output.valid保持0。 */
uint8_t SensorProcess_ApplyMpu(const SensorMpuRaw *raw,
                               const SensorMpuCalibration *calibration,
                               SensorMpuSample *output)
{
    int16_t accel_counts[3], gyro_counts[3];
    uint8_t i;
    if (output == (SensorMpuSample *)0) return 0u;
    for (i = 0u; i < SENSOR_PROCESS_AXES; i++) {
        output->accel_mps2[i] = 0.0f;
        output->gyro_radps[i] = 0.0f;
    }
    output->valid = 0u;
    if ((raw == (const SensorMpuRaw *)0) ||
        (calibration == (const SensorMpuCalibration *)0) ||
        (calibration->accel_valid == 0u) ||
        (calibration->gyro_valid == 0u)) return 0u;

    accel_counts[0] = raw->ax; accel_counts[1] = raw->ay; accel_counts[2] = raw->az;
    gyro_counts[0] = raw->gx; gyro_counts[1] = raw->gy; gyro_counts[2] = raw->gz;
    for (i = 0u; i < SENSOR_PROCESS_AXES; i++) {
        if ((SensorProcess_Finite(calibration->accel_bias_counts[i]) == 0u) ||
            (SensorProcess_Finite(calibration->gyro_bias_counts[i]) == 0u) ||
            (SensorProcess_Finite(calibration->accel_scale_mps2_per_count[i]) == 0u) ||
            (calibration->accel_scale_mps2_per_count[i] <= 0.0f) ||
            (calibration->accel_scale_mps2_per_count[i] > 1.0f)) return 0u;
        /* i=0/1/2始终分别代表机身X/Y/Z；无需轴交换或取反。 */
        output->accel_mps2[i] =
            ((float)accel_counts[i] - calibration->accel_bias_counts[i]) *
            calibration->accel_scale_mps2_per_count[i];
        output->gyro_radps[i] =
            ((float)gyro_counts[i] - calibration->gyro_bias_counts[i]) *
            (DEG_TO_RAD / MPU_GYRO_COUNTS_PER_DPS); //(180−16)/16.4=10°/s≈0.1745 rad/s
        if ((SensorProcess_Finite(output->accel_mps2[i]) == 0u) ||
            (SensorProcess_Finite(output->gyro_radps[i]) == 0u)) return 0u;
    }
    output->valid = 1u;
    return 1u;
}
