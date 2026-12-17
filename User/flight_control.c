/* 四元数P外环与三轴PID的纯计算实现；私有辅助集中在本模块。
 * q_DB为Hamilton机身B->固定世界D（Z向上）；输出是归一化指令，不是N*m。
 * 运行期调用者独立管理动力许可，不能从算法valid推导解锁状态。 */
#include "flight_control.h"
#include <float.h>
#include <math.h>
#include <string.h>

#define FC_ALLOCATION_EPSILON 1.0e-6f
#define FC_OPPOSITE_EPSILON   1.0e-5f
#define FC_TWO_PI            6.28318530718f



/* ARMCC5兼容的有限性检查；在任何浮点到整数转换前拒绝异常值。 */
static uint8_t FC_Finite(float value)
{
    return (uint8_t)((value == value) && (value <= FLT_MAX) &&
                    (value >= -FLT_MAX));
}

/* 检查固定长度向量，空指针、NaN和Inf均拒绝。 */
static uint8_t FC_VectorFinite(const float *values, uint8_t count)
{
    uint8_t i;
    if (values == (const float *)0) return 0u;
    for (i = 0u; i < count; i++)
        if (FC_Finite(values[i]) == 0u) return 0u;
    return 1u;
}

/* 对已验证的有限值执行限幅，不用限幅掩盖上游NaN/Inf。 */
static float FC_Clamp(float value, float lower, float upper)
{
    if (value < lower) return lower;
    if (value > upper) return upper;
    return value;
}

/* 原地单位化；计算生成的候选四元数允许很小模长但不接受零范数。
 * 外部姿态输入另用[0.25,4]模长平方约束，避免任意巨大/微小值。 */
static uint8_t FC_Normalize(float q[4])
{
    float n2, inverse;
    uint8_t i;
    if (FC_VectorFinite(q, 4u) == 0u) return 0u;
    n2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    if ((FC_Finite(n2) == 0u) || (n2 <= 1.0e-12f)) return 0u;
    inverse = 1.0f / sqrtf(n2);
    for (i = 0u; i < 4u; i++) q[i] *= inverse;
    return FC_VectorFinite(q, 4u);
}

/* 将外部q复制成单位四元数；不改输入，且先检查工程合理模长。 */
static uint8_t FC_ReadQuaternion(const float input[4], float q[4])
{
    float n2;
    if (FC_VectorFinite(input, 4u) == 0u) return 0u;
    n2 = input[0]*input[0] + input[1]*input[1] +
         input[2]*input[2] + input[3]*input[3];
    if ((n2 >= 0.25f) && (n2 <= 4.0f)) {
        memcpy(q, input, 4u*sizeof(float));
        return FC_Normalize(q);
    }
    return 0u;
}

/* Hamilton乘法out=a⊗b；先存局部结果，允许内部计算原地复用。 */
static void FC_Multiply(const float a[4], const float b[4], float out[4])
{
    float r[4];
    r[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
    r[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
    r[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
    r[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
    memcpy(out, r, sizeof(r));
}

/* 摇杆倾角 -> 同估计器参考的目标四元数；yaw参考只决定机头朝向。
 * 符号为+roll右倾/+pitch前倾/+yaw俯视向左，所有三角函数在任务中调用。 */
FlightControlResult FlightControl_MakeTiltTarget(float collective_01,
    float roll_rad, float pitch_rad, float yaw_reference_rad,
    float yaw_body_rate_radps, FlightControlTarget *out_target)
{
    FlightControlTarget candidate;
    float cr, sr, cp, sp, cy, sy, w, x, y, z;
    const float pi = FC_TWO_PI * 0.5f;
    const float half_pi = FC_TWO_PI * 0.25f;
    if (out_target == (FlightControlTarget *)0)
        return FLIGHT_CONTROL_INVALID_ARGUMENT;
    memset(out_target, 0, sizeof(*out_target));
    out_target->mode = FLIGHT_CONTROL_TILT;
    out_target->q_db[0] = 1.0f; /* 失败也不留下旧活动油门。 */
    if ((FC_Finite(collective_01) == 0u) ||
        (FC_Finite(roll_rad) == 0u) || (FC_Finite(pitch_rad) == 0u) ||
        (FC_Finite(yaw_reference_rad) == 0u) ||
        (FC_Finite(yaw_body_rate_radps) == 0u) ||
        (collective_01 < 0.0f) || (collective_01 > 1.0f) ||
        (roll_rad <= -half_pi) || (roll_rad >= half_pi) ||
        (pitch_rad <= -half_pi) || (pitch_rad >= half_pi) ||
        (yaw_reference_rad < -pi) || (yaw_reference_rad > pi))
        return FLIGHT_CONTROL_INVALID_TARGET;
    cr = cosf(roll_rad * 0.5f); sr = sinf(roll_rad * 0.5f);
    cp = cosf(pitch_rad * 0.5f); sp = sinf(pitch_rad * 0.5f);
    cy = cosf(yaw_reference_rad * 0.5f); sy = sinf(yaw_reference_rad * 0.5f);
    /* q_DB = qz⊗qy⊗qx：倾角是D系水平参考下的目标，而非当前倾角增量。 */
    w = cr*cp*cy + sr*sp*sy;
    x = sr*cp*cy - cr*sp*sy;
    y = cr*sp*cy + sr*cp*sy;
    z = cr*cp*sy - sr*sp*cy;
    memset(&candidate, 0, sizeof(candidate));
    candidate.mode = FLIGHT_CONTROL_TILT;
    candidate.collective_01 = collective_01;
    candidate.yaw_body_rate_radps = yaw_body_rate_radps;
    /* 估计器、控制器与显示共用D系，直接保存，不再左乘固定参考。 */
    candidate.q_db[0] = w; candidate.q_db[1] = x;
    candidate.q_db[2] = y; candidate.q_db[3] = z;
    if (FC_Normalize(candidate.q_db) == 0u)
        return FLIGHT_CONTROL_NUMERIC_ERROR;
    *out_target = candidate;
    return FLIGHT_CONTROL_OK;
}

/* 单位q的旋转矩阵第三列：机身Z轴在参考系（世界系）中的方向。 */
static void FC_BodyZ(const float q[4], float z[3])
{
    z[0] = 2.0f*(q[1]*q[3] + q[0]*q[2]);
    z[1] = 2.0f*(q[2]*q[3] - q[0]*q[1]);
    z[2] = 1.0f - 2.0f*(q[1]*q[1] + q[2]*q[2]);
}

/* 误差conjugate(q)⊗qd在当前机身轴表达；选最短旋转。
 * w=0时用首个非零虚部分量作平局规则，让q与-q结果等价。 */
static uint8_t FC_QuaternionError(const float q[4], const float qd[4],
                                  float error[4])
{
    float inverse[4];
    uint8_t i, flip;
    inverse[0] = q[0];
    for (i = 1u; i < 4u; i++) inverse[i] = -q[i];	/*构造共轭*/
    FC_Multiply(inverse, qd, error);			/*q_e = q^-1 * q_d*/
    if (FC_Normalize(error) == 0u) return 0u;
    flip = (uint8_t)(error[0] < 0.0f);
    if (error[0] == 0.0f) {
        for (i = 1u; i < 4u; i++) {
            if (error[i] != 0.0f) {
                flip = (uint8_t)(error[i] < 0.0f);
                break;
            }
        }
    }
    if (flip != 0u)
        for (i = 0u; i < 4u; i++) error[i] = -error[i];
    return 1u;
}

/* 最短倾斜外环：把当前机身Z旋到目标Z，不额外保持yaw航向。
 * r在参考系表达，所以qd_tilt=r⊗q；不能反过来相乘。
 * 2*虚部近似小角度机身旋转误差，整个误差计算无需反三角函数。 */
static FlightControlResult FC_TiltRate(const float q[4], const float qd[4],
    const FlightControlParams *params, float rate[3])
{
    float a[3], b[3], dot, r[4], reduced[4], error[4];
    FC_BodyZ(q, a);
    FC_BodyZ(qd, b);
    dot = a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
    if ((FC_Finite(dot) == 0u) || (dot < -1.00001f) || (dot > 1.00001f))
        return FLIGHT_CONTROL_NUMERIC_ERROR;
    dot = FC_Clamp(dot, -1.0f, 1.0f); /* 只容忍单位向量舍入。 */
    if ((1.0f + dot) <= FC_OPPOSITE_EPSILON)
        return FLIGHT_CONTROL_AMBIGUOUS_TILT;
    r[0] = 1.0f + dot;
    r[1] = a[1]*b[2] - a[2]*b[1];
    r[2] = a[2]*b[0] - a[0]*b[2];
    r[3] = a[0]*b[1] - a[1]*b[0];
    if (FC_Normalize(r) == 0u) return FLIGHT_CONTROL_NUMERIC_ERROR;
    FC_Multiply(r, q, reduced);
    if ((FC_Normalize(reduced) == 0u) ||
        (FC_QuaternionError(q, reduced, error) == 0u))
        return FLIGHT_CONTROL_NUMERIC_ERROR;
    rate[0] = params->attitude_kp[0] * (2.0f * error[1]);
    rate[1] = params->attitude_kp[1] * (2.0f * error[2]);
    /* 理论error.z为0；不把舍入残差或目标航向送入yaw外环。 */
    return FLIGHT_CONTROL_OK;
}

/* 配置初始化一次验证；不接受负增益、非法限幅或无滤波的非零D。 */
static uint8_t FC_ParamsValid(const FlightControlParams *p)
{
    uint8_t i;
    if (p == (const FlightControlParams *)0) return 0u;
    if (FC_VectorFinite(p->attitude_kp, 2u) == 0u) return 0u;
    for (i = 0u; i < 2u; i++) if (p->attitude_kp[i] < 0.0f) return 0u;
    for (i = 0u; i < 3u; i++) {
        if ((FC_Finite(p->rate_kp[i]) == 0u) || (p->rate_kp[i] < 0.0f) ||
            (FC_Finite(p->rate_ki[i]) == 0u) || (p->rate_ki[i] < 0.0f) ||
            (FC_Finite(p->rate_kd[i]) == 0u) || (p->rate_kd[i] < 0.0f) ||
            (FC_Finite(p->output_limit[i]) == 0u) ||
            (p->output_limit[i] <= 0.0f) || (p->output_limit[i] > 1.0f) ||
            (FC_Finite(p->integral_limit[i]) == 0u) ||
            (p->integral_limit[i] < 0.0f) ||
            (p->integral_limit[i] > p->output_limit[i]) ||
            (FC_Finite(p->d_cutoff_hz[i]) == 0u) || (p->d_cutoff_hz[i] < 0.0f) ||
            ((p->rate_kd[i] > 0.0f) && (p->d_cutoff_hz[i] <= 0.0f)) ||
            (FC_Finite(p->rate_limit_radps[i]) == 0u) ||
            (p->rate_limit_radps[i] <= 0.0f)) return 0u;
    }
    return 1u;
}

/* 默认只占位：增益全0；有限上限方便接口测试，不是实物整定参数。 */
void FlightControl_DefaultParams(FlightControlParams *params)
{
    uint8_t i;
    if (params == (FlightControlParams *)0) return;
    memset(params, 0, sizeof(*params));
    for (i = 0u; i < 3u; i++) {
        params->output_limit[i] = 0.25f;
        params->integral_limit[i] = 0.1f;
        params->d_cutoff_hz[i] = 20.0f;
        params->rate_limit_radps[i] = 3.0f;
    }
}

/* 参数先复制再清状态，允许用现有state.params重新Init；失败不可运行。 */
FlightControlResult FlightControl_Init(FlightControlContext *state,
                                      const FlightControlParams *params)
{
    FlightControlParams copy;
    if (state == (FlightControlContext *)0) return FLIGHT_CONTROL_INVALID_ARGUMENT;
    if (FC_ParamsValid(params) == 0u) {
        memset(state, 0, sizeof(*state));
        return FLIGHT_CONTROL_INVALID_PARAMS;
    }
    copy = *params;
    memset(state, 0, sizeof(*state));
    state->params = copy;
    state->initialized = 1u;
    return FLIGHT_CONTROL_OK;
}

/* 清动态历史，保留已验证参数；调用者只对已Init的对象使用Reset。 */
void FlightControl_Reset(FlightControlContext *state)
{
    FlightControlParams saved;
    uint8_t initialized;
    if (state == (FlightControlContext *)0) return;
    saved = state->params;
    initialized = state->initialized;
    memset(state, 0, sizeof(*state));
    state->params = saved;
    state->initialized = initialized;
}

/* 所有错误采用相同清理，输出调用前已清零；不留下部分更新的轴。 */
static FlightControlResult FC_Fail(FlightControlContext *state,
    FlightControlOutput *output, FlightControlResult reason)
{
    FlightControl_Reset(state);
    if (output != (FlightControlOutput *)0) output->result = reason;
    return reason;
}

/* 保存新样本基准；第一次不积分、不求D，避免dt或旧滤波状态突跳。 */
static void FC_Prime(FlightControlContext *state, const FlightControlInput *input,
                     FlightControlMode mode)
{
    state->last_sequence = input->sequence;
    state->last_sample_time_us = input->sample_time_us;
    state->has_seen_sample = 1u;
    state->has_baseline = 1u;
    state->mode = mode;
    memcpy(state->last_rate, input->mpu.gyro_radps, sizeof(state->last_rate));
}

/* 单次新样本计算：完整校验->时间基准->外环->三轴候选->一次提交。
 * I暂不更新；只有同轮混控成功后的ApplyAllocation才能提交I_next。 */
FlightControlResult FlightControl_Step(FlightControlContext *state,
    const FlightControlInput *input, const FlightControlTarget *target,
    FlightControlOutput *output)
{
    FlightControlContext next;
    FlightControlOutput candidate;
    FlightControlResult result;
    float q[4], qd[4], rate[3], error, accel, tau, alpha;
    uint32_t elapsed;
    uint8_t i;
    if (output != (FlightControlOutput *)0) memset(output, 0, sizeof(*output));
    if ((state == (FlightControlContext *)0) ||
        (input == (const FlightControlInput *)0) ||
        (target == (const FlightControlTarget *)0) ||
        (output == (FlightControlOutput *)0))
        return FC_Fail(state, output, FLIGHT_CONTROL_INVALID_ARGUMENT);
    if (state->initialized != 1u)
        return FC_Fail(state, output, FLIGHT_CONTROL_INVALID_PARAMS);
    if ((input->sequence == 0u) || (input->mpu.valid == 0u) ||
        (FC_VectorFinite(input->mpu.gyro_radps, 3u) == 0u))
        return FC_Fail(state, output, FLIGHT_CONTROL_INVALID_SAMPLE);
    if ((uint32_t)(input->now_us - input->sample_time_us) > FLIGHT_CONTROL_MAX_GAP_US)
        return FC_Fail(state, output, FLIGHT_CONTROL_INVALID_TIME);
    if (((target->mode != FLIGHT_CONTROL_RATE) && (target->mode != FLIGHT_CONTROL_TILT)) ||
        (FC_Finite(target->collective_01) == 0u) ||
        (target->collective_01 < 0.0f) || (target->collective_01 > 1.0f))
        return FC_Fail(state, output, FLIGHT_CONTROL_INVALID_TARGET);
    if (target->mode == FLIGHT_CONTROL_TILT) {
        if ((input->attitude.valid == 0u) ||
            (input->attitude.input_sequence != input->sequence) ||
            (input->attitude.sample_time_us != input->sample_time_us) ||
            ((input->attitude.flags & (ATTITUDE_FLAG_INPUT_INVALID |
                                       ATTITUDE_FLAG_TIME_INVALID)) != 0u) ||
            (FC_ReadQuaternion(input->attitude.q_db, q) == 0u))
            return FC_Fail(state, output, FLIGHT_CONTROL_INVALID_SAMPLE);
        if ((FC_ReadQuaternion(target->q_db, qd) == 0u) ||
            (FC_Finite(target->yaw_body_rate_radps) == 0u))
            return FC_Fail(state, output, FLIGHT_CONTROL_INVALID_TARGET);
    } else if (FC_VectorFinite(target->rate_radps, 3u) == 0u) {
        return FC_Fail(state, output, FLIGHT_CONTROL_INVALID_TARGET);
    }
    /* 重复样本不清I、不续期，也不破坏尚待提交的同轮反馈。 */
    if ((state->has_seen_sample != 0u) && (input->sequence == state->last_sequence)) {
        if (input->sample_time_us != state->last_sample_time_us)
            return FC_Fail(state, output, FLIGHT_CONTROL_INVALID_SAMPLE);
        output->result = FLIGHT_CONTROL_NO_NEW_SAMPLE;
        return output->result;
    }
    if (state->pending != 0u)
        return FC_Fail(state, output, FLIGHT_CONTROL_INVALID_FEEDBACK);
    if (target->collective_01 == 0.0f) {
        FlightControl_Reset(state);
        FC_Prime(state, input, target->mode);
        state->has_baseline = 0u; /* 正T恢复还需一个新样本重建D基准。 */
        output->source_sequence = input->sequence;
        output->valid = 1u;
        output->result = FLIGHT_CONTROL_STOPPED;
        return output->result;
    }
    if ((state->has_baseline == 0u) || (state->mode != target->mode) ||
        ((target->mode == FLIGHT_CONTROL_TILT) &&
         ((input->attitude.flags & ATTITUDE_FLAG_REINITIALIZED) != 0u))) {
        FlightControl_Reset(state);
        FC_Prime(state, input, target->mode);
        output->result = FLIGHT_CONTROL_PRIMED;
        return output->result;
    }
    elapsed = (uint32_t)(input->sample_time_us - state->last_sample_time_us);
    if ((elapsed < FLIGHT_CONTROL_MIN_DT_US) || (elapsed > FLIGHT_CONTROL_MAX_GAP_US))
        return FC_Fail(state, output, FLIGHT_CONTROL_INVALID_TIME);
    memset(&candidate, 0, sizeof(candidate));
    candidate.dt_s = (float)elapsed * 1.0e-6f;
    if (target->mode == FLIGHT_CONTROL_TILT) {
        rate[2] = target->yaw_body_rate_radps;
        result = FC_TiltRate(q, qd, &state->params, rate);
        if (result != FLIGHT_CONTROL_OK) return FC_Fail(state, output, result);
    } else memcpy(rate, target->rate_radps, sizeof(rate));
    if (FC_VectorFinite(rate, 3u) == 0u)
        return FC_Fail(state, output, FLIGHT_CONTROL_NUMERIC_ERROR);
    next = *state;
    for (i = 0u; i < 3u; i++) {
        candidate.rate_sp_radps[i] = FC_Clamp(rate[i], -state->params.rate_limit_radps[i],
                                                       state->params.rate_limit_radps[i]);
        error = candidate.rate_sp_radps[i] - input->mpu.gyro_radps[i];
        candidate.p_term[i] = state->params.rate_kp[i] * error;
        candidate.i_term[i] = state->integral[i];
        if (state->params.rate_kd[i] > 0.0f) {
            accel = (input->mpu.gyro_radps[i] - state->last_rate[i]) / candidate.dt_s;
            tau = (1.0f / FC_TWO_PI) / state->params.d_cutoff_hz[i];
            alpha = candidate.dt_s / (tau + candidate.dt_s);
            if ((FC_Finite(accel) == 0u) || (FC_Finite(tau) == 0u))
                return FC_Fail(state, output, FLIGHT_CONTROL_NUMERIC_ERROR);
            next.filtered_accel[i] += alpha * (accel - next.filtered_accel[i]);
            candidate.d_term[i] = -state->params.rate_kd[i] * next.filtered_accel[i];
        }
        candidate.raw_axis[i] = candidate.p_term[i] + candidate.i_term[i] + candidate.d_term[i];
        next.pending_delta_i[i] = (state->params.rate_ki[i] * error) * candidate.dt_s;
        if ((FC_Finite(error) == 0u) || (FC_Finite(candidate.raw_axis[i]) == 0u) ||
            (FC_Finite(next.pending_delta_i[i]) == 0u))
            return FC_Fail(state, output, FLIGHT_CONTROL_NUMERIC_ERROR);
        candidate.axis[i] = FC_Clamp(candidate.raw_axis[i], -state->params.output_limit[i],
                                                          state->params.output_limit[i]);
        next.pending_raw[i] = candidate.raw_axis[i];
        next.last_rate[i] = input->mpu.gyro_radps[i];
    }
    next.last_sequence = input->sequence;
    next.last_sample_time_us = input->sample_time_us;
    next.pending_sequence = input->sequence;
    next.pending = 1u;
    candidate.collective_01 = target->collective_01;
    candidate.source_sequence = input->sequence;
    candidate.valid = 1u;
    candidate.result = FLIGHT_CONTROL_OK;
    *state = next;
    *output = candidate;
    return FLIGHT_CONTROL_OK;
}

/* 同周期分配反馈后的条件积分：不能实现的方向禁止继续堆积I，
 * 反向误差仍允许积分回退。先算三轴候选，再整体提交。 */
FlightControlResult FlightControl_ApplyAllocation(FlightControlContext *state,
    uint32_t source_sequence, const float applied_axis[3])
{
    float candidate[3], residual, delta;
    uint8_t i;
    if (state == (FlightControlContext *)0) return FLIGHT_CONTROL_INVALID_ARGUMENT;
    if ((state->initialized != 1u) || (state->pending == 0u) ||
        (source_sequence == 0u) || (source_sequence != state->pending_sequence) ||
        (FC_VectorFinite(applied_axis, 3u) == 0u))
        return FC_Fail(state, (FlightControlOutput *)0, FLIGHT_CONTROL_INVALID_FEEDBACK);
    for (i = 0u; i < 3u; i++) {
        if ((applied_axis[i] < -1.0f) || (applied_axis[i] > 1.0f))
            return FC_Fail(state, (FlightControlOutput *)0, FLIGHT_CONTROL_INVALID_FEEDBACK);
        residual = state->pending_raw[i] - applied_axis[i];
        delta = state->pending_delta_i[i];
        candidate[i] = state->integral[i];
        /* 只比较符号，避免residual*delta的额外溢出。 */
        if (!((residual > FC_ALLOCATION_EPSILON && delta > 0.0f) ||
              (residual < -FC_ALLOCATION_EPSILON && delta < 0.0f)))
            candidate[i] += delta;
        if (FC_Finite(candidate[i]) == 0u)
            return FC_Fail(state, (FlightControlOutput *)0, FLIGHT_CONTROL_NUMERIC_ERROR);
        candidate[i] = FC_Clamp(candidate[i], -state->params.integral_limit[i],
                                             state->params.integral_limit[i]);
    }
    memcpy(state->integral, candidate, sizeof(candidate));
    memset(state->pending_raw, 0, sizeof(state->pending_raw));
    memset(state->pending_delta_i, 0, sizeof(state->pending_delta_i));
    state->pending = 0u;
    state->pending_sequence = 0u;
    return FLIGHT_CONTROL_OK;
}
