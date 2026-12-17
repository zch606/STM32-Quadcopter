/* Madgwick九轴及缺磁六轴退化的本工程独立实现，统一使用机身B到固定世界D的四元数。
 * B为前/左/上；D的Z向上、零航向X固定，水平零航向为单位四元数。
 * 数学来源：Sebastian O.H. Madgwick 2010报告第3章；未复制其附录源码。
 * https://x-io.co.uk/downloads/madgwick_internal_report.pdf */
#include "attitude.h"
#include <float.h>
#include <math.h>
#include <string.h>

#define ATTITUDE_NORM_EPSILON 1.0e-12f

/* 兼容ARMCC5的有限性检查：NaN与自身不相等，Inf超过FLT_MAX。 */
static uint8_t Attitude_IsFinite(float value)
{
    return (uint8_t)((value == value) && (value <= FLT_MAX) &&
                     (value >= -FLT_MAX));
}

/* 检查浮点向量，防止异常值进入乘法、开方与反三角函数。 */
static uint8_t Attitude_VectorFinite(const float *values, uint8_t count)
{
    uint8_t i;
    if (values == (const float *)0) return 0u;
    for (i = 0u; i < count; i++) {
        if (Attitude_IsFinite(values[i]) == 0u) return 0u;
    }
    return 1u;
}

/* 原地归一化四元数；零范数或计算溢出时拒绝候选，不污染旧状态。 */
static uint8_t Attitude_NormalizeQuaternion(float q[4])
{
    float norm_squared, inverse_norm;
    uint8_t i;
    if (Attitude_VectorFinite(q, 4u) == 0u) return 0u;
    norm_squared = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    if ((Attitude_IsFinite(norm_squared) == 0u) ||
        (norm_squared <= ATTITUDE_NORM_EPSILON)) return 0u;
    inverse_norm = 1.0f / sqrtf(norm_squared);
    for (i = 0u; i < 4u; i++) q[i] *= inverse_norm;
    return 1u;
}

/* 模长接近当地g才用于重力方向纠偏/初始化；这只是基本运动门控，
 * 无法识别所有线性加速度，模长接近g也不保证方向完全可信。 */
static uint8_t Attitude_TrustedAccel(const float accel[3], float unit[3])
{
    float norm_squared, norm;
    uint8_t i;
    if (Attitude_VectorFinite(accel, 3u) == 0u) return 0u;
    norm_squared = accel[0]*accel[0] + accel[1]*accel[1] + accel[2]*accel[2];
    if ((Attitude_IsFinite(norm_squared) == 0u) ||
        (norm_squared <= ATTITUDE_NORM_EPSILON)) return 0u;
    norm = sqrtf(norm_squared);
    if ((norm < ATTITUDE_ACCEL_MIN_RATIO * SENSOR_GRAVITY_MPS2) ||
        (norm > ATTITUDE_ACCEL_MAX_RATIO * SENSOR_GRAVITY_MPS2)) return 0u;
    for (i = 0u; i < 3u; i++) unit[i] = accel[i] / norm;
    return 1u;
}

/* 直接从q_DB提取Rz(yaw)Ry(pitch)Rx(roll)，估计/目标/显示共用D系。
 * 不再做固定参考旋转；近竖直时欧拉角仍有奇异性。 */
uint8_t Attitude_ToEuler(const float q_db[4], float euler_rad[3])
{
    float q[4], w, x, y, z, sin_pitch;
    if ((euler_rad == (float *)0) ||
        (Attitude_VectorFinite(q_db, 4u) == 0u)) return 0u;
    memcpy(q, q_db, sizeof(q));
    if (Attitude_NormalizeQuaternion(q) == 0u) return 0u;
    w = q[0]; x = q[1]; y = q[2]; z = q[3];
    sin_pitch = 2.0f * (w*y - z*x);
    /* 浮点舍入可能使理论[-1,1]稍越界，显式限幅保护asinf。 */
    if (sin_pitch > 1.0f) sin_pitch = 1.0f;
    if (sin_pitch < -1.0f) sin_pitch = -1.0f;
    euler_rad[0] = atan2f(2.0f*(w*x+y*z), 1.0f-2.0f*(x*x+y*y));
    euler_rad[1] = asinf(sin_pitch);
    euler_rad[2] = atan2f(2.0f*(w*z+x*y), 1.0f-2.0f*(y*y+z*z));
    return Attitude_VectorFinite(euler_rad, 3u);
}

/* 所有算术先在候选中完成，再一次提交；共享快照的临界区由任务管理。 */
static uint8_t Attitude_Commit(AttitudeContext *state, const float q[4],
    uint32_t sequence, uint32_t time_us, float dt_s, uint8_t flags)
{
    float euler[3];
    if (Attitude_ToEuler(q, euler) == 0u) return 0u;
    memcpy(state->output.q_db, q, sizeof(state->output.q_db));
    state->output.roll_rad = euler[0];
    state->output.pitch_rad = euler[1];
    state->output.relative_yaw_rad = euler[2];
    state->output.dt_s = dt_s;
    state->output.input_sequence = sequence;
    state->output.sample_time_us = time_us;
    state->output.flags = flags;
    state->output.valid = 1u;
    state->initialized = 1u;
    state->needs_reinit = 0u;
    state->last_seen_sequence = sequence;
    state->has_seen_sequence = 1u;
    return 1u;
}

/* 启动时清空估计器，预置合法但无效的水平q；不把默认值当成实测姿态。 */
uint8_t Attitude_Reset(AttitudeContext *state, float beta)
{
    if (state == (AttitudeContext *)0) return 0u;
    memset(state, 0, sizeof(*state));
    state->bias.zeta = ATTITUDE_DEFAULT_ZETA;
    state->bias.enabled = ATTITUDE_DEFAULT_BIAS_ENABLED;
    state->output.q_db[0] = 1.0f;
    state->needs_reinit = 1u;
    state->beta = -1.0f; /* Reset失败后不可被后续调用静默当成β=0运行。 */
    if ((Attitude_IsFinite(beta) == 0u) || (beta < 0.0f)) return 0u;
    state->beta = beta;
    return 1u;
}

uint8_t Attitude_SetBiasCompensation(AttitudeContext *state, uint8_t enabled)
{
    if ((state == 0) || (enabled > 1u)) return 0u;
    if (state->bias.enabled != enabled) {
        memset(state->bias.residual_radps, 0, sizeof(state->bias.residual_radps));
        memset(state->bias.used_gyro_radps, 0, sizeof(state->bias.used_gyro_radps));
        state->bias.flags = 0u;
        state->bias.enabled = enabled;
    }
    return 1u;
}

void Attitude_BiasToWire(const AttitudeContext *state, int32_t wire[10])
{
    uint8_t i;
    if ((state == 0) || (wire == 0)) return;
    memset(wire, 0, 10u * sizeof(*wire));
    memcpy(&wire[0], &state->output.input_sequence, sizeof(wire[0]));
    wire[1] = state->bias.enabled;
    if ((Attitude_IsFinite(state->bias.zeta) == 0u) ||
        (state->bias.zeta < 0.0f) || (state->bias.zeta > 1.0f) ||
        (Attitude_VectorFinite(state->bias.residual_radps, 3u) == 0u)) return;
    for (i = 0u; i < 3u; i++) {
        if ((fabsf(state->bias.residual_radps[i]) > ATTITUDE_BIAS_LIMIT_RADPS) ||
            (Attitude_IsFinite(state->bias.used_gyro_radps[i]) == 0u) ||
            (fabsf(state->bias.used_gyro_radps[i]) > 2147.0f)) return;
    } /* 编码前判界，避免极端有限浮点数乘1e6后转S32溢出。 */
    wire[2] = (state->output.valid != 0u) ? state->bias.flags : 0u;
    wire[3] = (int32_t)(state->bias.zeta * 100000000.0f + 0.5f);
    for (i = 0u; i < 3u; i++) {
        wire[4u+i] = (int32_t)(state->bias.residual_radps[i] * 1000000.0f);
        /* 无效时不把保留的上一轮角速度当作新值，实际含义还须看flags。 */
        if ((wire[2] & ATTITUDE_BIAS_VALID) != 0u)
            wire[7u+i] = (int32_t)(state->bias.used_gyro_radps[i] * 1000000.0f);
    }
}

/* 根据静态比力初始化roll/pitch，yaw参考设0；水平、倾斜甚至倒置均可。
 * 直接生成q_DB=qy(pitch)⊗qx(roll)，水平为[1,0,0,0]。
 * 加速度无法决定初始航向，因此不能声称这是北向/磁航向。 */
uint8_t Attitude_InitFromAccel(AttitudeContext *state,
    const float accel_mps2[3], uint32_t sequence, uint32_t time_us)
{
    float a[3], roll, pitch, cr, sr, cp, sp, q[4];
    if (state == (AttitudeContext *)0) return 0u;
    state->output.valid = 0u;
    state->output.flags = ATTITUDE_FLAG_INPUT_INVALID;
    state->needs_reinit = 1u;
    if ((Attitude_IsFinite(state->beta) == 0u) || (state->beta < 0.0f) ||
        (Attitude_TrustedAccel(accel_mps2, a) == 0u)) return 0u;
    roll = atan2f(a[1], a[2]);
    pitch = atan2f(-a[0], sqrtf(a[1]*a[1] + a[2]*a[2]));
    cr = cosf(0.5f*roll); sr = sinf(0.5f*roll);
    cp = cosf(0.5f*pitch); sp = sinf(0.5f*pitch);
    q[0] = cr*cp; q[1] = sr*cp; q[2] = cr*sp; q[3] = -sr*sp;
    if (Attitude_NormalizeQuaternion(q) == 0u) return 0u;
    /* 重建姿态时重建残余状态，但保留用户开关和固定ζ。 */
    memset(state->bias.residual_radps, 0, sizeof(state->bias.residual_radps));
    state->bias.flags = 0u;
    return Attitude_Commit(state, q, sequence, time_us, 0.0f,
        ATTITUDE_FLAG_ACCEL_USED | ATTITUDE_FLAG_REINITIALIZED);
}

/* 一次经典Madgwick更新：陀螺预测 + 归一化梯度纠偏 + dt积分。
 * 静止加速度计比力指向上，故h(q)=R_DB^T*[0,0,1]。
 * 所有q_dot用同一个旧q计算，最后再更新四个分量，避免顺序更新错误。 */
static uint8_t Attitude_MadgwickCore(const float q_db[4],
    const float accel_mps2[3], const float gyro_radps[3], float beta,
    float dt_s, float next_q_db[4], uint8_t *flags, AttitudeBiasState *bias,
    const SensorMagSample *mag)
{
    float q[4], a[3], derivative[4], gradient[4], residual[3];
    float w, x, y, z, gx, gy, gz, norm_squared, inverse_norm;
    float s[4], error[3], u[3], projection, next_bias;
    uint8_t i, mode;
    if ((next_q_db == (float *)0) || (flags == (uint8_t *)0) ||
        (Attitude_VectorFinite(q_db, 4u) == 0u) ||
        (Attitude_VectorFinite(accel_mps2, 3u) == 0u) ||
        (Attitude_VectorFinite(gyro_radps, 3u) == 0u) ||
        (Attitude_IsFinite(beta) == 0u) || (beta < 0.0f) ||
        (Attitude_IsFinite(dt_s) == 0u) || (dt_s <= 0.0f) ||
        (dt_s > (float)ATTITUDE_MAX_GAP_US * 1.0e-6f)) return 0u;
    memcpy(q, q_db, sizeof(q));
    if (Attitude_NormalizeQuaternion(q) == 0u) return 0u;
    w=q[0]; x=q[1]; y=q[2]; z=q[3];
    gx=gyro_radps[0]; gy=gyro_radps[1]; gz=gyro_radps[2];
    if (bias != 0) {
        bias->flags = ATTITUDE_BIAS_VALID;
        if ((bias->enabled > 1u) || (Attitude_IsFinite(bias->zeta) == 0u) ||
            (bias->zeta < 0.0f) || (bias->zeta > 1.0f) ||
            (Attitude_VectorFinite(bias->residual_radps, 3u) == 0u)) return 0u;
        for (i = 0u; i < 3u; i++) {
            if (fabsf(bias->residual_radps[i]) > ATTITUDE_BIAS_LIMIT_RADPS) return 0u;
        }
        if (bias->enabled != 0u) {
            gx -= bias->residual_radps[0];
            gy -= bias->residual_radps[1];
            gz -= bias->residual_radps[2];
            bias->flags |= ATTITUDE_BIAS_APPLIED;
        }
        bias->used_gyro_radps[0]=gx; bias->used_gyro_radps[1]=gy; bias->used_gyro_radps[2]=gz;
    }

    /* Hamilton q_dot = 0.5*q⊗[0,gx,gy,gz]，角速度必须是rad/s。 */
    derivative[0] = 0.5f*(-x*gx-y*gy-z*gz);
    derivative[1] = 0.5f*( w*gx+y*gz-z*gy);
    derivative[2] = 0.5f*( w*gy-x*gz+z*gx);
    derivative[3] = 0.5f*( w*gz+x*gy-y*gx);
    mode = ATTITUDE_FLAG_GYRO_ONLY;
    if ((beta > 0.0f) && (Attitude_TrustedAccel(accel_mps2, a) != 0u)) {
        residual[0] = 2.0f*(x*z-w*y) - a[0];
        residual[1] = 2.0f*(y*z+w*x) - a[1];
        /* 单位q下2(w²+z²)-1=1-2(x²+y²)。取前者作为求导多项式，
         * 保持既有归一化梯度的坐标等价性，不改变已验证的β作用。 */
        residual[2] = 2.0f*(w*w+z*z) - 1.0f - a[2];
        /* J为以上三个残差对[w,x,y,z]的导数，gradient=J^T*residual。 */
        gradient[0] = -2.0f*y*residual[0] + 2.0f*x*residual[1]
                       + 4.0f*w*residual[2];
        gradient[1] = 2.0f*z*residual[0] + 2.0f*w*residual[1];
        gradient[2] = -2.0f*w*residual[0] + 2.0f*z*residual[1];
        gradient[3] = 2.0f*x*residual[0] + 2.0f*y*residual[1]
                       + 4.0f*z*residual[2];
        mode = 0u;
        /* 论文3.4：将实测磁场转到世界系，保留水平模长bx及竖直bz。
         * 使用完整XYZ磁场，不丢弃传感器Z；这里的b作为本轮常量求J。 */
        if ((mag != 0) && mag->valid && Attitude_VectorFinite(mag->magnetic,3u)) {
            float mx=mag->magnetic[0], my=mag->magnetic[1], mz=mag->magnetic[2];
            float mn=sqrtf(mx*mx+my*my+mz*mz), hx,hy,bx,bz,r[3];
            if (mn > 1e-6f && Attitude_IsFinite(mn)) {
                mx/=mn; my/=mn; mz/=mn;
                hx=(1-2*(y*y+z*z))*mx+2*(x*y-w*z)*my+2*(x*z+w*y)*mz;
                hy=2*(x*y+w*z)*mx+(1-2*(x*x+z*z))*my+2*(y*z-w*x)*mz;
                bx=sqrtf(hx*hx+hy*hy);
                bz=2*(x*z-w*y)*mx+2*(y*z+w*x)*my+(1-2*(x*x+y*y))*mz;
                if (bx > 1e-6f) {
                    r[0]=bx*(1-2*(y*y+z*z))+bz*2*(x*z-w*y)-mx;
                    r[1]=bx*2*(x*y-w*z)+bz*2*(y*z+w*x)-my;
                    r[2]=bx*2*(x*z+w*y)+bz*(1-2*(x*x+y*y))-mz;
                    gradient[0]+=(-2*bz*y)*r[0]+(-2*bx*z+2*bz*x)*r[1]+2*bx*y*r[2];
                    gradient[1]+=2*bz*z*r[0]+(2*bx*y+2*bz*w)*r[1]+(2*bx*z-4*bz*x)*r[2];
                    gradient[2]+=(-4*bx*y-2*bz*w)*r[0]+(2*bx*x+2*bz*z)*r[1]+(2*bx*w-4*bz*y)*r[2];
                    gradient[3]+=(-4*bx*z+2*bz*x)*r[0]+(-2*bx*w+2*bz*y)*r[1]+2*bx*x*r[2];
                    mode = ATTITUDE_FLAG_MAG_USED;
                }
            }
        }
        norm_squared = gradient[0]*gradient[0] + gradient[1]*gradient[1]
                     + gradient[2]*gradient[2] + gradient[3]*gradient[3];
        if (Attitude_IsFinite(norm_squared) == 0u) return 0u;
        mode = (uint8_t)(mode | ATTITUDE_FLAG_ACCEL_USED);
        /* 完美对齐时梯度为0；跳过除法，仍保留陀螺预测。 */
        if (norm_squared > ATTITUDE_NORM_EPSILON) {
            inverse_norm = 1.0f / sqrtf(norm_squared);
            if ((bias != 0) && (bias->enabled != 0u) && (bias->zeta > 0.0f)) {
                for (i = 0u; i < 4u; i++) s[i] = gradient[i] * inverse_norm;
                /* 论文(47)：2*vec(conjugate(q)⊗s)。积分的是误差方向，不是gyro。 */
                error[0] = 2.0f*(w*s[1]-x*s[0]-y*s[3]+z*s[2]);
                error[1] = 2.0f*(w*s[2]+x*s[3]-y*s[0]-z*s[1]);
                error[2] = 2.0f*(w*s[3]-x*s[2]+y*s[1]-z*s[0]);
                /* u为D系上方向在机体系的表示，即预测的静态比力方向。只投影
                 * 增量，不抹去此前在其他姿态下学到的机体系bias。 */
                u[0]=2.0f*(x*z-w*y); u[1]=2.0f*(y*z+w*x);
                u[2]=2.0f*(w*w+z*z)-1.0f;
                projection = (mode & ATTITUDE_FLAG_MAG_USED) ? 0.0f :
                    u[0]*error[0]+u[1]*error[1]+u[2]*error[2];
                for (i = 0u; i < 3u; i++) {
                    next_bias = bias->residual_radps[i] + bias->zeta *
                        (error[i]-u[i]*projection) * dt_s;
                    if (Attitude_IsFinite(next_bias) == 0u) return 0u;
                    if (next_bias > ATTITUDE_BIAS_LIMIT_RADPS) {
                        next_bias=ATTITUDE_BIAS_LIMIT_RADPS;
                        bias->flags |= ATTITUDE_BIAS_SATURATED;
                    } else if (next_bias < -ATTITUDE_BIAS_LIMIT_RADPS) {
                        next_bias=-ATTITUDE_BIAS_LIMIT_RADPS;
                        bias->flags |= ATTITUDE_BIAS_SATURATED;
                    }
                    bias->residual_radps[i] = next_bias;
                }
                bias->flags |= ATTITUDE_BIAS_UPDATED;
            }
            for (i = 0u; i < 4u; i++)
                derivative[i] -= beta * gradient[i] * inverse_norm;
        }
    }
    for (i = 0u; i < 4u; i++) q[i] += derivative[i] * dt_s;
    if (Attitude_NormalizeQuaternion(q) == 0u) return 0u;
    memcpy(next_q_db, q, sizeof(q));
    *flags = mode;
    return 1u;
}

#ifdef FC_HOST_TEST
/* 保留旧纯数学接口；不开运行期补偿时不增加任何角速度扣减。 */
uint8_t Attitude_MadgwickStep(const float q_db[4],
    const float accel_mps2[3], const float gyro_radps[3], float beta,
    float dt_s, float next_q_db[4], uint8_t *flags)
{
    return Attitude_MadgwickCore(q_db, accel_mps2, gyro_radps, beta,
        dt_s, next_q_db, flags, 0, 0);
}
#endif

/* 样本调度入口：只按新序号处理，dt来自两次已接受的TIM5时间差。
 * 短暂失败恢复保留真实间隔；长间隔锁存重建请求，避免大步外推旧数据。 */
static uint8_t Attitude_UpdateInternal(AttitudeContext *state, const SensorMpuSample *sample,
    const SensorMagSample *mag, uint32_t sequence, uint32_t time_us)
{
    uint32_t elapsed_us;
    float candidate[4], dt_s;
    AttitudeBiasState bias_candidate;
    uint8_t flags;
    if (state == (AttitudeContext *)0) return 0u;
    state->bias.flags = 0u; /* 本次失败/重复输入不得续用旧VALID/UPDATED。 */
    elapsed_us = (uint32_t)(time_us - state->output.sample_time_us);
    if ((state->initialized != 0u) && (elapsed_us > ATTITUDE_MAX_GAP_US))
        state->needs_reinit = 1u;
    if ((sample == (const SensorMpuSample *)0) || (sample->valid == 0u) ||
        (Attitude_VectorFinite(sample->accel_mps2, 3u) == 0u) ||
        (Attitude_VectorFinite(sample->gyro_radps, 3u) == 0u)) {
        state->output.valid = 0u;
        state->output.flags = ATTITUDE_FLAG_INPUT_INVALID;
        return 0u;
    }
    if ((state->has_seen_sequence != 0u) &&
        (sequence == state->last_seen_sequence)) {
        /* 重复调用不续期；若已停更超过期限，旧输出也不能继续有效。 */
        if (state->needs_reinit != 0u) {
            state->output.valid = 0u;
            state->output.flags = ATTITUDE_FLAG_TIME_INVALID;
        }
        return 0u;
    }
    state->last_seen_sequence = sequence;
    state->has_seen_sequence = 1u;
    state->output.valid = 0u;
    if ((state->initialized == 0u) || (state->needs_reinit != 0u)) {
        if (Attitude_InitFromAccel(state, sample->accel_mps2, sequence, time_us) == 0u) return 0u;
        if (mag != 0 && mag->valid) {
            float w=state->output.q_db[0],x=state->output.q_db[1];
            float y=state->output.q_db[2],z=state->output.q_db[3];
            float mx=mag->magnetic[0],my=mag->magnetic[1],mz=mag->magnetic[2];
            float hx=(1-2*(y*y+z*z))*mx+2*(x*y-w*z)*my+2*(x*z+w*y)*mz;
            float hy=2*(x*y+w*z)*mx+(1-2*(x*x+z*z))*my+2*(y*z-w*x)*mz;
            float heading,c,s;
            if (hx*hx+hy*hy<1e-12f) {state->initialized=0u;state->output.valid=0u;return 0u;}
            heading=-atan2f(hy,hx);c=cosf(heading*.5f);s=sinf(heading*.5f);
            candidate[0]=c*w-s*z;candidate[1]=c*x-s*y;
            candidate[2]=c*y+s*x;candidate[3]=c*z+s*w;
            if (!Attitude_Commit(state,candidate,sequence,time_us,0.0f,
                ATTITUDE_FLAG_ACCEL_USED|ATTITUDE_FLAG_MAG_USED|ATTITUDE_FLAG_REINITIALIZED)) return 0u;
        }
        memcpy(state->bias.used_gyro_radps, sample->gyro_radps, sizeof(state->bias.used_gyro_radps));
        state->bias.flags = ATTITUDE_BIAS_VALID;
        return 1u;
    }
    if (elapsed_us == 0u) {
        state->output.flags = ATTITUDE_FLAG_TIME_INVALID;
        return 0u;
    }
    dt_s = (float)elapsed_us * 1.0e-6f;
    bias_candidate = state->bias;
    if (Attitude_MadgwickCore(state->output.q_db, sample->accel_mps2,
        sample->gyro_radps, state->beta, dt_s, candidate, &flags, &bias_candidate, mag) == 0u) {
        state->output.flags = ATTITUDE_FLAG_INPUT_INVALID;
        state->needs_reinit = 1u;
        return 0u;
    }
    if (Attitude_Commit(state, candidate, sequence, time_us, dt_s, flags) == 0u) return 0u;
    state->bias = bias_candidate; /* 姿态和bias均有效才提交，不发布半轮候选。 */
    return 1u;
}

#ifdef FC_HOST_TEST
/* 六轴回归入口，复用正式姿态更新核心。 */
uint8_t Attitude_Update(AttitudeContext *state, const SensorMpuSample *sample,
    uint32_t sequence, uint32_t time_us)
{ return Attitude_UpdateInternal(state,sample,0,sequence,time_us); }
#endif

uint8_t Attitude_Update9(AttitudeContext *state, const SensorMpuSample *sample,
    const SensorMagSample *mag, uint32_t sequence, uint32_t time_us)
{
    uint8_t ok,mag_ok=0u;
    if (state == 0) return 0u;
    if (mag && mag->valid && Attitude_VectorFinite(mag->magnetic,3u)) {
        float n=mag->magnetic[0]*mag->magnetic[0]+mag->magnetic[1]*mag->magnetic[1]+mag->magnetic[2]*mag->magnetic[2];
        mag_ok=(uint8_t)(Attitude_IsFinite(n) && n>1e-12f);
    }
    if (state->initialized && (uint32_t)(time_us-state->output.sample_time_us)>ATTITUDE_MAX_GAP_US) state->needs_reinit=1u;
    if (!mag_ok && (!state->initialized || state->needs_reinit)) {
        state->output.valid=0u;state->output.flags=ATTITUDE_FLAG_MAG_UNAVAILABLE;
        return 0u;
    }
    ok=Attitude_UpdateInternal(state,sample,mag_ok?mag:0,sequence,time_us);
    if (!(state->output.flags & ATTITUDE_FLAG_MAG_USED))
        state->output.flags |= ATTITUDE_FLAG_MAG_UNAVAILABLE;
    return ok;
}
