/* 学习版飞控纯算法：四元数倾斜P外环、三轴角速度PID及分配反馈。
 * 不访问OS、蓝牙或电机硬件；调用成功不表示解锁或允许输出动力。 */
#ifndef FLIGHT_CONTROL_H
#define FLIGHT_CONTROL_H

#include <stdint.h>
#include "attitude.h"

#define FLIGHT_CONTROL_AXES           3u
#define FLIGHT_CONTROL_MIN_DT_US   1000u
#define FLIGHT_CONTROL_MAX_GAP_US 50000u

typedef enum {
    FLIGHT_CONTROL_RATE = 0,        /* 直接给机身三轴rad/s，然后执行PID内环。 */
    FLIGHT_CONTROL_TILT             /* 四元数倾斜目标，先执行姿态P外环，然后在进行PID内环；yaw不保持航向。 */
} FlightControlMode;

typedef enum {
    FLIGHT_CONTROL_OK = 0,
    FLIGHT_CONTROL_PRIMED,          /* 首次/重建基准，本轮无活动输出。 */
    FLIGHT_CONTROL_NO_NEW_SAMPLE,   /* 不重复积分，不重新发有效命令。 */
    FLIGHT_CONTROL_STOPPED,         /* 合法零油门，valid=1但不是动力许可。 */
    FLIGHT_CONTROL_INVALID_ARGUMENT,
    FLIGHT_CONTROL_INVALID_PARAMS,
    FLIGHT_CONTROL_INVALID_SAMPLE,
    FLIGHT_CONTROL_INVALID_TARGET,
    FLIGHT_CONTROL_INVALID_TIME,
    FLIGHT_CONTROL_AMBIGUOUS_TILT,  /* 推力轴接近反向，恢复轴不唯一。 */
    FLIGHT_CONTROL_NUMERIC_ERROR,
    FLIGHT_CONTROL_INVALID_FEEDBACK /* 漏反馈、重复、错号或异常分配量。 */
} FlightControlResult;

typedef struct {
    float attitude_kp[2];           /* 倾斜XY，外环P增益，s^-1；不含航向P。 */
    float rate_kp[3];               /* 内环P增益：rad/s误差 -> 归一化修正，s/rad。 */
    float rate_ki[3];               /* 内环I增益：1/rad；积分项仍为归一化量。 */
    float rate_kd[3];               /* 内环D增益：D对测量求导，s^2/rad。 */
    float integral_limit[3];		/* I积分项的最大限制*/
    float output_limit[3];          /* 限制PID修正的最大值：各轴(0,1]，不是PWM或物理力矩。 */
    float d_cutoff_hz[3];           /* Kd>0时必须>0，一阶低通。 */
    float rate_limit_radps[3];		/* 限制目标转速最大值*/
} FlightControlParams;

typedef struct {
    FlightControlMode mode;
    float collective_01;           /* T:[0,1]，0停止，不自动加怠速。 */
    float rate_radps[3];            /* RATE模式：机身FLU三轴角速度。 */
    float q_db[4];                  /* TILT目标：机身B->世界D，与估计器同参考。 */
    float yaw_body_rate_radps;      /* TILT模式：机身Z速度，非欧拉yaw导数。 */
} FlightControlTarget;

typedef struct {
    SensorMpuSample mpu;			/* MPU数据*/
    uint32_t sequence;				/* MPU数据成功读取的序号，用于辨认新样本*/
    uint32_t sample_time_us;        /* MPU读取完成时刻，TIM5域。 */
    uint32_t now_us;                /* 同一TIM5域，仅检查新鲜度。 */
    AttitudeSnapshot attitude;     /* 姿态解算快照：仅TILT使用，必须与MPU同号同时间。 */
} FlightControlInput;

typedef struct {
    float collective_01;
    float rate_sp_radps[3];			/* 本轮的目标角速度*/
    float p_term[3], i_term[3], d_term[3]; /* 本轮实际使用的I，不是反馈后I。 */
    float raw_axis[3];              /* PID限幅前，供调试/饱和反馈。 */
    float axis[3];                  /* 限幅后R/P/Y，直接送现有Motor_MixX。 */
    float dt_s;
    uint32_t source_sequence;
    uint8_t valid;                 /* 完整性，不等于ARMED或可飞。 */
    FlightControlResult result;
} FlightControlOutput;

/* 动态状态由一个调用者私有持有，不直接跨任务共享/修改。
 * Step保存待提交记录，ApplyAllocation同轮完成I更新；不新增任务。 */
typedef struct {
    FlightControlParams params;   /*初始化时的参数*/
    float integral[3], last_rate[3], filtered_accel[3]; /*三轴积分项（I）；上次测量角速度（用于求D）；低通过滤后的角加速度；*/
    float pending_raw[3], pending_delta_i[3]; /*本轮PID请求；本轮准备增加的积分项I*/
    uint32_t last_sequence, last_sample_time_us, pending_sequence;
    FlightControlMode mode;
    uint8_t initialized, has_seen_sample, has_baseline, pending;
} FlightControlContext;

/* 按水平参考倾角和当前航向构造TILT目标；纯计算，不保持yaw航向。
 * 输入rad/rad/s：roll/pitch严格在(-pi/2,pi/2)，航向在[-pi,pi]。
 * T在[0,1]，调用方另限制操纵幅度；失败输出零油门水平目标。
 * q_DB=qz(yaw参考)⊗qy(pitch)⊗qx(roll)，不会把倾角叠加到当前姿态。 */
FlightControlResult FlightControl_MakeTiltTarget(float collective_01,
    float roll_rad, float pitch_rad, float yaw_reference_rad,
    float yaw_body_rate_radps, FlightControlTarget *out_target);

/* 提供零增益占位配置；限幅/截止值不是本机调参结果。空指针不操作。 */
void FlightControl_DefaultParams(FlightControlParams *params);
/* 验证并复制配置、清空状态；失败后上下文不可运行。 */
FlightControlResult FlightControl_Init(FlightControlContext *state,
                                      const FlightControlParams *params);
/* 仅用于已Init的上下文；清I/D/时间/反馈，保留已验证参数。 */
void FlightControl_Reset(FlightControlContext *state);
/* 只消费新MPU样本；真实dt、同帧姿态、最短四元数和三轴PID。
 * 输入、输出、上下文不得重叠。OK才需反馈；STOPPED是有效停止请求，
 * PRIMED/NO_NEW及错误输出均无效。错误清动态状态；重复不改变状态。 */
FlightControlResult FlightControl_Step(FlightControlContext *state,
    const FlightControlInput *input, const FlightControlTarget *target,
    FlightControlOutput *output);
/* Step->混控->命令换算成功后，同轮号与applied_R/P/Y提交一次。
 * 反馈是软件分配量，不是测得力矩；任一环节失败先Reset并丢弃命令。
 * 漏/错/重复反馈及非法量整组拒绝，不能继续使用未提交的输出。 */
FlightControlResult FlightControl_ApplyAllocation(FlightControlContext *state,
    uint32_t source_sequence, const float applied_axis[3]);



#endif
