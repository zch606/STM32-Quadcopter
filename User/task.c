// 飞控任务调度模块，负责传感器、遥控、电机与蓝牙任务的数据协作。
#include "task.h"
#include "hw290b.h"
#include "bluetooth.h"
#include "motor.h"
#include "remote_control.h"
#include "flight_safety.h"
#include "flight_watchdog.h"
#include "task_health.h"
#include "sensor_health_filter.h"
#include "fc_time.h"
#include "stm32f4xx.h"
#include <string.h>        // 固定大小观察快照，不使用动态内存
#include "flight_control.h"

// 定义任务栈（静态，仅本文件可见）
static OS_STK PPMTaskStk[PPM_TASK_STK];
static OS_STK MotorTaskStk[MOTOR_TASK_STK];
static OS_STK SensorTaskStk[SENSOR_TASK_STK];
static OS_STK BTTaskStk[BT_TASK_STK];
OS_STK StartTaskStk[START_TASK_STK];
// 定义全局变量
SensorData_t g_sensor;
OS_EVENT *g_motorRunSem;  // 电机信号量
volatile uint8_t g_os_ready = 0;
volatile uint32_t g_heartbeatCounter = 0;
static volatile HW290B_ReadStatus g_sensor_mpu_ok = HW290B_READ_FAIL;
static volatile uint8_t g_sensor_mpu_healthy = 0u;
static TaskHealthContext g_task_health;
static SensorHealthFilter g_mpu_health_filter;
static uint32_t g_mpu_read_failures; /* 真实读取失败累计，饱和到S32最大值。 */
static SensorMpuCalibration g_mpu_calibration;
static SensorGyroStartupCalibration g_gyro_startup;
/* Sensor任务独占算法状态，其他任务只复制g_sensor.attitude。 */
static AttitudeContext g_attitude;
static int32_t g_bias_wire[10];
static uint8_t g_bias_diag_visible; /* 与同轮F4副本一起发布。 */
/* 与本轮传感器数据一起发布。 */
static uint8_t g_gyro_cal_done = 0u;
static const TaskHealthLimits g_task_health_limits = {
    TASK_HEALTH_PPM_TIMEOUT_TICKS,
    TASK_HEALTH_SENSOR_TIMEOUT_TICKS,
    TASK_HEALTH_STARTUP_GRACE_TICKS
};
static volatile uint8_t g_watchdog_ready = 0u;
static volatile uint32_t g_task_health_stale_mask = TASK_HEALTH_STALE_NONE;
FlightSafetyContext g_flight_safety;
FlightSafetyDecision g_flight_safety_decision;

/* 完整循环结束后上报活性；取时与写票据不可被其他OS任务拆开。
 * OSTimeGet内部也有临界区，本工程方法3会保存并恢复原屏蔽状态。 */
static void Task_ReportHealthCompletion(TaskHealthChannel channel)
{
    uint32_t now_tick;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif

    OS_ENTER_CRITICAL();
    now_tick = OSTimeGet();
    (void)TaskHealth_Report(&g_task_health, channel, now_tick);
    OS_EXIT_CRITICAL();
}

/* 复制票据与取当前时刻必须来自同一现场，避免“旧现在减新票据”误报。
 * 临界区只做固定大小复制和取时，健康策略计算仍留在区外。 */
static uint8_t Task_ReadHealthDecision(TaskHealthDecision *decision)
{
    TaskHealthContext snapshot;
    uint32_t now_tick;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif

    OS_ENTER_CRITICAL();
    snapshot = g_task_health;
    now_tick = OSTimeGet();
    OS_EXIT_CRITICAL();
    return TaskHealth_Evaluate(&snapshot, &g_task_health_limits,
                               now_tick, decision);
}

/* FC_OBSERVE_TASK_BEGIN：电机任务私有的控制状态，蓝牙仅读取独立遥测帧。 */
typedef enum {
    MOTOR_LINK_LOCKED = 0, MOTOR_LINK_WAIT_CAL, MOTOR_LINK_WAIT_HEALTH,
    MOTOR_LINK_WAIT_RC, MOTOR_LINK_RC_STALE, MOTOR_LINK_WAIT_IMU,
    MOTOR_LINK_NEED_LOCK, MOTOR_LINK_HIGH_THROTTLE, MOTOR_LINK_GRAY,
    MOTOR_LINK_OK, MOTOR_LINK_CONTROL_ERROR, MOTOR_LINK_COMMAND_STALE,
    MOTOR_LINK_FAULT, MOTOR_LINK_ARM_CONFIRM, MOTOR_LINK_RECOVERING,
    MOTOR_LINK_IMU_STALE, MOTOR_LINK_ZERO_THROTTLE, MOTOR_LINK_SWITCH_OFF,
    MOTOR_LINK_CONTROL_PRIMED
} TaskMotorLinkReason;
typedef struct {
    MotorResolvedOutput actual;
    uint32_t command_age_us;
    RcArmPosition arm_position;
    TaskMotorLinkReason reason;
} TaskMotorLinkSnapshot;
typedef struct {
    TaskMotorLinkSnapshot snapshot;
    uint32_t last_rc_sequence;
    uint8_t lock_seen, arm_active;
    FlightControlInput last_good_input;
    uint32_t arm_started_us, gray_started_us, recovery_started_us;
    uint8_t input_seen, input_expired, use_cached_input, arm_pending, arm_frames;
    uint8_t gray_pending, recovery_pending;
    uint8_t last_output_active;
    uint8_t command_seen;
    uint32_t last_command_sample_us;
    TaskMotorLinkReason first_stop_reason;
    uint32_t stop_count;
    FlightSafetyState last_committed_state;
} TaskMotorLinkContext;
static TaskMotorLinkContext s_motor_link;
static int32_t g_motor_link_diag[10]; /* 每轮Motor发布，BT不依赖新IMU即可读取。 */
typedef enum {
    FC_OBSERVE_WAIT_CAL = 0, FC_OBSERVE_WAIT_IMU, FC_OBSERVE_WAIT_HEALTH,
    FC_OBSERVE_PRIMED, FC_OBSERVE_OK, FC_OBSERVE_ERROR,
    FC_OBSERVE_STOPPED, FC_OBSERVE_WAIT_RC, FC_OBSERVE_RC_STALE,
    FC_OBSERVE_RC_INVALID
} TaskObserveReason;
typedef struct {
    FlightControlOutput control;
    AttitudeSnapshot attitude;
    float measured_radps[3];
    MotorCommand calculated_command; /* 经过许可、时效和输出仲裁后才可提交。 */
    uint32_t input_sequence, sample_time_us;
    TaskObserveReason reason;
    RcPilotCommand pilot;          /* 本轮实际使用的RC来源，非BT另读的一帧。 */
} TaskFcObservation;

static FlightControlContext s_fc_observer;
static FlightControlTarget s_fc_target;
static TaskFcObservation s_fc_observation; /* Motor私有工作副本。 */
static uint8_t s_fc_observer_ready;
/* PPM和Sensor两个生产者共用一个待消费通知，不能累计旧样本任务。 */
static uint8_t g_motor_wake_pending;
static volatile uint32_t g_motor_wake_errors; /* 通知失败计数，供故障定位。 */

typedef enum {
    RC_TARGET_WAIT = 0, RC_TARGET_OK, RC_TARGET_STALE, RC_TARGET_INVALID
} TaskRcTargetReason;
typedef struct {
    RcPilotCommand pilot;
    uint32_t last_sequence, age_us;
    uint8_t stale_latched;
    TaskRcTargetReason reason;
    RcFrame last_good_frame;
    uint8_t frame_seen;
} TaskRcTargetState;
static TaskRcTargetState s_rc_target; /* 仅Motor任务所有，BT不得修改。 */

/* 使用Motor本轮已有完整副本：周期查帧龄，只对新号执行语义转换。
 * 已过期同号不能因TIM2整圈回绕复活；新号且合法/新鲜才恢复。 */
static void Task_ObserveRcUpdate(uint8_t has_frame, const RcFrame *frame)
{
    uint8_t i;
    RcPilotCommand pilot;
    uint8_t valid = (uint8_t)((has_frame != 0u) && (frame != 0) &&
        (frame->sequence != 0u) && (frame->channel_count == RC_CHANNEL_COUNT));
    if (valid != 0u) {
        for (i = 0u; i < RC_CHANNEL_COUNT; i++)
            if ((frame->channels[i] < RC_PPM_CHANNEL_MIN_US) ||
                (frame->channels[i] > RC_PPM_CHANNEL_MAX_US)) valid = 0u;
    }
    if ((valid != 0u) && (frame->sequence != s_rc_target.last_sequence) &&
        (RemoteControl_GetFrameAgeUs(frame) <= RC_FRAME_TIMEOUT_US) &&
        (RemoteControl_DecodeCommand(frame, &pilot) == RC_COMMAND_OK)) {
        s_rc_target.last_good_frame = *frame;
        s_rc_target.pilot = pilot;
        s_rc_target.last_sequence = frame->sequence;
        s_rc_target.frame_seen = 1u;
        s_rc_target.stale_latched = 0u;
    }
    s_rc_target.age_us = UINT32_MAX;
    s_rc_target.reason = RC_TARGET_WAIT;
    if (s_rc_target.frame_seen != 0u) {
        s_rc_target.age_us = RemoteControl_GetFrameAgeUs(&s_rc_target.last_good_frame);
        if (s_rc_target.age_us > RC_FRAME_TIMEOUT_US) s_rc_target.stale_latched = 1u;
        s_rc_target.reason = s_rc_target.stale_latched ? RC_TARGET_STALE : RC_TARGET_OK;
    }
    if (s_rc_target.reason != RC_TARGET_OK)
        memset(&s_rc_target.pilot, 0, sizeof(s_rc_target.pilot));
}
/* 通知只叫醒任务，数据仍在完整快照。临界区外Post，允许正常调度。
 * 至多一个待消费请求；错误释放锁存位，4ms超时路径仍可运行。 */
static void Task_RequestMotorWake(void)
{
    uint8_t post = 0u, err;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    OS_ENTER_CRITICAL();
    if (g_motor_wake_pending == 0u) {
        g_motor_wake_pending = 1u;
        post = 1u;
    }
    OS_EXIT_CRITICAL();
    if (post != 0u) {
        err = OSSemPost(g_motorRunSem);
        if (err != OS_ERR_NONE) {
            OS_ENTER_CRITICAL();
            g_motor_wake_pending = 0u;
            if (g_motor_wake_errors != UINT32_MAX) g_motor_wake_errors++;
            OS_EXIT_CRITICAL();
        }
    }
}

/* 只有成功Pend才消耗了一个通知；超时不误清稍后到达的待消费请求。 */
static void Task_AcknowledgeMotorWake(uint8_t err)
{
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    if (err == OS_ERR_NONE) {
        OS_ENTER_CRITICAL();
        g_motor_wake_pending = 0u;
        OS_EXIT_CRITICAL();
    }
}

/* 清除本轮控制结果及命令，避免继续使用旧的有效输出。 */
static void Task_ObserveClear(TaskFcObservation *snapshot,
                              FlightControlResult result)
{
    uint8_t i;
    memset(&snapshot->control, 0, sizeof(snapshot->control));
    snapshot->control.result = result;
    memset(&snapshot->calculated_command, 0, sizeof(snapshot->calculated_command));
    for (i = 0u; i < MOTOR_OUTPUT_COUNT; i++)
        snapshot->calculated_command.pulse_us[i] = MOTOR_STOP_PULSE_US;
}

/* 任务启动参数独立于纯模块的零增益默认值。 */
static void Task_ObserveInit(void)
{
    FlightControlParams params;
    uint8_t i;
    FlightControl_DefaultParams(&params);
    params.attitude_kp[0] = params.attitude_kp[1] = 2.0f;
    for (i = 0u; i < 3u; i++) {
        params.rate_kp[i] = 0.1f;
        params.rate_ki[i] = params.rate_kd[i] = 0.0f;
        params.output_limit[i] = 0.15f;
        params.rate_limit_radps[i] = 2.0f;
    }
    /* 沿用当前 Roll/Pitch 启动增益；Yaw保留原启动值。 */
    params.rate_kp[0] = 0.11f;
    params.rate_ki[0] = 0.050f;
    params.rate_kd[0] = 0.0015f;
    params.rate_kp[1] = 0.11f;
    params.rate_ki[1] = 0.050f;
    params.rate_kd[1] = 0.0018f;
    s_fc_observer_ready = (uint8_t)(FlightControl_Init(&s_fc_observer, &params)
                                                       == FLIGHT_CONTROL_OK);
    memset(&s_fc_target, 0, sizeof(s_fc_target));
    s_fc_target.mode = FLIGHT_CONTROL_TILT;
    s_fc_target.q_db[0] = 1.0f;      /* D系水平零航向q=[1,0,0,0]。 */
    s_fc_target.collective_01 = 0.0f; /* 无RC时不得回退到固定0.5。 */
    memset(&s_rc_target, 0, sizeof(s_rc_target));
    s_rc_target.age_us = UINT32_MAX;
    memset(&s_fc_observation, 0, sizeof(s_fc_observation));
    s_fc_observation.reason = FC_OBSERVE_WAIT_CAL;
    Task_ObserveClear(&s_fc_observation, FLIGHT_CONTROL_PRIMED);
    /* 不清通知锁存：PPM可能已在本任务开始前发出第一个通知。 */
}

static uint16_t s_ctrl_ack;
static uint8_t s_ctrl_result;
/* Yaw只有角速度内环；AP必须为零占位，不改变目标或解锁许可。 */
static void Task_CtrlService(void)
{
    BluetoothCtrlCommand command;
    FlightControlContext checked;
    FlightControlParams params;
    if (!Bluetooth_CtrlTakeCommand(&command)) return;
    s_ctrl_ack++;
    s_ctrl_result = 2u;
    if (!command.valid) return;
    if ((uint32_t)(FC_Time_NowUs()-command.received_us) > 200000u) {
        s_ctrl_result = 3u; return;
    }
    if (!s_fc_observer_ready) { s_ctrl_result = 4u; return; }
    params = s_fc_observer.params;
    if (command.gain[0] != 0u) return;
    params.rate_kp[2] = command.gain[1]/1000000.0f;
    params.rate_ki[2] = command.gain[2]/1000000.0f;
    params.rate_kd[2] = command.gain[3]/1000000.0f;
    if (FlightControl_Init(&checked, &params) != FLIGHT_CONTROL_OK) return;
    /* Ki变化清本轴旧积分，Kd变化清D滤波历史；其余轴与采样时间保持。
     * 参数阶跃仍可能改变输出，应回中稳定后修改，小步比较。 */
    if (params.rate_ki[2] != s_fc_observer.params.rate_ki[2])
        s_fc_observer.integral[2] = 0.0f;
    if (params.rate_kd[2] != s_fc_observer.params.rate_kd[2])
        s_fc_observer.filtered_accel[2] = 0.0f;
    s_fc_observer.params = params;
    s_ctrl_result = 1u;
}
/* 统一编码：角度/角速度乘1000，归一化量与增益乘1e6。 */
static int32_t Task_CtrlScaled(float value, float scale)
{
    float v = value*scale;
    if (!(v >= -2147483000.0f && v <= 2147483000.0f)) return 0;
    return (int32_t)(v + ((v>=0)?0.5f:-0.5f));
}
/* 50Hz整组记录，F6/F7成对入队；控制不等待蓝牙，不拼接旧RATE字段。 */
static void Task_CtrlRecord(void)
{
    static uint32_t last_us, last_sequence;
    int32_t data[20];
    const TaskFcObservation *o = &s_fc_observation;
    const FlightControlParams *p = &s_fc_observer.params;
    uint32_t now = FC_Time_NowUs(), flags;
    if ((uint32_t)(now-last_us)<20000u || o->input_sequence==0u ||
        o->input_sequence==last_sequence) return;
    last_us=now; last_sequence=o->input_sequence;
    data[0]=0; /* 无目标Yaw角度，保留原槽位。 */
    data[1]=Task_CtrlScaled(o->attitude.relative_yaw_rad, ATTITUDE_RAD_TO_DEG*1000.0f);
    data[2]=Task_CtrlScaled(o->control.rate_sp_radps[2], ATTITUDE_RAD_TO_DEG*1000.0f);
    data[3]=Task_CtrlScaled(o->measured_radps[2], ATTITUDE_RAD_TO_DEG*1000.0f);
    data[4]=Task_CtrlScaled(o->control.rate_sp_radps[2]-o->measured_radps[2], ATTITUDE_RAD_TO_DEG*1000.0f);
    data[5]=Task_CtrlScaled(o->control.p_term[2],1000000.0f);
    data[6]=Task_CtrlScaled(o->control.i_term[2],1000000.0f);
    data[7]=Task_CtrlScaled(o->control.d_term[2],1000000.0f);
    data[8]=Task_CtrlScaled(o->control.raw_axis[2],1000000.0f);
    data[9]=Task_CtrlScaled(o->control.axis[2],1000000.0f);
    data[10]=0; /* Yaw无AP外环，保留原槽位。 */
    data[11]=Task_CtrlScaled(p->rate_kp[2],1000000.0f);
    data[12]=Task_CtrlScaled(p->rate_ki[2],1000000.0f);
    data[13]=Task_CtrlScaled(p->rate_kd[2],1000000.0f);
    data[14]=Task_CtrlScaled(o->pilot.collective_01,1000000.0f);
    data[15]=(int32_t)TIM3->CCR1; data[16]=(int32_t)TIM3->CCR2;
    data[17]=(int32_t)TIM3->CCR3; data[18]=(int32_t)TIM3->CCR4;
    flags=(o->reason==FC_OBSERVE_OK ? 1u:0u) |
        (g_flight_safety_decision.motor_allowed ? 2u:0u) |
        (g_flight_safety_decision.latched_faults ? 4u:0u) |
        ((uint32_t)s_ctrl_result<<8) | ((uint32_t)(s_ctrl_ack & 0x7FFFu)<<16);
    data[19]=(int32_t)flags;
    Bluetooth_CtrlPublish(data);
}

/* 每次任务唤醒/超时都检查新鲜度，仅新有效样本推进两环。
 * 两环、混控和分配反馈同轮完成，提交前仍要复查安全条件。 */
static void Task_ObserveCycle(uint8_t healthy)
{
    FlightControlInput input;
    FlightControlOutput control;
    TaskFcObservation next;
    FlightControlResult result;
    MotorMixInput mix_input;
    MotorMixOutput mix_output;
    MotorMixResult mix_result;
    float applied[3] = {0.0f, 0.0f, 0.0f};
    uint8_t cal_done;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    memset(&input, 0, sizeof(input));
    OS_ENTER_CRITICAL();
    input.mpu = g_sensor.mpu_processed;
    input.attitude = g_sensor.attitude;
    input.sequence = g_sensor.mpu_read_seq;
    input.sample_time_us = g_sensor.mpu_read_finished_us;
    cal_done = g_gyro_cal_done;
    OS_EXIT_CRITICAL();
    /* 缺帧只复用完整快照；源号/采样时刻均不变，Step重复路径不积分。 */
    if (s_motor_link.use_cached_input != 0u) {
        input = s_motor_link.last_good_input;
    }
    input.now_us = FC_Time_NowUs();
    next = s_fc_observation;
    if (s_fc_observer_ready == 0u) {
        Task_ObserveClear(&next, FLIGHT_CONTROL_INVALID_PARAMS);
        next.reason = FC_OBSERVE_ERROR;
    } else if ((cal_done == 0u) || (healthy == 0u)) {
        FlightControl_Reset(&s_fc_observer);
        s_fc_target.collective_01 = 0.0f;
        Task_ObserveClear(&next, FLIGHT_CONTROL_INVALID_SAMPLE);
        next.reason = (cal_done == 0u) ? FC_OBSERVE_WAIT_CAL : FC_OBSERVE_WAIT_HEALTH;
    }
    else if (s_rc_target.reason != RC_TARGET_OK) {
        FlightControl_Reset(&s_fc_observer);
        memset(&s_fc_target, 0, sizeof(s_fc_target));
        s_fc_target.mode = FLIGHT_CONTROL_TILT;
        s_fc_target.q_db[0] = 1.0f;
        Task_ObserveClear(&next, FLIGHT_CONTROL_INVALID_TARGET);
        next.reason = (s_rc_target.reason == RC_TARGET_WAIT) ? FC_OBSERVE_WAIT_RC :
            ((s_rc_target.reason == RC_TARGET_STALE) ? FC_OBSERVE_RC_STALE :
                                                     FC_OBSERVE_RC_INVALID);
    }
    else {
        /* 新IMU才更新目标，避免同号把新的RC目标拼入旧控制结果。 */
        result = FLIGHT_CONTROL_OK;
        if ((s_fc_observer.has_seen_sample == 0u) ||
            (input.sequence != s_fc_observer.last_sequence)) {
            Task_CtrlService(); /* 与下方新样本控制计算在同一Motor更新边界采用。 */
            result = FlightControl_MakeTiltTarget(s_rc_target.pilot.collective_01,
                s_rc_target.pilot.roll_11 * RC_TARGET_ROLL_MAX_RAD,
                s_rc_target.pilot.pitch_11 * RC_TARGET_PITCH_MAX_RAD,
                input.attitude.relative_yaw_rad,
                s_rc_target.pilot.yaw_11 * RC_TARGET_YAW_MAX_RADPS, &s_fc_target);
        }
        if (result == FLIGHT_CONTROL_OK)
            result = FlightControl_Step(&s_fc_observer, &input, &s_fc_target, &control);
        else FlightControl_Reset(&s_fc_observer);
        if (result == FLIGHT_CONTROL_NO_NEW_SAMPLE) {
            /* 保留上次命令和原始时间戳，重复样本不积分、不续期。 */
            return;
        }
        Task_ObserveClear(&next, result);
        if (result == FLIGHT_CONTROL_OK) {
            next.control = control;
            mix_input.collective_01 = control.collective_01;
            mix_input.roll = control.axis[0];
            mix_input.pitch = control.axis[1];
            mix_input.yaw = control.axis[2];
            mix_result = Motor_MixX(&mix_input, &mix_output);
            if ((mix_result != MOTOR_MIX_OK) ||
                (Motor_MakeCommand(mix_result, &mix_output, control.source_sequence,
                    &next.calculated_command) != MOTOR_COMMAND_OK)) {
                result = FLIGHT_CONTROL_NUMERIC_ERROR;
            } else {
                applied[0] = mix_output.applied_roll;
                applied[1] = mix_output.applied_pitch;
                applied[2] = mix_output.applied_yaw;
                result = FlightControl_ApplyAllocation(&s_fc_observer,
                    control.source_sequence, applied);
            }
            if (result == FLIGHT_CONTROL_OK) {
                next.reason = FC_OBSERVE_OK;
            } else {
                /* 最后反馈失败也撤销已生成的计算命令，不保留旧活动值。 */
                FlightControl_Reset(&s_fc_observer);
                Task_ObserveClear(&next, result);
                next.reason = FC_OBSERVE_ERROR;
            }
        } else if (result == FLIGHT_CONTROL_STOPPED) {
            /* 合法零T是正常停止，不是控制错误；不调用活动混控或反馈。 */
            next.control = control;
            next.reason = FC_OBSERVE_STOPPED;
        } else {
            next.reason = (result == FLIGHT_CONTROL_PRIMED) ? FC_OBSERVE_PRIMED :
                          ((result == FLIGHT_CONTROL_INVALID_SAMPLE) ?
                            FC_OBSERVE_WAIT_IMU : FC_OBSERVE_ERROR);
        }
    }
    next.input_sequence = input.sequence;
    next.sample_time_us = input.sample_time_us;
    next.attitude = input.attitude;
    memcpy(next.measured_radps, input.mpu.gyro_radps, sizeof(next.measured_radps));
    next.pilot = s_rc_target.pilot;
    if ((cal_done == 0u) || (healthy == 0u))
        memset(&next.pilot, 0, sizeof(next.pilot));
    s_fc_observation = next;
}

/* 清动态控制和缓存，保留已验证参数；不直接写安全状态或TIM3。 */
static void Task_LinkResetControl(void)
{
    FlightControl_Reset(&s_fc_observer);
    Task_ObserveClear(&s_fc_observation, FLIGHT_CONTROL_PRIMED);
    s_fc_observation.reason = FC_OBSERVE_PRIMED;
}

/* 不接受NaN/Inf；此检查只保护完整缓存，不替代控制器的数值检查。 */
static uint8_t Task_LinkFinite(float value)
{
    return (uint8_t)((value <= 3.402823466e38f) && (value >= -3.402823466e38f));
}

/* 从本轮完整RC与同帧传感器生成安全输入；短暂读取失败使用完整有效缓存。
 * 记录锁定意图，申请时检查就绪/低油门并确认40ms，故障恢复需人工锁定200ms。 */
static void Task_LinkPrepare(FlightSafetyInput *input, const RcFrame *frame)
{
    AttitudeSnapshot attitude;
    FlightControlInput current;
    uint32_t sequence, sample_us, now_us;
    uint8_t processed_valid, calibrated, ready, new_frame = 0u, read_ok, i;
    float norm = 0.0f;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    OS_ENTER_CRITICAL();
    sequence = g_sensor.mpu_read_seq;
    sample_us = g_sensor.mpu_read_finished_us;
    processed_valid = g_sensor.mpu_processed.valid;
    attitude = g_sensor.attitude;
    memset(&current, 0, sizeof(current));
    current.mpu = g_sensor.mpu_processed;
    current.attitude = attitude;
    current.sequence = sequence;
    current.sample_time_us = sample_us;
    read_ok = (uint8_t)(g_sensor_mpu_ok == HW290B_READ_OK);
    calibrated = (uint8_t)((g_gyro_cal_done != 0u) &&
        (g_mpu_calibration.accel_valid != 0u) && (g_mpu_calibration.gyro_valid != 0u));
    OS_EXIT_CRITICAL();
    now_us = FC_Time_NowUs();
    input->input_tolerance = 1u;
    input->stop_faults = 0u;
    input->recovery_ready = 0u;
    s_motor_link.use_cached_input = 0u;
    /* 只对明确的物理读取失败复用旧输入；数值/配对错误不得被缓存掩盖。 */
    if ((read_ok != 0u) && (calibrated != 0u) && (processed_valid != 0u) &&
        (attitude.valid != 0u)) {
        for (i = 0u; i < 3u; i++)
            if (!Task_LinkFinite(current.mpu.gyro_radps[i]) ||
                !Task_LinkFinite(current.mpu.accel_mps2[i])) input->internal_error = 1u;
        for (i = 0u; i < 4u; i++) {
            if (!Task_LinkFinite(attitude.q_db[i])) input->internal_error = 1u;
            norm += attitude.q_db[i] * attitude.q_db[i];
        }
        if (!Task_LinkFinite(norm) || (norm < 1.0e-12f) ||
            (attitude.input_sequence != sequence) || (attitude.sample_time_us != sample_us))
            input->internal_error = 1u;
        if ((input->internal_error == 0u) && (sequence != 0u) &&
            ((attitude.flags & (ATTITUDE_FLAG_INPUT_INVALID | ATTITUDE_FLAG_TIME_INVALID)) == 0u) &&
            ((uint32_t)(now_us - sample_us) <= FLIGHT_CONTROL_MAX_GAP_US) &&
            ((s_motor_link.input_seen == 0u) ||
             (sequence != s_motor_link.last_good_input.sequence))) {
            s_motor_link.last_good_input = current;
            s_motor_link.input_seen = 1u;
            s_motor_link.input_expired = 0u;
        }
    }
    if ((s_motor_link.input_seen != 0u) &&
        ((uint32_t)(now_us - s_motor_link.last_good_input.sample_time_us) > FLIGHT_CONTROL_MAX_GAP_US))
        s_motor_link.input_expired = 1u;
    if ((read_ok == 0u) && (s_motor_link.input_seen != 0u) &&
        (s_motor_link.input_expired == 0u)) s_motor_link.use_cached_input = 1u;
    input->calibration_complete = calibrated;
    input->imu_healthy = (uint8_t)((s_motor_link.input_seen != 0u) &&
        (s_motor_link.input_expired == 0u) && (input->internal_error == 0u) &&
        ((s_motor_link.use_cached_input != 0u) ||
         ((read_ok != 0u) && (processed_valid != 0u) && (attitude.valid != 0u) &&
          (attitude.input_sequence == sequence) && (attitude.sample_time_us == sample_us) &&
          ((attitude.flags & (ATTITUDE_FLAG_INPUT_INVALID | ATTITUDE_FLAG_TIME_INVALID)) == 0u))));
    input->rc_fresh = (uint8_t)(s_rc_target.reason == RC_TARGET_OK);
    input->throttle_low = (uint8_t)((input->rc_fresh != 0u) &&
        (frame->channels[2] <= RC_THROTTLE_ZERO_US));
    input->fault_reset_request = 0u; /* 严重故障首版排除原因后重新上电。 */
    s_motor_link.snapshot.arm_position = RC_ARM_INVALID;
    if (input->rc_fresh != 0u) {
        frame = &s_rc_target.last_good_frame;
        input->throttle_low = (uint8_t)(frame->channels[2] <= RC_THROTTLE_ZERO_US);
        s_motor_link.snapshot.arm_position = RemoteControl_DecodeArmSwitch(frame);
        new_frame = (uint8_t)(frame->sequence != s_motor_link.last_rc_sequence);
        s_motor_link.last_rc_sequence = frame->sequence;
    }
    ready = (uint8_t)((input->startup_complete != 0u) && (input->startup_ok != 0u) &&
        (input->task_health_ok != 0u) && (calibrated != 0u) &&
        (input->imu_healthy != 0u) && (s_fc_observer_ready != 0u) &&
        (FlightWatchdog_IsStarted() != 0u));
    if (input->rc_fresh == 0u) {
        s_motor_link.lock_seen = s_motor_link.arm_pending = 0u;
        s_motor_link.gray_pending = 0u;
        s_motor_link.snapshot.reason = MOTOR_LINK_RC_STALE;
    } else if (s_motor_link.snapshot.arm_position == RC_ARM_LOCKED) {
        s_motor_link.arm_active = s_motor_link.arm_pending = s_motor_link.gray_pending = 0u;
        if (new_frame != 0u) s_motor_link.lock_seen = 1u;
        s_motor_link.snapshot.reason = MOTOR_LINK_LOCKED;
    } else if (s_motor_link.snapshot.arm_position == RC_ARM_TRANSITION) {
        /* 高档确认途中短暂回灰区，只取消计时，不吞掉这次明确操作。 */
        if (s_motor_link.arm_pending != 0u) s_motor_link.lock_seen = 1u;
        s_motor_link.arm_pending = 0u;
        if (s_motor_link.gray_pending == 0u) {
            s_motor_link.gray_pending = 1u;
            s_motor_link.gray_started_us = now_us;
        }
        if ((uint32_t)(now_us - s_motor_link.gray_started_us) > MOTOR_LINK_GRAY_GRACE_US) {
            s_motor_link.lock_seen = 0u;
            if (s_motor_link.arm_active != 0u) input->stop_faults |= FLIGHT_FAULT_SWITCH;
        }
        s_motor_link.snapshot.reason = MOTOR_LINK_GRAY;
    } else if (s_motor_link.snapshot.arm_position == RC_ARM_REQUEST) {
        s_motor_link.gray_pending = 0u;
        if (s_motor_link.arm_active != 0u) {
            s_motor_link.snapshot.reason = MOTOR_LINK_OK;
        } else if (s_motor_link.arm_pending != 0u) {
            if ((ready == 0u) || (input->throttle_low == 0u) ||
                (g_flight_safety.state != FLIGHT_SAFETY_DISARMED)) {
                s_motor_link.arm_pending = s_motor_link.lock_seen = 0u;
                s_motor_link.snapshot.reason = input->throttle_low ? MOTOR_LINK_NEED_LOCK : MOTOR_LINK_HIGH_THROTTLE;
            } else if (new_frame != 0u) {
                if (s_motor_link.arm_frames < 2u) s_motor_link.arm_frames++;
                if ((s_motor_link.arm_frames >= 2u) &&
                    ((uint32_t)(now_us - s_motor_link.arm_started_us) >= MOTOR_LINK_ARM_CONFIRM_US)) {
                    s_motor_link.arm_active = 1u;
                    s_motor_link.arm_pending = 0u;
                    s_motor_link.snapshot.reason = MOTOR_LINK_OK;
                }
            }
        } else if (new_frame != 0u) {
            if ((s_motor_link.lock_seen != 0u) && (ready != 0u) &&
                (input->throttle_low != 0u) && (g_flight_safety.state == FLIGHT_SAFETY_DISARMED)) {
                s_motor_link.arm_pending = 1u;
                s_motor_link.arm_frames = 1u;
                s_motor_link.arm_started_us = now_us;
                s_motor_link.snapshot.reason = MOTOR_LINK_ARM_CONFIRM;
            } else s_motor_link.snapshot.reason = input->throttle_low ? MOTOR_LINK_NEED_LOCK : MOTOR_LINK_HIGH_THROTTLE;
            s_motor_link.lock_seen = 0u;
        }
    }
    if ((ready == 0u) && (s_motor_link.snapshot.arm_position != RC_ARM_LOCKED)) {
        s_motor_link.arm_pending = s_motor_link.lock_seen = 0u;
        if (calibrated == 0u) s_motor_link.snapshot.reason = MOTOR_LINK_WAIT_CAL;
        else if (input->task_health_ok == 0u) s_motor_link.snapshot.reason = MOTOR_LINK_WAIT_HEALTH;
        else if (input->imu_healthy == 0u) s_motor_link.snapshot.reason = MOTOR_LINK_WAIT_IMU;
        else s_motor_link.snapshot.reason = (s_rc_target.reason == RC_TARGET_STALE) ?
            MOTOR_LINK_RC_STALE : MOTOR_LINK_WAIT_RC;
    }
    if (g_flight_safety.state == FLIGHT_SAFETY_FAILSAFE) {
        s_motor_link.arm_pending = s_motor_link.arm_active = s_motor_link.lock_seen = 0u;
        if ((ready != 0u) && (input->rc_fresh != 0u) && (input->throttle_low != 0u) &&
            (s_motor_link.snapshot.arm_position == RC_ARM_LOCKED) &&
            (read_ok != 0u) && (g_sensor_mpu_healthy != 0u)) {
            if (s_motor_link.recovery_pending == 0u) {
                s_motor_link.recovery_pending = 1u;
                s_motor_link.recovery_started_us = now_us;
            }
            input->recovery_ready = (uint8_t)((uint32_t)(now_us - s_motor_link.recovery_started_us) >= MOTOR_LINK_RECOVERY_US);
            if (input->recovery_ready != 0u) s_motor_link.lock_seen = 1u;
            s_motor_link.snapshot.reason = MOTOR_LINK_RECOVERING;
        } else s_motor_link.recovery_pending = 0u;
    } else s_motor_link.recovery_pending = 0u;
    input->arm_switch_active = s_motor_link.arm_active;
    /* 失联时让原状态机明确进入/保持FAILSAFE；恢复高档也不能清除它。
     * 只有真正的新鲜锁定档才能退出，不能用“没有收到高档”代替关开关。 */
    if (((g_flight_safety.state == FLIGHT_SAFETY_ARMED) && (input->rc_fresh == 0u)) ||
        ((g_flight_safety.state == FLIGHT_SAFETY_FAILSAFE) &&
         ((input->rc_fresh == 0u) || (s_motor_link.snapshot.arm_position != RC_ARM_LOCKED))))
        input->arm_switch_active = 1u;
    if (g_flight_safety.state == FLIGHT_SAFETY_FAULT) {
        s_motor_link.lock_seen = s_motor_link.arm_active = 0u;
        input->arm_switch_active = 0u;
        s_motor_link.snapshot.reason = MOTOR_LINK_FAULT;
    }
}

/* 计算错误撤销本次解锁；不伪造传感器故障位，也不自动续转。 */
static void Task_LinkReject(FlightSafetyInput *input, TaskMotorLinkReason reason)
{
    s_motor_link.lock_seen = s_motor_link.arm_active = 0u;
    if (reason == MOTOR_LINK_COMMAND_STALE) input->stop_faults |= FLIGHT_FAULT_COMMAND;
    else input->internal_error = 1u;
    (void)FlightSafety_Update(&g_flight_safety, input, &g_flight_safety_decision);
    s_motor_link.snapshot.reason = reason;
    Task_LinkResetControl();
}

/* 唯一真实提交：旧缓存按原样本时刻到期，干运行无条件关闭动力许可。
 * 每次先构造四路停止；只有完整计算、同号、许可及当前时效同时成立才复制。 */
static MotorGuardResult Task_LinkCommit(FlightSafetyInput *input, const RcFrame *frame)
{
    MotorCommand command = {{1000u, 1000u, 1000u, 1000u}, 0u, 0u};
    FlightSafetyDecision actual_decision = g_flight_safety_decision;
    MotorGuardResult result;
    uint32_t now_us = FC_Time_NowUs();
    uint8_t output_active = 0u, i;
    int32_t diag[10];
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    if (s_rc_target.frame_seen != 0u) frame = &s_rc_target.last_good_frame;
    s_motor_link.snapshot.command_age_us = UINT32_MAX;
    if (s_fc_observation.input_sequence != 0u)
        s_motor_link.snapshot.command_age_us = (uint32_t)(now_us - s_fc_observation.sample_time_us);
    if (g_flight_safety_decision.motor_allowed != 0u) {
        if ((s_rc_target.reason != RC_TARGET_OK) ||
            (RemoteControl_GetFrameAgeUs(frame) > RC_FRAME_TIMEOUT_US)) {
            input->rc_fresh = 0u;
            s_motor_link.lock_seen = s_motor_link.arm_active = 0u;
            (void)FlightSafety_Update(&g_flight_safety, input, &g_flight_safety_decision);
            s_motor_link.snapshot.reason = MOTOR_LINK_RC_STALE;
            Task_LinkResetControl();
        } else if (s_rc_target.pilot.collective_01 == 0.0f) {
            /* 新RC零油门立即取消旧活动命令，不等下一个IMU；解锁许可保留。 */
            if (s_fc_observation.calculated_command.valid != 0u) Task_LinkResetControl();
        } else if (s_motor_link.snapshot.command_age_us > FLIGHT_CONTROL_MAX_GAP_US) {
            Task_LinkReject(input, MOTOR_LINK_COMMAND_STALE);
        } else if ((s_fc_observation.reason == FC_OBSERVE_ERROR) ||
                   (s_fc_observation.reason == FC_OBSERVE_WAIT_IMU)) {
            Task_LinkReject(input, MOTOR_LINK_CONTROL_ERROR);
        } else if (s_fc_observation.reason == FC_OBSERVE_PRIMED) {
            s_motor_link.snapshot.reason = MOTOR_LINK_CONTROL_PRIMED;
        } else if (s_fc_observation.reason == FC_OBSERVE_OK) {
            if ((s_fc_observation.calculated_command.valid == 0u) ||
                (s_fc_observation.control.valid == 0u) ||
                (s_fc_observation.input_sequence == 0u) ||
                (s_fc_observation.calculated_command.source_sequence != s_fc_observation.input_sequence) ||
                (s_fc_observation.control.source_sequence != s_fc_observation.input_sequence))
                Task_LinkReject(input, MOTOR_LINK_CONTROL_ERROR);
            else {
                command = s_fc_observation.calculated_command;
            }
        }
    }
    actual_decision = g_flight_safety_decision;
    /* DRY也先验证逻辑许可下的完整命令，不能因为最后停机而掩盖坏PWM。 */
    result = MotorOutputGuard_Resolve(&command, &actual_decision, &s_motor_link.snapshot.actual);
    if (result == MOTOR_GUARD_ACCEPTED) {
        s_motor_link.command_seen = 1u;
        s_motor_link.last_command_sample_us = s_fc_observation.sample_time_us;
    }
    if ((result == MOTOR_GUARD_INVALID_PULSE) || (result == MOTOR_GUARD_INVALID_ARGUMENT)) {
        Task_LinkReject(input, MOTOR_LINK_CONTROL_ERROR);
        actual_decision.motor_allowed = 0u;
        MotorOutputGuard_SetStop(&s_motor_link.snapshot.actual);
    }
#if S6_03_MOTOR_LINK_MODE == 1u
    actual_decision.motor_allowed = 0u; /* DRY真实出口独立锁死，不依赖操作者位置。 */
    MotorOutputGuard_SetStop(&s_motor_link.snapshot.actual);
#endif
    result = Motor_Commit(&command, &actual_decision);
    if (g_flight_safety_decision.state == FLIGHT_SAFETY_FAULT)
        s_motor_link.snapshot.reason = MOTOR_LINK_FAULT;
    else if (g_flight_safety_decision.state == FLIGHT_SAFETY_FAILSAFE) {
        if (s_motor_link.snapshot.reason != MOTOR_LINK_RECOVERING) {
            if (g_flight_safety_decision.latched_faults & FLIGHT_FAULT_COMMAND)
                s_motor_link.snapshot.reason = MOTOR_LINK_COMMAND_STALE;
            else if (g_flight_safety_decision.latched_faults & FLIGHT_FAULT_IMU)
                s_motor_link.snapshot.reason = MOTOR_LINK_IMU_STALE;
            else if (g_flight_safety_decision.latched_faults & FLIGHT_FAULT_SWITCH)
                s_motor_link.snapshot.reason = MOTOR_LINK_GRAY;
            else s_motor_link.snapshot.reason = MOTOR_LINK_RC_STALE;
        }
    }
    if ((g_flight_safety_decision.state == FLIGHT_SAFETY_ARMED) &&
        (s_motor_link.last_committed_state != FLIGHT_SAFETY_ARMED))
        s_motor_link.first_stop_reason = MOTOR_LINK_LOCKED;
    /* 只记录实际转换；零油门正常停止也有证据，不按Motor轮次重复计数。 */
    for (i = 0u; i < MOTOR_OUTPUT_COUNT; i++)
        if ((g_flight_safety_decision.motor_allowed != 0u) &&
            (command.pulse_us[i] > MOTOR_STOP_PULSE_US)) output_active = 1u;
    if (((s_motor_link.last_committed_state == FLIGHT_SAFETY_ARMED) &&
         (g_flight_safety_decision.state != FLIGHT_SAFETY_ARMED)) ||
        ((s_motor_link.last_output_active != 0u) && (output_active == 0u))) {
        TaskMotorLinkReason stop_reason = s_motor_link.snapshot.reason;
        if (stop_reason == MOTOR_LINK_LOCKED) stop_reason = MOTOR_LINK_SWITCH_OFF;
        if ((g_flight_safety_decision.state == FLIGHT_SAFETY_ARMED) &&
            (s_rc_target.pilot.collective_01 == 0.0f)) stop_reason = MOTOR_LINK_ZERO_THROTTLE;
        if (s_motor_link.first_stop_reason == MOTOR_LINK_LOCKED)
            s_motor_link.first_stop_reason = stop_reason;
        if (s_motor_link.stop_count < 2147483647u) s_motor_link.stop_count++;
    }
    s_motor_link.last_output_active = output_active;
    s_motor_link.last_committed_state = g_flight_safety_decision.state;
    diag[0] = (int32_t)g_flight_safety_decision.state;
    diag[1] = (int32_t)(((g_flight_safety_decision.state == FLIGHT_SAFETY_ARMED) &&
        (s_rc_target.pilot.collective_01 == 0.0f)) ? MOTOR_LINK_ZERO_THROTTLE : s_motor_link.snapshot.reason);
    diag[2] = (int32_t)s_motor_link.first_stop_reason;
    diag[3] = s_motor_link.input_seen ? (int32_t)((uint32_t)(now_us - s_motor_link.last_good_input.sample_time_us) > 2147483647u ?
        2147483647u : (uint32_t)(now_us - s_motor_link.last_good_input.sample_time_us)) : -1;
    diag[4] = (s_rc_target.age_us == UINT32_MAX) ? -1 :
        (int32_t)((s_rc_target.age_us > 2147483647u) ? 2147483647u : s_rc_target.age_us);
    diag[5] = s_motor_link.command_seen ?
        (int32_t)(((uint32_t)(now_us - s_motor_link.last_command_sample_us) > 2147483647u) ?
        2147483647u : (uint32_t)(now_us - s_motor_link.last_command_sample_us)) : -1;
    diag[6] = (int32_t)g_mpu_read_failures;
    diag[7] = (int32_t)g_task_health_stale_mask;
    diag[8] = (int32_t)s_motor_link.snapshot.arm_position;
    diag[9] = (int32_t)s_motor_link.stop_count;
    OS_ENTER_CRITICAL();
    memcpy(g_motor_link_diag, diag, sizeof(diag));
    OS_EXIT_CRITICAL();
    return result;
}
/* FC_OBSERVE_TASK_END */

/* 启动任务优先级最高。失败时保持未就绪，保留现场，禁止部分业务启动。
 * 优先级 0 表示信号量创建失败。 */
static volatile INT8U g_boot_failed_prio;
static volatile INT8U g_boot_error;

static void Task_BootFailed(INT8U prio, INT8U error)
{
    g_boot_failed_prio = prio;
    g_boot_error = error;
    g_os_ready = 0u;
    for (;;) { __WFI(); }
}

// StartTask 实现
void StartTask(void *p_arg)
{
    (void)p_arg;
    INT8U err;

	FlightSafety_Init(&g_flight_safety);
    (void)TaskHealth_Init(&g_task_health, OSTimeGet());
    SensorHealthFilter_Init(&g_mpu_health_filter);
    /* 加载六面标定结果，陀螺仪偏置由本次上电的静止样本确定。 */
    SensorProcess_MpuCalibrationInit(&g_mpu_calibration);
    SensorProcess_GyroStartupInit(&g_gyro_startup, FC_Time_NowUs());
    (void)Attitude_Reset(&g_attitude, ATTITUDE_DEFAULT_BETA);
    g_motorRunSem = OSSemCreate(0);
    if (g_motorRunSem == NULL) Task_BootFailed(0u, OS_ERR_PEVENT_NULL);
  
    err = OSTaskCreateExt(Task_PPM_Parse, (void *)0,
                    &PPMTaskStk[PPM_TASK_STK-1], PPM_TASK_PRIO, PPM_TASK_PRIO,
                    &PPMTaskStk[0], PPM_TASK_STK, (void *)0,
                    OS_TASK_OPT_STK_CHK | OS_TASK_OPT_STK_CLR);
    if (err != OS_ERR_NONE) Task_BootFailed(PPM_TASK_PRIO, err);
    err = OSTaskCreateExt(Task_Motor_Control, (void *)0,
                    &MotorTaskStk[MOTOR_TASK_STK-1], MOTOR_TASK_PRIO, MOTOR_TASK_PRIO,
                    &MotorTaskStk[0], MOTOR_TASK_STK, (void *)0,
                    OS_TASK_OPT_STK_CHK | OS_TASK_OPT_STK_CLR);
    if (err != OS_ERR_NONE) Task_BootFailed(MOTOR_TASK_PRIO, err);
    err = OSTaskCreateExt(Task_Sensor_Read, (void *)0,
                    &SensorTaskStk[SENSOR_TASK_STK-1], SENSOR_TASK_PRIO, SENSOR_TASK_PRIO,
                    &SensorTaskStk[0], SENSOR_TASK_STK, (void *)0,
                    OS_TASK_OPT_STK_CHK | OS_TASK_OPT_STK_CLR);
    if (err != OS_ERR_NONE) Task_BootFailed(SENSOR_TASK_PRIO, err);
    err = OSTaskCreateExt(Task_Bluetooth_TX, (void *)0,
                    &BTTaskStk[BT_TASK_STK-1], BT_TASK_PRIO, BT_TASK_PRIO,
                    &BTTaskStk[0], BT_TASK_STK, (void *)0,
                    OS_TASK_OPT_STK_CHK | OS_TASK_OPT_STK_CLR);
    if (err != OS_ERR_NONE) Task_BootFailed(BT_TASK_PRIO, err);

#if OS_TASK_NAME_EN > 0u
    OSTaskNameSet(START_TASK_PRIO,  (INT8U *)(void *)"Task_Start",  &err);
    OSTaskNameSet(PPM_TASK_PRIO,    (INT8U *)(void *)"Task_PPM",    &err);
    OSTaskNameSet(MOTOR_TASK_PRIO,  (INT8U *)(void *)"Task_Motor",  &err);
    OSTaskNameSet(SENSOR_TASK_PRIO, (INT8U *)(void *)"Task_Sensor", &err);
    OSTaskNameSet(BT_TASK_PRIO,     (INT8U *)(void *)"Task_BT",     &err);
#endif

    /* 调度和跟踪已初始化，业务资源齐备。保留 BSP 配置的节拍优先级 14。 */
    SysTick->LOAD = SystemCoreClock / OS_TICKS_PER_SEC - 1u;
    SysTick->VAL = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
    g_os_ready = 1u;
    /* 创建全部关键任务后启动IWDG；此后只有电机任务拥有周期刷新权。 */
    g_watchdog_ready = FlightWatchdog_Start();
    (void)OSTaskDel(OS_PRIO_SELF);
    while (1) {
    }
}

// 以下实现四个任务函数

void Task_PPM_Parse(void *p_arg)
{
    (void)p_arg;
    RcFrame frame;                  // 当前任务自己的完整帧副本
    uint32_t last_sequence = 0u;   // 防止同一发布帧重复通知控制任务

    while (1) {
        // ReadLatest不会“取走”数据，因此必须比较sequence判断是否真的出现了新帧。
        if ((RemoteControl_ReadLatest(&frame) != 0u) &&
            (frame.sequence != last_sequence)) {
            last_sequence = frame.sequence;
            // TIM2 只登记中断并处理捕获，由 PPM 任务发现新帧后通知。
            Task_RequestMotorWake(); /* 和IMU合并，通知不等于新控制样本。 */
        }

        /* 没有新遥控帧也要报告任务活性；帧新鲜度由安全状态机单独判断。 */
        Task_ReportHealthCompletion(TASK_HEALTH_CHANNEL_PPM);

        // 1ms轮询远短于常见PPM帧周期，同时避免任务无数据时空转占满CPU。
        OSTimeDly(1u);
	}
}

/* 调用方持有共享数据临界区。WAIT/FAIL保留上一份完整数据，但不续期。
 * 失效标志锁存到下一次成功，避免长时间停更后计时器回绕让旧数据复活。 */
static void Task_UpdateHmcSnapshot(SensorData_t *snapshot,
    const HW290B_HMC5883L_Data *sample, HW290B_ReadStatus status,
    const HW290B_HmcDiagnostic *diagnostic, uint32_t finished_us)
{
    if (status == HW290B_READ_OK) {
        snapshot->hmc = *sample;
        snapshot->hmc_sequence++;
        if (snapshot->hmc_sequence == 0u) snapshot->hmc_sequence = 1u;
        snapshot->hmc_read_finished_us = finished_us;
        snapshot->hmc_sample_valid = 1u; /* 原始完整样本有效；磁场处理值另行发布。 */
    } else if ((snapshot->hmc_sample_valid != 0u) &&
        ((uint32_t)(finished_us - snapshot->hmc_read_finished_us) > HMC_SAMPLE_MAX_AGE_US)) {
        snapshot->hmc_sample_valid = 0u;
    }
    snapshot->hmc_diagnostic = *diagnostic;
}

/* 调度用OS节拍，数据时间戳用TIM5；两种计数不直接相减。
 * 当前1000 ticks/s对应每10 ticks启动一轮，目标100 Hz。 */
#define SENSOR_READ_TARGET_HZ 100u
#define SENSOR_READ_PERIOD_TICKS (OS_TICKS_PER_SEC / SENSOR_READ_TARGET_HZ)
#if (OS_TICKS_PER_SEC < SENSOR_READ_TARGET_HZ) || \
    ((OS_TICKS_PER_SEC % SENSOR_READ_TARGET_HZ) != 0u)
#error "Sensor period requires an integer number of OS ticks"
#endif

/* 调用方持有共享数据临界区，序号/时间戳/数据只在MPU完整读取成功时同轮前进。
 * 处理失败时保留上次数值供诊断，但有效位立即清零，不能用于姿态解算。 */
static void Task_UpdateMpuSnapshot(SensorData_t *snapshot,
    const HW290B_MPU6050_Data *raw, const SensorMpuSample *processed,
    uint8_t read_ok, uint8_t processed_ok, uint32_t finished_us)
{
    if (read_ok != 0u) {
        snapshot->mpu = *raw;
        snapshot->mpu_read_finished_us = finished_us;
        snapshot->mpu_read_seq++;
        if (snapshot->mpu_read_seq == 0u) snapshot->mpu_read_seq = 1u;
    }
    if ((read_ok != 0u) && (processed_ok != 0u) &&
        (processed->valid != 0u)) {
        snapshot->mpu_processed = *processed;
    } else {
        snapshot->mpu_processed.valid = 0u;
    }
}

/* 等待Sensor下一计划释放点，避免把工作耗时叠加到固定10 ms等待上。
 * 正常时：如本轮已用3 ticks，只再等待7 ticks；计划点仍按10 ticks递增。
 * 超期时：不补跑旧轮次，先等待1 tick让出CPU，醒来后重建周期基准。
 * OS计数回绕用无符号短差处理；允许节拍/抢占抖动，不代替实际MPU dt。 */
static void Task_WaitSensorPeriod(uint32_t *release_tick)
{
    uint32_t elapsed_ticks = (uint32_t)(OSTimeGet() - *release_tick);

    if (elapsed_ticks < SENSOR_READ_PERIOD_TICKS) {
        *release_tick += SENSOR_READ_PERIOD_TICKS;
        OSTimeDly(SENSOR_READ_PERIOD_TICKS - elapsed_ticks);
    } else {
        OSTimeDly(1u);
        *release_tick = OSTimeGet();
    }
}

/* 按100 Hz目标周期读取HW-290B；慢传感器继续按各自协议/期限处理。
 * MPU处理值仅在本轮读取和校准换算均成功时有效。 */
void Task_Sensor_Read(void *p_arg)
{
    (void)p_arg;
    HW290B_MPU6050_Data  mpu;
    HW290B_HMC5883L_Data hmc;
    HW290B_ReadStatus mpu_status, hmc_status;
    SensorMpuSample mpu_processed;
    uint8_t mpu_processed_ok;
    uint32_t mpu_read_finished_us;
    uint32_t sensor_published_us;
    uint32_t hmc_read_finished_us;
    HW290B_HmcDiagnostic hmc_diagnostic;
    SensorMagSample mag_processed = {{0},0};
    uint32_t mag_stamp=0u;
    int16_t mag_raw[3];
    uint32_t sensor_release_tick;
    uint32_t mpu_sequence = 0u; /* 私有成功读取号，与共享MPU快照号同规则前进。 */
    int32_t requested_beta;
    int32_t bias_wire[10];
    uint8_t bias_visible = 0u;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    sensor_release_tick = OSTimeGet();
    while (1) {
        // 读取MPU6050和HMC5883L数据
        mpu_status = HW290B_ReadMPU6050(&mpu);
        /* 当前只能记录I2C读取完成时刻，不冒充芯片内部采样时间。 */
        mpu_read_finished_us = FC_Time_NowUs();
        (void)SensorProcess_GyroStartupUpdate(&g_gyro_startup,
            (mpu_status == HW290B_READ_OK) ? &mpu : (const SensorMpuRaw *)0,
            (uint8_t)(mpu_status == HW290B_READ_OK), mpu_read_finished_us,
            &g_mpu_calibration);
        mpu_processed_ok = (uint8_t)((mpu_status == HW290B_READ_OK) &&
            (SensorProcess_ApplyMpu(&mpu, &g_mpu_calibration,
                                    &mpu_processed) != 0u));
        if (mpu_status == HW290B_READ_OK) {
            mpu_sequence++;
            if (mpu_sequence == 0u) mpu_sequence = 1u;
        }
        /* 用当前私有SI样本计算，浮点运算完全在共享临界区外。
         * 校准未完成/读失败传空样本，仅使姿态无效，不伪造新时间基准。 */
        /* Sensor独占算法状态：在更新边界只改增益，禁止Reset扰乱调参对照。
         * 即使本轮样本无效也可采用参数；这不把无效姿态变成有效。 */
        if (Bluetooth_AnoTakeBeta(&requested_beta) != 0u) {
            g_attitude.beta = (float)requested_beta / (float)BLUETOOTH_ANO_BETA_SCALE;
            Bluetooth_AnoBetaApplied(requested_beta);
        }
        if (Bluetooth_AnoTakeBiasComp(&requested_beta) != 0u) {
            if (Attitude_SetBiasCompensation(&g_attitude, (uint8_t)requested_beta) != 0u) {
                bias_visible = 1u;
                Bluetooth_AnoBiasCompApplied(requested_beta);
            }
        }
        hmc_status = HW290B_ReadHMC5883L(&hmc);
        hmc_read_finished_us = FC_Time_NowUs();
        HW290B_GetHmcDiagnostic(&hmc_diagnostic);
        if (hmc_status == HW290B_READ_OK) {
            mag_raw[0]=hmc.hx;mag_raw[1]=hmc.hy;mag_raw[2]=hmc.hz;
            (void)SensorProcess_ApplyMag(mag_raw,&mag_processed);
            mag_stamp=hmc_read_finished_us;
        }
        if ((uint32_t)(hmc_read_finished_us-mag_stamp)>250000u) mag_processed.valid=0u;
        (void)Attitude_Update9(&g_attitude,
            (mpu_processed_ok != 0u) ? &mpu_processed : (const SensorMpuSample *)0,
            &mag_processed, mpu_sequence, mpu_read_finished_us);
        Attitude_BiasToWire(&g_attitude, bias_wire);

        // 仅当读取成功时才更新全局数据
        OS_ENTER_CRITICAL();
        Task_UpdateMpuSnapshot(&g_sensor, &mpu, &mpu_processed,
                               (uint8_t)(mpu_status == HW290B_READ_OK),
                               mpu_processed_ok, mpu_read_finished_us);
        g_sensor.attitude = g_attitude.output;
        g_sensor.hmc_processed = mag_processed;
        memcpy(g_bias_wire, bias_wire, sizeof(bias_wire));
        g_bias_diag_visible = bias_visible;
        Task_UpdateHmcSnapshot(&g_sensor, &hmc, hmc_status,
                              &hmc_diagnostic, hmc_read_finished_us);
        g_sensor_mpu_ok = mpu_status;
        g_gyro_cal_done = g_mpu_calibration.gyro_valid;
        /* 只在传感器完成一次真实读取后累计，避免MotorTask重复计算同一失败样本。 */
        if ((mpu_status != HW290B_READ_OK) && (g_mpu_read_failures < 2147483647u))
            g_mpu_read_failures++;
        (void)SensorHealthFilter_Record(&g_mpu_health_filter,
                                        (uint8_t)(mpu_status == HW290B_READ_OK),
                                        IMU_READ_FAILURE_LIMIT);
        g_sensor_mpu_healthy = g_mpu_health_filter.healthy;
        g_sensor.updated++;
        sensor_published_us = FC_Time_NowUs();
        g_sensor.published_us = sensor_published_us;
        OS_EXIT_CRITICAL();

        /* 读取失败仍表示任务完成了一轮；卡在I2C内部时此票据不会更新。 */
        Task_ReportHealthCompletion(TASK_HEALTH_CHANNEL_SENSOR);

        /* FC_OBSERVE_SENSOR_NOTIFY_BEGIN：整帧和健康票据都先完成，
         * 然后在临界区外通知；失败数据也通知任务及时撤销观察结果。 */
        Task_RequestMotorWake();
        /* FC_OBSERVE_SENSOR_NOTIFY_END */

        Task_WaitSensorPeriod(&sensor_release_tick);
    }
}

void Task_Motor_Control(void *p_arg)
{
    (void)p_arg;
	uint8_t err;
    uint8_t has_frame;
    RcFrame frame = {0};                  // 电机任务使用的私有完整帧快照
    FlightSafetyInput safety_input = {0}; // 每周期重新生成，不沿用过期判断
    TaskHealthDecision health_decision;
    uint8_t health_eval_ok;
    uint8_t motor_wait_ok;
    uint8_t safety_update_ok;
    MotorGuardResult guard_result;
    Task_ObserveInit();
    memset(&s_motor_link, 0, sizeof(s_motor_link));
    MotorOutputGuard_SetStop(&s_motor_link.snapshot.actual);
	
    while (1) {

		/* 新帧可提前唤醒；失联时仍最多每4 ms检查一次安全条件。 */
        OSSemPend(g_motorRunSem, FLIGHT_SAFETY_PERIOD_TICKS, &err);
        Task_AcknowledgeMotorWake(err);

        has_frame = RemoteControl_ReadLatest(&frame);
        health_eval_ok = Task_ReadHealthDecision(&health_decision);
        motor_wait_ok = (uint8_t)((err == OS_ERR_NONE) ||
                                  (err == OS_ERR_TIMEOUT));
        if (motor_wait_ok == 0u) {
            /* 信号量类型、空指针等OS错误说明周期等待链本身已经不可信。 */
            health_decision.healthy = 0u;
            health_decision.stale_mask |= TASK_HEALTH_STALE_INTERNAL;
        }
        g_task_health_stale_mask = health_decision.stale_mask;
        safety_input.startup_complete = g_os_ready;
        safety_input.startup_ok = (uint8_t)((g_os_ready != 0u) &&
                                            (g_watchdog_ready != 0u));
        /* 票据迟到仅告警，OS/健康计算异常仍失败关闭。输入时效由各自缓存检查。 */
        safety_input.task_health_ok = (uint8_t)((health_eval_ok != 0u) &&
            (motor_wait_ok != 0u) && ((health_decision.stale_mask & TASK_HEALTH_STALE_INTERNAL) == 0u));
        safety_input.internal_error = 0u;
        /* 解锁与驾驶目标共享本轮完整RC，IMU校准/时效不是固定常量。 */
        Task_ObserveRcUpdate(has_frame, &frame);
        Task_LinkPrepare(&safety_input, &frame);

        safety_update_ok = FlightSafety_Update(&g_flight_safety, &safety_input,
                                               &g_flight_safety_decision);

        /* 状态转换清历史；干运行也走同样的控制/安全链，最后才关闭实际许可。 */
        if (g_flight_safety_decision.state_changed != 0u) Task_LinkResetControl();
        Task_ObserveCycle((uint8_t)((safety_update_ok != 0u) &&
            (health_eval_ok != 0u) && (motor_wait_ok != 0u) &&
            (safety_input.task_health_ok != 0u) && (g_os_ready != 0u) &&
            (g_watchdog_ready != 0u) && (FlightWatchdog_IsStarted() != 0u)));
        guard_result = Task_LinkCommit(&safety_input, &frame);
        Task_CtrlRecord();

        /* 正确提交后才允许喂狗。严重内部错误仍停止服务。 */
        if ((safety_update_ok != 0u) &&
            (health_eval_ok != 0u) &&
            (motor_wait_ok != 0u) &&
            (safety_input.task_health_ok != 0u) &&
            (g_flight_safety_decision.state != FLIGHT_SAFETY_FAULT) &&
            (guard_result != MOTOR_GUARD_INVALID_ARGUMENT) &&
            (g_watchdog_ready != 0u)) {
            (void)FlightWatchdog_ServiceFromMotorTask();
        }
    }
}

/* ATTITUDE_TELEMETRY_TASK_BEGIN */
/* 只复制需要的同轮数据，避免整份HMC诊断占栈；临界区内没有串口发送。
 * 直接读取Sensor发布快照，不依赖RC、油门、CH5或控制器观察是否有效。 */
static void Task_AttitudeTelemetrySnapshot(BluetoothTelemetrySample *sample)
{
    uint8_t i;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    OS_ENTER_CRITICAL();
    sample->mpu_sequence = g_sensor.attitude.input_sequence;
    /* 磁场显示直接来自正常样本，删除旧板ABC显示旁路。 */
    sample->mag_display_sequence = g_sensor.hmc_sequence;
    sample->mag_display_time_us = g_sensor.hmc_read_finished_us;
    sample->mag_display_available = (uint8_t)(g_sensor.hmc_sequence != 0u);
    sample->mag_display_valid = g_sensor.hmc_processed.valid;
    memcpy(sample->mag_calibrated,g_sensor.hmc_processed.magnetic,sizeof(sample->mag_calibrated));
    memcpy(sample->bias, g_bias_wire, sizeof(sample->bias));
    sample->bias_visible = g_bias_diag_visible;
    sample->mpu_time_us = g_sensor.attitude.sample_time_us;
    sample->raw_mpu_sequence = g_sensor.mpu_read_seq;
    sample->raw_mpu_time_us = g_sensor.mpu_read_finished_us;
    sample->attitude_valid = g_sensor.attitude.valid;
    sample->attitude_flags = g_sensor.attitude.flags;
    sample->accel_calibrated = g_mpu_calibration.accel_valid;
    sample->gyro_calibrated = g_gyro_cal_done;
    sample->calibrated = (uint8_t)(sample->accel_calibrated && sample->gyro_calibrated);
    sample->raw_mpu_valid = (uint8_t)(g_sensor_mpu_ok == HW290B_READ_OK);
    sample->mpu_raw[0] = g_sensor.mpu.ax; sample->mpu_raw[1] = g_sensor.mpu.ay;
    sample->mpu_raw[2] = g_sensor.mpu.az; sample->mpu_raw[3] = g_sensor.mpu.gx;
    sample->mpu_raw[4] = g_sensor.mpu.gy; sample->mpu_raw[5] = g_sensor.mpu.gz;
    sample->attitude_dt_s = g_sensor.attitude.dt_s;
    for (i = 0u; i < 4u; ++i) sample->q_db[i] = g_sensor.attitude.q_db[i];
    sample->euler_rad[0] = g_sensor.attitude.roll_rad;
    sample->euler_rad[1] = g_sensor.attitude.pitch_rad;
    sample->euler_rad[2] = g_sensor.attitude.relative_yaw_rad;
    sample->mpu_valid = g_sensor.mpu_processed.valid;
    sample->hmc_sequence = g_sensor.hmc_sequence;
    sample->hmc_time_us = g_sensor.hmc_read_finished_us;
    sample->hmc_valid = g_sensor.hmc_sample_valid;
    for (i = 0u; i < 3u; ++i) {
        sample->accel_mps2[i] = g_sensor.mpu_processed.accel_mps2[i];
        sample->gyro_radps[i] = g_sensor.mpu_processed.gyro_radps[i];
    }
    sample->hmc_raw[0] = g_sensor.hmc.hx;
    sample->hmc_raw[1] = g_sensor.hmc.hy;
    sample->hmc_raw[2] = g_sensor.hmc.hz;
    memcpy(sample->safety, g_motor_link_diag, sizeof(sample->safety));
    OS_EXIT_CRITICAL();
}

/* 仅BT私有的源更新记录。过期后锁存，避免同一旧样本在TIM5整圈后复活。
 * changed_at是BT看到来源变化的时刻；stamp仍是实际采样完成时间。 */
typedef struct {
    uint32_t sequence, stamp, changed_at;
    uint8_t seen, expired;
} TaskAnoSource;

/* 只有新来源才能解除过期；不把重复发送当作传感器重新采样。 */
static uint8_t Task_AnoSourceFresh(TaskAnoSource *source, uint32_t sequence,
    uint32_t stamp, uint32_t now_us, uint32_t limit_us)
{
    if ((source->seen == 0u) || (sequence != source->sequence) || (stamp != source->stamp)) {
        source->seen = 1u;
        source->sequence = sequence; source->stamp = stamp;
        source->changed_at = now_us;
        source->expired = (uint8_t)(((sequence == 0u) && (stamp == 0u)) ||
            ((uint32_t)(now_us - stamp) > limit_us));
    } else if ((uint32_t)(now_us - source->changed_at) > limit_us) source->expired = 1u;
    return (uint8_t)((source->expired == 0u) && ((uint32_t)(now_us - stamp) <= limit_us));
}

/* 一次只编码/发送完整一帧，缓冲有界，串口访问均在快照临界区外。 */
static void Task_BluetoothSendAno(const BluetoothTelemetrySample *sample,
    uint8_t frame_id, uint32_t now_us)
{
    uint8_t frame[BLUETOOTH_TELEMETRY_MAX];
    uint16_t i, length;
    length = Bluetooth_EncodeAno(sample, frame_id, now_us, frame, sizeof(frame));
    for (i = 0u; i < length; ++i) Bluetooth_SendByte(frame[i]);
}

/* 蓝牙任务按独立周期发送最新有效数据，过期后不补发。 */
void Task_Bluetooth_TX(void *p_arg)
{
    (void)p_arg;
    BluetoothTelemetrySample sample;
    TaskAnoSource pose_source = {0}, mpu_source = {0}, hmc_source = {0}, mag_source = {0};
    uint32_t now_us = FC_Time_NowUs(), last = now_us, status_last = now_us;
    uint32_t safety_last = now_us;
    uint8_t status_due;
    for (;;) {
        OSTimeDly(2u);
        now_us = FC_Time_NowUs();
        Bluetooth_AnoParameterPoll(now_us); /* 不等待50ms显示周期才处理调参。 */
        Bluetooth_CtrlTransmit();
        now_us = FC_Time_NowUs();
        if ((uint32_t)(now_us - last) < ANO_TELEMETRY_TX_US) continue;
        last = now_us;
        status_due = (uint8_t)((uint32_t)(now_us - status_last) >= ANO_STATUS_TX_US);
        if (status_due != 0u) status_last = now_us;
        Task_AttitudeTelemetrySnapshot(&sample);
        now_us = FC_Time_NowUs();
        /* 清除的是发送副本有效位，不改g_sensor、控制状态或采样时间。 */
        if (!Task_AnoSourceFresh(&pose_source, sample.mpu_sequence,
            sample.mpu_time_us, now_us, 50000u)) sample.attitude_valid = 0u;
        if (!Task_AnoSourceFresh(&mpu_source, sample.raw_mpu_sequence,
            sample.raw_mpu_time_us, now_us, 50000u)) {
            sample.mpu_valid = 0u;
            sample.raw_mpu_valid = 0u; /* 防止长时间后旧原始计数因TIM5回绕复活。 */
        }
        if (!Task_AnoSourceFresh(&hmc_source, sample.hmc_sequence,
            sample.hmc_time_us, now_us, 250000u)) sample.hmc_valid = 0u;
        if (!Task_AnoSourceFresh(&mag_source, sample.mag_display_sequence,
            sample.mag_display_time_us, now_us, 250000u)) sample.mag_display_available = 0u;
#if (BLUETOOTH_ANO_POSE_FRAMES & 1u) != 0u
        Task_BluetoothSendAno(&sample, BLUETOOTH_ANO_EULER, now_us);
#endif
#if (BLUETOOTH_ANO_POSE_FRAMES & 2u) != 0u
        Task_BluetoothSendAno(&sample, BLUETOOTH_ANO_QUATERNION, now_us);
#endif
        /* 标准01刷新校准后FC_ACC/GYR，倍率见协议文档。 */
        Task_BluetoothSendAno(&sample, BLUETOOTH_ANO_INERTIAL, now_us);
        Task_BluetoothSendAno(&sample, BLUETOOTH_ANO_RAW9, now_us);
        if (status_due != 0u) Task_BluetoothSendAno(&sample, BLUETOOTH_ANO_STATUS, now_us);
        /* 独立按实际发送时刻限频，其他姿态帧停发时也不提前挤出下一帧。 */
        now_us = FC_Time_NowUs();
        if ((uint32_t)(now_us - safety_last) >= ANO_STATUS_TX_US) {
            safety_last = now_us;
            Task_BluetoothSendAno(&sample, BLUETOOTH_ANO_SAFETY, now_us);
        }
        if (status_due != 0u) Task_BluetoothSendAno(&sample, BLUETOOTH_ANO_MAGNETIC, now_us);
        if ((status_due != 0u) && (sample.bias_visible != 0u))
            Task_BluetoothSendAno(&sample, BLUETOOTH_ANO_BIAS, now_us);
    }
}
/* ATTITUDE_TELEMETRY_TASK_END */
