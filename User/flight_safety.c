#include "flight_safety.h"

/* 将输出明确置为失败关闭；任何异常路径都不能遗留动力许可。 */
static void FlightSafety_SetClosedDecision(FlightSafetyDecision *decision,
                                           FlightSafetyState state,
                                           uint32_t faults,
                                           uint8_t changed)
{
    if (decision != (FlightSafetyDecision *)0) {
        decision->state = state;
        decision->latched_faults = faults;
        decision->motor_allowed = 0u;
        decision->state_changed = changed;
    }
}

/* 使用显式枚举表校验，避免依赖编译器对enum底层有符号性的选择。 */
static uint8_t FlightSafety_IsValidState(FlightSafetyState state)
{
    switch (state) {
    case FLIGHT_SAFETY_BOOT:
    case FLIGHT_SAFETY_CALIBRATING:
    case FLIGHT_SAFETY_DISARMED:
    case FLIGHT_SAFETY_ARMED:
    case FLIGHT_SAFETY_FAILSAFE:
    case FLIGHT_SAFETY_FAULT:
        return 1u;
    default:
        return 0u;
    }
}

void FlightSafety_Init(FlightSafetyContext *context)
{
    if (context == (FlightSafetyContext *)0) return;
    context->state = FLIGHT_SAFETY_BOOT;
    context->latched_faults = FLIGHT_FAULT_NONE;
    context->previous_arm_switch = 0u;
    context->transition_count = 0u;
}

uint8_t FlightSafety_Update(FlightSafetyContext *context,
                            const FlightSafetyInput *input,
                            FlightSafetyDecision *decision)
{
    FlightSafetyState old_state;
    uint8_t arm_rising_edge;
    uint8_t state_changed;

    if ((context == (FlightSafetyContext *)0) ||
        (input == (const FlightSafetyInput *)0) ||
        (decision == (FlightSafetyDecision *)0)) {
        FlightSafety_SetClosedDecision(decision, FLIGHT_SAFETY_FAULT,
                                       FLIGHT_FAULT_INTERNAL, 0u);
        return 0u;
    }

    old_state = context->state;
    arm_rising_edge = (uint8_t)((input->arm_switch_active != 0u) &&
                                (context->previous_arm_switch == 0u));

    /* 未知状态意味着内存或调用流程异常，立即锁存为FAULT。 */
    if ((FlightSafety_IsValidState(context->state) == 0u) ||
        (input->internal_error != 0u)) {
        context->latched_faults |= FLIGHT_FAULT_INTERNAL;
        context->state = FLIGHT_SAFETY_FAULT;
    } else if ((context->state != FLIGHT_SAFETY_FAULT) &&
               (input->task_health_ok == 0u)) {
        /* 关键任务不再完成循环时先进入FAULT，任务层随后停喂等待IWDG复位。 */
        context->latched_faults |= FLIGHT_FAULT_TASK_STALL;
        context->state = FLIGHT_SAFETY_FAULT;
    } else if ((context->state != FLIGHT_SAFETY_FAULT) &&
               (input->startup_complete != 0u) &&
               (input->startup_ok == 0u)) {
        /* 启动失败优先于普通转换，任何阶段都不能继续放行动力。 */
        context->latched_faults |= FLIGHT_FAULT_STARTUP;
        context->state = FLIGHT_SAFETY_FAULT;
    } else {
        switch (context->state) {
        case FLIGHT_SAFETY_BOOT:
            if (input->startup_complete != 0u)
                context->state = FLIGHT_SAFETY_CALIBRATING;
            break;
        case FLIGHT_SAFETY_CALIBRATING:
            /* 能读到IMU不等于完成可信校准，两项必须同时成立。 */
            if ((input->calibration_complete != 0u) &&
                (input->imu_healthy != 0u))
                context->state = FLIGHT_SAFETY_DISARMED;
            break;
        case FLIGHT_SAFETY_DISARMED:
            if (input->calibration_complete == 0u) {
                context->state = FLIGHT_SAFETY_CALIBRATING;
            } else if ((input->imu_healthy == 0u) && (input->input_tolerance == 0u)) {
                context->latched_faults |= FLIGHT_FAULT_IMU;
                context->state = FLIGHT_SAFETY_FAULT;
            } else if ((arm_rising_edge != 0u) &&
                       (input->rc_fresh != 0u) &&
                       (input->throttle_low != 0u) &&
                       (input->imu_healthy != 0u) && (input->stop_faults == 0u) &&
                       (context->latched_faults == FLIGHT_FAULT_NONE)) {
                /* 只有新边沿与全部健康条件同时满足，才允许解锁。 */
                context->state = FLIGHT_SAFETY_ARMED;
            }
            break;
        case FLIGHT_SAFETY_ARMED:
            if ((input->input_tolerance != 0u) && (input->stop_faults != 0u)) {
                context->latched_faults |= input->stop_faults;
                context->state = FLIGHT_SAFETY_FAILSAFE;
            } else if ((input->calibration_complete == 0u) ||
                (input->imu_healthy == 0u)) {
                context->latched_faults |= FLIGHT_FAULT_IMU;
                context->state = (input->input_tolerance != 0u) ?
                    FLIGHT_SAFETY_FAILSAFE : FLIGHT_SAFETY_FAULT;
            } else if (input->arm_switch_active == 0u) {
                context->state = FLIGHT_SAFETY_DISARMED;
            } else if (input->rc_fresh == 0u) {
                context->latched_faults |= FLIGHT_FAULT_RC_LOST;
                context->state = FLIGHT_SAFETY_FAILSAFE;
            }
            break;
        case FLIGHT_SAFETY_FAILSAFE:
            if (input->input_tolerance != 0u) {
                /* 任务层用真实时间确认200ms恢复；高档恢复绝不自动启动。 */
                if ((input->recovery_ready != 0u) && (input->arm_switch_active == 0u) &&
                    (input->throttle_low != 0u) && (input->rc_fresh != 0u) &&
                    (input->calibration_complete != 0u) && (input->imu_healthy != 0u) &&
                    (input->stop_faults == 0u)) {
                    context->latched_faults = FLIGHT_FAULT_NONE;
                    context->state = FLIGHT_SAFETY_DISARMED;
                }
            } else if ((input->calibration_complete == 0u) ||
                (input->imu_healthy == 0u)) {
                context->latched_faults |= FLIGHT_FAULT_IMU;
                context->state = FLIGHT_SAFETY_FAULT;
            } else if (input->arm_switch_active == 0u) {
                /* 回锁定确认失联；清除可恢复位，但绝不自动重解锁。 */
                context->latched_faults &= ~FLIGHT_FAULT_RC_LOST;
                context->state = FLIGHT_SAFETY_DISARMED;
            }
            break;
        case FLIGHT_SAFETY_FAULT:
            if ((input->fault_reset_request != 0u) &&
                (input->arm_switch_active == 0u) &&
                (input->startup_complete != 0u) &&
                (input->startup_ok != 0u) &&
                (input->task_health_ok != 0u) &&
                (input->calibration_complete != 0u) &&
                (input->imu_healthy != 0u)) {
                /* 严重故障仅在健康恢复且操作者显式复位后清除。 */
                context->latched_faults = FLIGHT_FAULT_NONE;
                context->state = FLIGHT_SAFETY_DISARMED;
            }
            break;
        default:
            context->latched_faults |= FLIGHT_FAULT_INTERNAL;
            context->state = FLIGHT_SAFETY_FAULT;
            break;
        }
    }

    state_changed = (uint8_t)(context->state != old_state);
    if (state_changed != 0u) context->transition_count++;
    context->previous_arm_switch = (uint8_t)(input->arm_switch_active != 0u);

    decision->state = context->state;
    decision->latched_faults = context->latched_faults;
    decision->state_changed = state_changed;
    decision->motor_allowed = (uint8_t)(
        (context->state == FLIGHT_SAFETY_ARMED) &&
        (input->startup_complete != 0u) && (input->startup_ok != 0u) &&
        (input->task_health_ok != 0u) &&
        (input->calibration_complete != 0u) && (input->imu_healthy != 0u) &&
        (input->rc_fresh != 0u) && (input->arm_switch_active != 0u));
    return 1u;
}
