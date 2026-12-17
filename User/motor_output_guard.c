/* 纯电机输出仲裁器：只产生安全的四路解析结果，不访问任何硬件。 */
#include "motor_output_guard.h"

void MotorOutputGuard_SetStop(MotorResolvedOutput *output)
{
    uint8_t index;

    if (output == (MotorResolvedOutput *)0) {
        return;
    }

    for (index = 0u; index < MOTOR_OUTPUT_COUNT; index++) {
        output->pulse_us[index] = MOTOR_STOP_PULSE_US;
    }
    output->source_sequence = 0u;
}

/* 许可已经检查后，共用完整四路验证；不允许部分复制或旧序号残留。 */
static MotorGuardResult MotorOutputGuard_CopyCommand(const MotorCommand *command,
                                                     MotorResolvedOutput *output)
{
    uint8_t index;

    if ((command == (const MotorCommand *)0) ||
        (command->valid == 0u) ||
        (command->source_sequence == 0u)) {
        return MOTOR_GUARD_NO_COMMAND;
    }

    /* 先验证完整四路，确认全部合法后才复制，避免部分电机被更新。 */
    for (index = 0u; index < MOTOR_OUTPUT_COUNT; index++) {
        if ((command->pulse_us[index] < MOTOR_MIN_PULSE_US) ||
            (command->pulse_us[index] > MOTOR_MAX_PULSE_US)) {
            return MOTOR_GUARD_INVALID_PULSE;
        }
    }

    for (index = 0u; index < MOTOR_OUTPUT_COUNT; index++) {
        output->pulse_us[index] = command->pulse_us[index];
    }
    output->source_sequence = command->source_sequence;
    return MOTOR_GUARD_ACCEPTED;
}

/* 普通飞行许可保持原判据。 */
MotorGuardResult MotorOutputGuard_Resolve(const MotorCommand *command,
    const FlightSafetyDecision *decision, MotorResolvedOutput *output)
{
    if (output == 0) return MOTOR_GUARD_INVALID_ARGUMENT;
    MotorOutputGuard_SetStop(output);
    if (decision == 0) return MOTOR_GUARD_INVALID_ARGUMENT;
    if ((decision->state != FLIGHT_SAFETY_ARMED) || !decision->motor_allowed ||
        decision->latched_faults != FLIGHT_FAULT_NONE) return MOTOR_GUARD_STOPPED_BY_SAFETY;
    return MotorOutputGuard_CopyCommand(command, output);
}
