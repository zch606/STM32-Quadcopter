#ifndef __MOTOR_OUTPUT_GUARD_H
#define __MOTOR_OUTPUT_GUARD_H

/* 纯电机输出仲裁接口：不依赖STM32寄存器或µC/OS-II。 */
#include <stdint.h>
#include "flight_safety.h"

#define MOTOR_OUTPUT_COUNT       4u
#define MOTOR_STOP_PULSE_US   1000u
#define MOTOR_MIN_PULSE_US    1000u
#define MOTOR_MAX_PULSE_US    2000u

/* 上游控制器生成的完整四路命令；valid只表示数据完整，不授予动力许可。 */
typedef struct {
    uint16_t pulse_us[MOTOR_OUTPUT_COUNT]; /* TIM3 CH1～CH4目标脉宽 */
    uint32_t source_sequence;              /* 命令序号；0表示无活动命令 */
    uint8_t valid;                         /* 四路命令是否完整、可供仲裁 */
} MotorCommand;

/* 唯一允许硬件网关写入的解析结果。 */
typedef struct {
    uint16_t pulse_us[MOTOR_OUTPUT_COUNT]; /* 失败时四路固定为停止脉宽 */
    uint32_t source_sequence;              /* 接受时回传序号，拒绝时为0 */
} MotorResolvedOutput;

/* 稳定结果码供测试、日志和后续遥测区分拒绝原因。 */
typedef enum {
    MOTOR_GUARD_ACCEPTED = 0,
    MOTOR_GUARD_STOPPED_BY_SAFETY,
    MOTOR_GUARD_NO_COMMAND,
    MOTOR_GUARD_INVALID_PULSE,
    MOTOR_GUARD_INVALID_ARGUMENT
} MotorGuardResult;

/* 把解析结果初始化为确定的四路停止输出。 */
void MotorOutputGuard_SetStop(MotorResolvedOutput *output);

/*
 * 根据安全决策解析一组四路命令。
 * 任一路非法都会拒绝整组，且只要output有效就先写入停止结果。
 */
MotorGuardResult MotorOutputGuard_Resolve(const MotorCommand *command,
                                          const FlightSafetyDecision *decision,
                                          MotorResolvedOutput *output);

#endif
