#ifndef __MOTOR_H
#define __MOTOR_H

/* 电机模块：纯X型混控、命令换算与PWM网关；计算不提交，提交必须经过仲裁。 */
#include "stm32f4xx.h"
#include "motor_output_guard.h"

/* MOTOR_MIX_TYPES_BEGIN */
/* 推力请求补偿倍率：CH1/PC6、CH2/PC7、CH3/PC8、CH4/PC9。
 * 当前四路统一1.00，PID比较期间固定；倍率作用于推力请求，不是PWM微秒。 */
#define MOTOR_THRUST_GAIN_CH1 1.00f
#define MOTOR_THRUST_GAIN_CH2 1.00f
#define MOTOR_THRUST_GAIN_CH3 1.00f
#define MOTOR_THRUST_GAIN_CH4 1.00f
/* 所有量均为归一化推力域请求，不是姿态角、PWM微秒或实测推力。
 * 电机输出转换采用平方推力假设，不包含实测N/N*m系数。 */
typedef struct {
    float collective_01;             /* 每路共同基值T：[0,1]。 */
    float roll, pitch, yaw;           /* FLU机体系修正量：各[-1,1]。 */
} MotorMixInput;

typedef enum {
    MOTOR_MIX_OK = 0,
    MOTOR_MIX_INVALID_ARGUMENT,       /* 输入或输出指针为空。 */
    MOTOR_MIX_INVALID_INPUT,          /* NaN/Inf或输入范围非法。 */
    MOTOR_MIX_NUMERIC_ERROR           /* 理论可行区间出现显著数值异常。 */
} MotorMixResult;

#define MOTOR_MIX_COLLECTIVE_SHIFT (1u << 0)
#define MOTOR_MIX_RP_SCALED        (1u << 1)
#define MOTOR_MIX_YAW_SCALED       (1u << 2)
#define MOTOR_MIX_ZERO_THROTTLE    (1u << 3)
#define MOTOR_MIX_CHANNEL_LIMITED  (1u << 4) /* 倍率补偿后的容量限制已削减请求。 */

typedef struct {
    /* CH1/PC6右后、CH2/PC7右前、CH3/PC8左后、CH4/PC9左前。 */
    float motor_01[MOTOR_OUTPUT_COUNT]; /* 等效推力q，先限制到1/gain，再乘倍率开平方。 */
    /* 从最终四路反算的实际分配量，用于后续PID饱和反馈，非实测力矩。 */
    float applied_collective_01, applied_roll, applied_pitch, applied_yaw;
    uint32_t saturation_flags;
} MotorMixOutput;

/* 换算成功只表示命令完整，不代表解锁或允许电机转动。 */
typedef enum {
    MOTOR_COMMAND_OK = 0,
    MOTOR_COMMAND_INVALID_ARGUMENT,  /* 混控结果或命令输出指针为空。 */
    MOTOR_COMMAND_MIX_FAILED,        /* 本次混控没有成功，不能使用其清零结果。 */
    MOTOR_COMMAND_INVALID_SEQUENCE,  /* 来源序号为0，无法表示一条有效命令。 */
    MOTOR_COMMAND_INVALID_OUTPUT     /* 任一路NaN/Inf或超出[0,1]，整组拒绝。 */
} MotorCommandResult;

/* 纯计算：输入输出用独立对象；只有返回OK时结果可用，不产生PWM动作。
 * T=0抑制全部修正；其余情况下优先roll/pitch，再yaw，再共同油门。 */
MotorMixResult Motor_MixX(const MotorMixInput *input, MotorMixOutput *output);

/* 纯换算：本次混控返回值与结果必须配对；输入输出使用独立对象。
 * 来源序号由调用方给出且非零，不充当时间或许可；命令由调用方私有持有。
 * 采用PWM=1000+1000*sqrt(clamp(gain*q,0,1))，不等同于实测推力，不加怠速。
 * 成功最后置valid=1；失败时非空命令为四路停止、valid=0、序号0。
 * 仅生成命令，提交前仍须检查许可。 */
MotorCommandResult Motor_MakeCommand(MotorMixResult mix_result,
                                    const MotorMixOutput *mix,
                                    uint32_t source_sequence,
                                    MotorCommand *command);
/* MOTOR_MIX_TYPES_END */

MotorGuardResult Motor_Commit(const MotorCommand *command,
                              const FlightSafetyDecision *decision);
void TIM3_Config(void);

#endif
