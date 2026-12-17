
/* 电机模块：提供纯X型混控/命令换算、TIM3初始化和经仲裁的PWM提交入口。 */
#include "motor.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_tim.h"
#include <math.h>

/* MOTOR_MIX_X_BEGIN */
#define MOTOR_MIX_EPSILON 0.000001f

/* 固定四路推力倍率，顺序对应TIM3 CH1..4；当前全部1.00，PID对比期间固定。 */
static const float s_motor_thrust_gain[MOTOR_OUTPUT_COUNT] = {
    MOTOR_THRUST_GAIN_CH1, MOTOR_THRUST_GAIN_CH2,
    MOTOR_THRUST_GAIN_CH3, MOTOR_THRUST_GAIN_CH4
};

/* 清空计算结果：失败时不留下上次四路输出或饱和反馈。 */
static void MotorMix_ClearOutput(MotorMixOutput *output)
{
    uint32_t i;
    for (i = 0u; i < MOTOR_OUTPUT_COUNT; i++) output->motor_01[i] = 0.0f;
    output->applied_collective_01 = 0.0f;
    output->applied_roll = output->applied_pitch = output->applied_yaw = 0.0f;
    output->saturation_flags = 0u;
}

/* 限制一个标量；分配中的主要限幅作用于修正量和共同油门，而非逐路裁剪。 */
static float MotorMix_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

/* 求四路差动分量的最小/最大值，跨度决定是否存在共同油门可行区间。 */
static void MotorMix_Range(const float values[MOTOR_OUTPUT_COUNT],
                           float *minimum, float *maximum)
{
    uint32_t i;
    *minimum = *maximum = values[0];
    for (i = 1u; i < MOTOR_OUTPUT_COUNT; i++) {
        if (values[i] < *minimum) *minimum = values[i];
        if (values[i] > *maximum) *maximum = values[i];
    }
}

/* 构造roll/pitch差动：正roll左侧增大，正pitch后侧增大。
 * 这是正向控制作用；倾角为正时需要哪个纠偏方向由控制器判断。 */
static void MotorMix_RollPitch(float roll, float pitch,
                               float values[MOTOR_OUTPUT_COUNT])
{
    values[0] = -roll + pitch;          /* CH1：右后。 */
    values[1] = -roll - pitch;          /* CH2：右前。 */
    values[2] =  roll + pitch;          /* CH3：左后。 */
    values[3] =  roll - pitch;          /* CH4：左前。 */
}

/* X型归一化混控：校验 → 零油门 → RP缩放 → yaw削减 → 共同油门移动。
 * 不访问OS/时钟/传感器/寄存器，不调用提交网关；没有隐藏的电机动作。
 * FLU：X前/Y左/Z上；CW电机CH2/CH3的反扭矩为正yaw（机身俯视CCW）。 */
MotorMixResult Motor_MixX(const MotorMixInput *input, MotorMixOutput *output)
{
    float rp[MOTOR_OUTPUT_COUNT], yaw[MOTOR_OUTPUT_COUNT], delta[MOTOR_OUTPUT_COUNT];
    float roll, pitch, minimum, maximum, span, alpha = 1.0f;
    float d0, dy, full_difference, limit, low, high, collective;
    uint32_t i, j, flags = 0u;

    if (output == (MotorMixOutput *)0) return MOTOR_MIX_INVALID_ARGUMENT;
    MotorMix_ClearOutput(output);
    if (input == (const MotorMixInput *)0) return MOTOR_MIX_INVALID_ARGUMENT;

    /* 有界比较同时拒绝NaN与Inf，兼容ARMCC5，不依赖isfinite宏。
     * 零油门也先校验所有字段，避免隐藏上游非法数值。 */
    if (!((input->collective_01 >= 0.0f) && (input->collective_01 <= 1.0f) &&
          (input->roll >= -1.0f) && (input->roll <= 1.0f) &&
          (input->pitch >= -1.0f) && (input->pitch <= 1.0f) &&
          (input->yaw >= -1.0f) && (input->yaw <= 1.0f))) {
        return MOTOR_MIX_INVALID_INPUT;
    }
    if (input->collective_01 == 0.0f) {
        output->saturation_flags = MOTOR_MIX_ZERO_THROTTLE;
        return MOTOR_MIX_OK;
    }

    /* RP自身跨度超过1时，无论怎样移动共同油门都不能装入[0,1]。
     * 同比缩小以保留R:P比例，而不是先丢掉某一个轴。 */
    roll = input->roll;
    pitch = input->pitch;
    MotorMix_RollPitch(roll, pitch, rp);
    MotorMix_Range(rp, &minimum, &maximum);
    span = maximum - minimum;
    if (span > 1.0f) {
        roll /= span;
        pitch /= span;
        MotorMix_RollPitch(roll, pitch, rp);
        flags |= MOTOR_MIX_RP_SCALED;
    }

    yaw[0] = yaw[3] = -input->yaw;
    yaw[1] = yaw[2] = input->yaw;
    /* 固定六对电机限制最大yaw保留比例alpha，无搜索/求逆。
     * 每对要求-1 <= (rp[i]-rp[j])+alpha*(yaw[i]-yaw[j]) <= 1。
     * dy方向检查同时避免除零，以及RP边界舍入造成错误的约束方向。 */
    for (i = 0u; i < MOTOR_OUTPUT_COUNT; i++) {
        for (j = i + 1u; j < MOTOR_OUTPUT_COUNT; j++) {
            d0 = rp[i] - rp[j];
            dy = yaw[i] - yaw[j];
            full_difference = d0 + dy;
            if ((full_difference > 1.0f) && (dy > 0.0f)) {
                limit = (1.0f - d0) / dy;
                if (limit < alpha) alpha = limit;
            } else if ((full_difference < -1.0f) && (dy < 0.0f)) {
                limit = (-1.0f - d0) / dy;
                if (limit < alpha) alpha = limit;
            }
        }
    }
    alpha = MotorMix_Clamp(alpha, 0.0f, 1.0f);
    if (alpha < 1.0f) flags |= MOTOR_MIX_YAW_SCALED;
    for (i = 0u; i < MOTOR_OUTPUT_COUNT; i++) delta[i] = rp[i] + alpha * yaw[i];
    MotorMix_Range(delta, &minimum, &maximum);

    /* 共同油门必须同时满足四路上下界。仅容忍约1e-6的浮点舍入，
     * 显著不可行时保持最初的全零结果，禁止靠逐路裁剪掩盖错误。 */
    low = -minimum;
    high = 1.0f - maximum;
    if (low > high + MOTOR_MIX_EPSILON) return MOTOR_MIX_NUMERIC_ERROR;
    if (low > high) low = high = (low + high) * 0.5f;
    collective = MotorMix_Clamp(input->collective_01, low, high);
    if (collective != input->collective_01) flags |= MOTOR_MIX_COLLECTIVE_SHIFT;
    for (i = 0u; i < MOTOR_OUTPUT_COUNT; i++) {
        output->motor_01[i] = MotorMix_Clamp(collective + delta[i], 0.0f, 1.0f);
        /* 倍率增大意味着该路等效可用上限降低，避免补偿后超过1。
         * 仅削减超限通道；下方用真实可分配的等效q反算PID反馈。 */
        limit = 1.0f / s_motor_thrust_gain[i];
        if (output->motor_01[i] > limit) {
            output->motor_01[i] = limit;
            flags |= MOTOR_MIX_CHANNEL_LIMITED;
        }
    }

    /* 从最终指令反算反馈，包含最后的微小舍入修正。
     * 后续PID可据此做抗积分饱和；此处不是实测推力/力矩。 */
    output->applied_collective_01 = (output->motor_01[0] + output->motor_01[1] +
                                   output->motor_01[2] + output->motor_01[3]) * 0.25f;
    output->applied_roll = (-output->motor_01[0] - output->motor_01[1] +
                           output->motor_01[2] + output->motor_01[3]) * 0.25f;
    output->applied_pitch = (output->motor_01[0] - output->motor_01[1] +
                            output->motor_01[2] - output->motor_01[3]) * 0.25f;
    output->applied_yaw = (-output->motor_01[0] + output->motor_01[1] +
                          output->motor_01[2] - output->motor_01[3]) * 0.25f;
    output->saturation_flags = flags;
    return MOTOR_MIX_OK;
}
/* 清除一组PWM命令：错误路径不能残留上一次有效序号或活动脉宽。
 * 只写调用者提供的私有对象，不访问寄存器或撤销/授予运行许可。 */
static void MotorCommand_Clear(MotorCommand *command)
{
    uint32_t i;
    command->valid = 0u;
    command->source_sequence = 0u;
    for (i = 0u; i < MOTOR_OUTPUT_COUNT; i++) {
        command->pulse_us[i] = MOTOR_STOP_PULSE_US;
    }
}

/* 把完整归一化混控结果转换为微秒命令，不驱动电机。
 * 顺序：清旧命令 → 检查本次混控/序号 → 全部四路校验 → 换算 → 标记完整。
 * 假设转速正比于有效PWM、推力正比于转速平方：q=u*u，反算u=sqrt(q)。
 * 1000 us作模型零点、2000 us作归一化上端；未经测力标定，不代表实测推力。
 * 先乘单电机推力倍率再开平方；反馈仍用补偿前的等效q，避免虚报控制作用。
 * 实际输出仍需原网关仲裁。 */
MotorCommandResult Motor_MakeCommand(MotorMixResult mix_result,
                                    const MotorMixOutput *mix,
                                    uint32_t source_sequence,
                                    MotorCommand *command)
{
    uint32_t i;
    float pulse_us;

    if (command == (MotorCommand *)0) return MOTOR_COMMAND_INVALID_ARGUMENT;
    MotorCommand_Clear(command);
    if (mix == (const MotorMixOutput *)0) return MOTOR_COMMAND_INVALID_ARGUMENT;
    if (mix_result != MOTOR_MIX_OK) return MOTOR_COMMAND_MIX_FAILED;
    if (source_sequence == 0u) return MOTOR_COMMAND_INVALID_SEQUENCE;

    /* 先检查全部通道再转换：最后一路错误也不能留下前三路活动值。
     * 有界比较同时拒绝NaN/Inf，兼容ARMCC5；不夹紧上游非法数值。 */
    for (i = 0u; i < MOTOR_OUTPUT_COUNT; i++) {
        if (!((mix->motor_01[i] >= 0.0f) && (mix->motor_01[i] <= 1.0f))) {
            return MOTOR_COMMAND_INVALID_OUTPUT;
        }
    }
    for (i = 0u; i < MOTOR_OUTPUT_COUNT; i++) {
        if (mix->motor_01[i] == 0.0f) {
            command->pulse_us[i] = MOTOR_STOP_PULSE_US;
        } else {
            pulse_us = (float)MOTOR_MIN_PULSE_US +
                       sqrtf(MotorMix_Clamp(mix->motor_01[i] * s_motor_thrust_gain[i], 0.0f, 1.0f)) *
                       (float)(MOTOR_MAX_PULSE_US - MOTOR_MIN_PULSE_US);
            /* 脉宽已为有界正数，加0.5后取整数，即四舍五入到1 us。
             * 小正请求仍可能量化为1000 us；实际起转死区未标定，不自动加怠速。 */
            command->pulse_us[i] = (uint16_t)(pulse_us + 0.5f);
        }
    }
    command->source_sequence = source_sequence;
    command->valid = 1u;              /* 数据完整不是ARMED；不构成跨任务原子发布。 */
    return MOTOR_COMMAND_OK;
}
/* MOTOR_MIX_X_END */

/*
 * 唯一运行期CCR写函数，仅本文件可见。
 * TIM3启用预装载，各路在更新事件装载；调用不与10ms周期边界同步。
 */
static void Motor_WriteResolvedOutput(const MotorResolvedOutput *output)
{
    TIM3->CCR1 = output->pulse_us[0];
    TIM3->CCR2 = output->pulse_us[1];
    TIM3->CCR3 = output->pulse_us[2];
    TIM3->CCR4 = output->pulse_us[3];
}

MotorGuardResult Motor_Commit(const MotorCommand *command,
                              const FlightSafetyDecision *decision)
{
    MotorResolvedOutput output;
    MotorGuardResult result;

    /* 仲裁器对所有拒绝条件生成四路停止值；硬件不保留旧危险输出。 */
    result = MotorOutputGuard_Resolve(command, decision, &output);
    Motor_WriteResolvedOutput(&output);
    return result;
}

//配置定时器TIM3输出PWM
void TIM3_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    /* 第1步：开启时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    /* 时钟使能读回后才访问/复位TIM3；只复位PWM定时器，不影响TIM5。 */
    (void)RCC->APB1ENR;
    TIM_DeInit(TIM3);
    GPIO_StructInit(&GPIO_InitStructure);
    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_OCStructInit(&TIM_OCInitStructure);

    /* 第2步：配置GPIO引脚 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    /* 第3步：引脚复用映射 */
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource8, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource9, GPIO_AF_TIM3);

    /* 第4步：配置定时器时基 - 100Hz PWM */
    TIM_TimeBaseStructure.TIM_Prescaler = 83;          // 1MHz
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_Period = 9999;           // 10ms周期，脉宽计数仍为1us
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);

    /* 第5步：配置PWM输出通道 */
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    
    // 所有通道初始化为停止状态 (1000us)
    TIM_OCInitStructure.TIM_Pulse = MOTOR_STOP_PULSE_US;
    TIM_OC1Init(TIM3, &TIM_OCInitStructure);  // 通道1 - PC6
    TIM_OC2Init(TIM3, &TIM_OCInitStructure);  // 通道2 - PC7
    TIM_OC3Init(TIM3, &TIM_OCInitStructure);  // 通道3 - PC8
    TIM_OC4Init(TIM3, &TIM_OCInitStructure);  // 通道4 - PC9

    /* 第6步：使能预装载 */
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM3, ENABLE);

    /* 第7步：统一装载预分频/周期/四路最低脉冲，再从0开始。
     * 正常启动只维持1000 us，不进行最高→最低的行程校准，不阻塞等待提示音。 */
    TIM_GenerateEvent(TIM3, TIM_EventSource_Update);
    TIM_ClearFlag(TIM3, TIM_FLAG_Update);
    TIM_SetCounter(TIM3, 0u);
    TIM_Cmd(TIM3, ENABLE);
}
