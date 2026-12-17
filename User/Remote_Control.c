// 遥控输入：ISR发布完整PPM帧；任务可纯转换为驾驶意图，不控制电机。
#include "remote_control.h"
#include <string.h>

extern volatile uint8_t g_os_ready;

/*
 * 数据所有权分为两层：
 * 1. s_capture_channels只属于ISR，用于组装尚未完成、也尚未承诺有效的当前帧；
 * 2. s_published_frames保存已经通过完整性检查的帧，任务只能通过快照API读取。
 * 两个发布槽交替使用，避免下一帧的写入破坏任务正在观察的上一完整帧。
 */
static uint16_t s_capture_channels[RC_CHANNEL_COUNT]; // ISR当前组帧缓冲
static RcFrame s_published_frames[2];                 // 已发布帧的双缓冲
static volatile uint8_t s_active_frame_index;         // 当前可供任务读取的槽号
static volatile uint8_t s_frame_available;            // 至少成功发布过一帧
static uint8_t s_capture_channel_count;               // 当前半帧已经收集的通道数
static uint8_t s_capture_frame_invalid;               // 当前物理帧已损坏，同步间隔到来前一直锁存
static uint8_t s_has_last_capture;                    // 首个边沿只建立时间基准
static uint32_t s_last_capture;                       // 上一次TIM2捕获值
static uint32_t s_frame_sequence;                     // 下一个合法发布序号的来源

static void RemoteControl_PublishFrame(uint32_t captured_at_us)
{
    // 始终写非活动槽：任务继续看到旧槽，直到新槽全部写完。
    uint8_t next_index = (uint8_t)(s_active_frame_index ^ 1u);
    RcFrame *next_frame = &s_published_frames[next_index];
    uint8_t i;

    // 先复制整组通道，再填写与这组通道属于同一帧的元数据。
    for (i = 0u; i < RC_CHANNEL_COUNT; i++) {
        next_frame->channels[i] = s_capture_channels[i];
    }
    s_frame_sequence++;
    // sequence=0具有“没有有效帧”的特殊含义，因此自然回绕时跳过0。
    if (s_frame_sequence == 0u) {
        s_frame_sequence = 1u;
    }
    next_frame->sequence = s_frame_sequence;
    next_frame->captured_at_us = captured_at_us;
    next_frame->channel_count = RC_CHANNEL_COUNT;

    // 确保上面的帧内容先对CPU可见，最后才公布新的活动槽号。
	//__DMB()是内存屏障，它要求处理器先完成前面的数据写入，再让新的活动槽号对其他代码可见
    __DMB();
    s_active_frame_index = next_index;
    s_frame_available = 1u;
}

//定时器初始化 - TIM2输入捕获
void RemoteControl_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStruct;
    TIM_ICInitTypeDef TIM_ICInitStruct;
    uint8_t i;

    // 软件状态先复位，再启动定时器，避免初始化期间残留数据被误发布。
    for (i = 0u; i < RC_CHANNEL_COUNT; i++) {
        s_capture_channels[i] = 0u;
    }
    s_active_frame_index = 0u;
    s_frame_available = 0u;
    s_capture_channel_count = 0u;
    // 上电时可能正处于PPM帧中间；必须先观察到同步间隔才开始接收整帧。
    s_capture_frame_invalid = 1u;
    s_has_last_capture = 0u;
    s_last_capture = 0u;
    s_frame_sequence = 0u;
    // 1. 使能时钟 Y
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    
    // 2. 配置GPIO Y
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_0;//选择PA0
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;//设置为复用功能模式
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
	/*
	设置上拉电阻：当遥控器接收机没插上，或者信号线断了的时候，引脚电平会被拉高，保持稳定。
	防止引脚因为悬空而检测到杂乱的干扰信号（浮空），导致电机乱转
	*/
	GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &GPIO_InitStruct);
    
	//GPIO 的AF映射
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM2);
    
    // 3. 配置定时器时基
	TIM_DeInit(TIM2);
    TIM_TimeBaseStruct.TIM_Prescaler = 84 - 1;      // 1MHz分辨率
    TIM_TimeBaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStruct.TIM_Period = 0xFFFFFFFFu;  // TIM2为32位，1MHz下约71.6分钟回绕
    TIM_TimeBaseStruct.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseStruct.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStruct);
    
    // 4. 配置PWM输入捕获模式
    TIM_ICInitStruct.TIM_Channel = TIM_Channel_1;
    TIM_ICInitStruct.TIM_ICFilter = 0x0F;//1.输入捕获滤波器，增强抗电机噪声干扰
    TIM_ICInitStruct.TIM_ICPolarity = TIM_ICPolarity_Rising;//2.边沿检测器
    TIM_ICInitStruct.TIM_ICSelection = TIM_ICSelection_DirectTI;//3.数据选择器
    TIM_ICInitStruct.TIM_ICPrescaler = TIM_ICPSC_DIV1;//4.分频器
    
    TIM_ICInit(TIM2, &TIM_ICInitStruct);
    
    // 7. 使能捕获中断并启动TIM2定时器
    TIM_ITConfig(TIM2, TIM_IT_CC1, ENABLE);
    TIM_Cmd(TIM2, ENABLE);
    
}

uint8_t RemoteControl_ReadLatest(RcFrame *out_frame)
{
    uint8_t has_frame;
#if OS_CRITICAL_METHOD == 3u
    OS_CPU_SR cpu_sr = 0u;
#endif

    // 空指针在进入临界区之前拒绝，调用失败不会改变发布状态。
    if (out_frame == (RcFrame *)0) {
        return 0u;
    }

    // 临界区只覆盖一个RcFrame复制，防止极端情况下发布槽被快速轮换复用。
    // 这里不会清除帧；多个任务可以各自用sequence判断是否读到新数据。
    OS_ENTER_CRITICAL();
    has_frame = s_frame_available;
    if (has_frame != 0u) {
        *out_frame = s_published_frames[s_active_frame_index];
    }
    OS_EXIT_CRITICAL();

    return has_frame;
}

uint32_t RemoteControl_GetFrameAgeUs(const RcFrame *frame)
{
    if ((frame == (const RcFrame *)0) || (frame->sequence == 0u)) {
        return 0xFFFFFFFFu;
    }

    // uint32_t减法按模2^32运算，即使TIM2回绕也能得到正确的短时间差。
    return (uint32_t)(TIM_GetCounter(TIM2) - frame->captured_at_us);
}

/* RC_COMMAND_BEGIN：以下函数只处理任务传入的完整副本，ISR不调用。 */
/* 合法脉宽在标称摇杆行程之外时钳位；非法脉宽已在全帧验证中拒绝。 */
static uint16_t RemoteControl_ClampStick(uint16_t pulse_us)
{
    if (pulse_us < RC_STICK_MIN_US) return RC_STICK_MIN_US;
    if (pulse_us > RC_STICK_MAX_US) return RC_STICK_MAX_US;
    return pulse_us;
}

/* 中心死区内为0，死区外重新缩放，区边缘连续且端点仍精确为±1。 */
static float RemoteControl_CenteredStick(uint16_t pulse_us)
{
    uint16_t x = RemoteControl_ClampStick(pulse_us);
    if (x < RC_STICK_CENTER_US - RC_STICK_DEADZONE_US)
        return ((float)x - (RC_STICK_CENTER_US - RC_STICK_DEADZONE_US)) /
            (RC_STICK_CENTER_US - RC_STICK_DEADZONE_US - RC_STICK_MIN_US);
    if (x > RC_STICK_CENTER_US + RC_STICK_DEADZONE_US)
        return ((float)x - (RC_STICK_CENTER_US + RC_STICK_DEADZONE_US)) /
            (RC_STICK_MAX_US - RC_STICK_CENTER_US - RC_STICK_DEADZONE_US);
    return 0.0f;
}

/* 验证八路后组成候选指令；方向依据用户逐轴测试，不猜默认通道表。 */
RcCommandResult RemoteControl_DecodeCommand(const RcFrame *frame,
                                            RcPilotCommand *out_command)
{
    RcPilotCommand candidate;
    uintptr_t input_at, output_at;
    uint16_t throttle;
    uint8_t i;
    if ((frame == (const RcFrame *)0) ||
        (out_command == (RcPilotCommand *)0))
        return RC_COMMAND_INVALID_ARGUMENT;
    input_at = (uintptr_t)frame;
    output_at = (uintptr_t)out_command;
    /* 在清输出前拒绝别名，避免失败清理破坏调用者的输入。 */
    if (((output_at >= input_at) && (output_at - input_at < sizeof(*frame))) ||
        ((input_at > output_at) && (input_at - output_at < sizeof(*out_command))))
        return RC_COMMAND_INVALID_ARGUMENT;
    memset(out_command, 0, sizeof(*out_command));
    if ((frame->sequence == 0u) || (frame->channel_count != RC_CHANNEL_COUNT))
        return RC_COMMAND_INVALID_FRAME;
    for (i = 0u; i < RC_CHANNEL_COUNT; i++)
        if ((frame->channels[i] < RC_PPM_CHANNEL_MIN_US) ||
            (frame->channels[i] > RC_PPM_CHANNEL_MAX_US))
            return RC_COMMAND_INVALID_FRAME;
    memset(&candidate, 0, sizeof(candidate));
    candidate.roll_11 = RemoteControl_CenteredStick(frame->channels[3]);
    candidate.pitch_11 = -RemoteControl_CenteredStick(frame->channels[1]);
    candidate.yaw_11 = -RemoteControl_CenteredStick(frame->channels[0]);
    throttle = RemoteControl_ClampStick(frame->channels[2]);
    if (throttle > RC_THROTTLE_ZERO_US)
        candidate.collective_01 = (float)(throttle - RC_THROTTLE_ZERO_US) /
                                  (RC_STICK_MAX_US - RC_THROTTLE_ZERO_US);
    candidate.sequence = frame->sequence;
    candidate.valid = 1u;
    *out_command = candidate;
    return RC_COMMAND_OK;
}
/* CH5档位纯解码：任意一路非法则整帧拒绝，不能从坏帧提取解锁请求。
 * 返回高档只是操作者意图；新边沿、校准、低油门和时效由任务层判断。 */
RcArmPosition RemoteControl_DecodeArmSwitch(const RcFrame *frame)
{
    uint8_t i;
    if ((frame == (const RcFrame *)0) || (frame->sequence == 0u) ||
        (frame->channel_count != RC_CHANNEL_COUNT)) return RC_ARM_INVALID;
    for (i = 0u; i < RC_CHANNEL_COUNT; i++) {
        if ((frame->channels[i] < RC_PPM_CHANNEL_MIN_US) ||
            (frame->channels[i] > RC_PPM_CHANNEL_MAX_US)) return RC_ARM_INVALID;
    }
    if (frame->channels[4] <= RC_ARM_OFF_MAX_US) return RC_ARM_LOCKED;
    if (frame->channels[4] >= RC_ARM_ON_MIN_US) return RC_ARM_REQUEST;
    return RC_ARM_TRANSITION;
}
/* RC_COMMAND_END */

/* 捕获处理可提前返回，由中断入口统一完成内核退出登记。 */
static void RemoteControl_HandleCapture(void)
{
    uint32_t current_capture;
    uint32_t pulse_width;

    if(TIM_GetITStatus(TIM2, TIM_IT_CC1) != RESET) {
        /* 读取 CCR1 自动清 CC1IF。此后不得再清 CC1IF，以保留下一边沿。 */
        current_capture = TIM_GetCapture1(TIM2);

        // 第一个边沿没有“上一次捕获值”，只建立基准，不把它误判为通道。
        /* 读捕获值后检查覆盖，包含进入中断至读 CCR1 之间发生的丢边沿。 */
        if ((TIM2->SR & TIM_SR_CC1OF) != 0u) {
            TIM_ClearFlag(TIM2, TIM_FLAG_CC1OF);
            s_capture_frame_invalid = 1u;
            s_capture_channel_count = 0u;
            s_has_last_capture = 0u;
        }
        if (s_has_last_capture == 0u) {
            s_has_last_capture = 1u;
            s_last_capture = current_capture;
            return;
        }

        // 32位无符号减法按模2^32计算，跨越TIM2回绕时仍得到正确间隔。
        pulse_width = (uint32_t)(current_capture - s_last_capture);
        // 同步间隔既结算上一帧，也建立下一帧的起点。
        if ((pulse_width >= RC_PPM_SYNC_MIN_US) &&
            (pulse_width <= RC_PPM_SYNC_MAX_US)) {
            // 必须同时满足“全帧无错”和“恰好8通道”，才允许发布。
            if ((s_capture_frame_invalid == 0u) &&
                (s_capture_channel_count == RC_CHANNEL_COUNT)) {
                RemoteControl_PublishFrame(current_capture);
            }
            // 无论上一帧是否合法，同步间隔之后都重新开始一帧。
            s_capture_channel_count = 0u;
            s_capture_frame_invalid = 0u;
        // 普通通道只写ISR私有的组帧缓冲；坏帧锁存后忽略后续通道。
        } else if ((pulse_width >= RC_PPM_CHANNEL_MIN_US) &&
                   (pulse_width <= RC_PPM_CHANNEL_MAX_US)) {
            if (s_capture_frame_invalid == 0u) {
                if (s_capture_channel_count < RC_CHANNEL_COUNT) {
                    s_capture_channels[s_capture_channel_count] = (uint16_t)pulse_width;
                    s_capture_channel_count++;
                } else {
                    // 收够8路后又出现第9路，当前整帧作废。
                    s_capture_frame_invalid = 1u;
                }
            }
        } else {
            // 非法间隔锁存坏帧；不允许后续数据在同一物理帧内重新凑帧。
            s_capture_frame_invalid = 1u;
        }

        s_last_capture = current_capture;
	}
}

void TIM2_IRQHandler(void)
{
    const uint8_t os_ready = g_os_ready;
#if OS_CRITICAL_METHOD == 3u
    OS_CPU_SR cpu_sr;
#endif
    if (os_ready != 0u) {
        OS_ENTER_CRITICAL();
        OSIntEnter();
        OS_EXIT_CRITICAL();
    }
    RemoteControl_HandleCapture();
    if (os_ready != 0u) {
        OSIntExit();
    }
}
