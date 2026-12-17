// 遥控器输入接口：负责PPM捕获并向任务发布一致的完整帧快照。
#ifndef __REMOTE_CONTROL_H
#define __REMOTE_CONTROL_H

#include "stm32f4xx.h"
#include "stm32f4xx_conf.h"
#include "ucos_ii.h"

// 当前按R8EF的8通道PPM模式解析；最终通道数与阈值还要由P007波形实测确认。
#define RC_CHANNEL_COUNT          8u    // 一帧必须恰好包含的通道数
#define RC_PPM_CHANNEL_MIN_US   900u    // 单个通道允许的最小间隔
#define RC_PPM_CHANNEL_MAX_US  2100u    // 单个通道允许的最大间隔
#define RC_PPM_SYNC_MIN_US     2200u    // 帧同步间隔下限
// 本机已捕获5400～5401us；6000是学习项目兼容上限，不是厂家保证值。
// 只放宽同步候选，不放宽8路/通道范围/坏帧锁存和任务层失效判断。
#define RC_PPM_SYNC_MAX_US     6000u    // 帧同步间隔上限

// 任务层只接触完整RcFrame，不直接读取ISR正在组装的数据。
typedef struct {
    uint16_t channels[RC_CHANNEL_COUNT]; // 同一完整帧内的8路脉宽，单位us
    uint32_t sequence;                   // 每发布一帧递增；0保留为“尚无有效帧”
    uint32_t captured_at_us;             // 帧同步边沿对应的TIM2计数，单位us
    uint8_t  channel_count;              // 已发布帧固定为RC_CHANNEL_COUNT
} RcFrame;

/* RC_COMMAND_TYPES_BEGIN：完整帧的驾驶语义，独立于捕获/新鲜度/动力许可。 */
#define RC_STICK_MIN_US       1000u
#define RC_STICK_CENTER_US    1500u
#define RC_STICK_MAX_US       2000u
#define RC_STICK_DEADZONE_US    20u
#define RC_THROTTLE_ZERO_US  (RC_STICK_MIN_US + RC_STICK_DEADZONE_US)
typedef enum {
    RC_COMMAND_OK = 0,
    RC_COMMAND_INVALID_ARGUMENT,
    RC_COMMAND_INVALID_FRAME
} RcCommandResult;

typedef struct {
    float collective_01;   /* 右摇杆上下CH3：下端0、上端1；不是实测推力。 */
    float roll_11;         /* 左摇杆左右CH4：正值右倾。 */
    float pitch_11;        /* 左摇杆上下CH2反向：正值机头前倾。 */
    float yaw_11;          /* 右摇杆左右CH1反向：正值俯视向左转。 */
    uint32_t sequence;     /* 来源PPM号，不是控制IMU号。 */
    uint8_t valid;         /* 仅完整性；任务另判断帧龄，不能授予动力。 */
} RcPilotCommand;
/* RC_COMMAND_TYPES_END */

/* CH5辅助三档：高档申请解锁；灰区停机，但不能作为重新解锁的锁定证明。 */
#define RC_ARM_OFF_MAX_US 1700u
#define RC_ARM_ON_MIN_US  1800u
typedef enum {
    RC_ARM_INVALID = 0, RC_ARM_LOCKED, RC_ARM_TRANSITION, RC_ARM_REQUEST
} RcArmPosition;

/* 纯解码全8路合法完整帧中的CH5，不检查时间，不授予动力许可。 */
RcArmPosition RemoteControl_DecodeArmSwitch(const RcFrame *frame);

/* 纯转换：合法完整八路 -> 驾驶指令，不读OS/时间/外设。
 * 先验证全帧再钳位标称端点；失败输出清空（NULL/重叠不写）。
 * 输入与输出不得重叠，成功也不修改输入。 */
RcCommandResult RemoteControl_DecodeCommand(const RcFrame *frame,
                                            RcPilotCommand *out_command);

// 初始化PA0/TIM2输入捕获，并清空解析器和发布状态；应在OS任务启动前调用。
void RemoteControl_Init(void);
// 在任务上下文复制最新完整帧；不消费帧，调用方用sequence判断是否更新。
uint8_t RemoteControl_ReadLatest(RcFrame *out_frame);
// 计算帧龄；无有效帧时返回0xFFFFFFFFu，供后续失联状态机使用。
uint32_t RemoteControl_GetFrameAgeUs(const RcFrame *frame);
#endif
