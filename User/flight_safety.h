#ifndef __FLIGHT_SAFETY_H
#define __FLIGHT_SAFETY_H

#include <stdint.h>

/* 飞控安全状态：只有ARMED允许普通电机提交，参数命令不改变许可。 */
typedef enum {
    FLIGHT_SAFETY_BOOT = 0,
    FLIGHT_SAFETY_CALIBRATING,
    FLIGHT_SAFETY_DISARMED,
    FLIGHT_SAFETY_ARMED,
    FLIGHT_SAFETY_FAILSAFE,
    FLIGHT_SAFETY_FAULT
} FlightSafetyState;

/* 锁存故障位：便于日志说明为何拒绝动力。 */
#define FLIGHT_FAULT_NONE       0u
#define FLIGHT_FAULT_STARTUP    (1u << 0)  /* 启动检查失败 */
#define FLIGHT_FAULT_IMU        (1u << 1)  /* 校准后IMU失去健康状态 */
#define FLIGHT_FAULT_RC_LOST    (1u << 2)  /* 已解锁时遥控完整帧超时 */
#define FLIGHT_FAULT_TASK_STALL (1u << 3)  /* 快链关键任务停止完成循环 */
#define FLIGHT_FAULT_COMMAND    (1u << 4)  /* 有效控制命令持续过期 */
#define FLIGHT_FAULT_SWITCH     (1u << 5)  /* CH5持续处于灰区 */
#define FLIGHT_FAULT_INTERNAL   (1u << 31) /* 参数或状态非法 */

/* 每个安全周期由任务层一次性提交的输入快照。 */
typedef struct {
    uint8_t startup_complete;     /* BSP和任务启动检查已有结论 */
    uint8_t startup_ok;           /* 启动检查结论为成功 */
    uint8_t task_health_ok;       /* 执行链完整性 */
    uint8_t calibration_complete; /* 可信校准流程已经完成 */
    uint8_t imu_healthy;          /* 当前策略下有未过期、完整有效的IMU输入 */
    uint8_t rc_fresh;             /* 最新完整遥控帧未超过超时阈值 */
    uint8_t throttle_low;         /* 油门位于允许解锁的低位 */
    uint8_t arm_switch_active;    /* 解锁开关当前处于开启位置 */
    uint8_t fault_reset_request;  /* 操作者显式请求清除严重故障 */
    uint8_t input_tolerance;      /* 按有效数据期限容错 */
    uint8_t recovery_ready;       /* 锁定、低油门、有效输入已持续满足恢复期限 */
    uint8_t internal_error;       /* OS/命令完整性错误，不能当作普通缺帧 */
    uint32_t stop_faults;         /* 任务层请求的可恢复停止位 */
} FlightSafetyInput;

/* 状态机持久上下文，只允许FlightSafety_Init/Update维护。 */
typedef struct {
    FlightSafetyState state;      /* 当前安全状态 */
    uint32_t latched_faults;      /* 当前锁存的故障集合 */
    uint8_t previous_arm_switch;  /* 上周期开关状态，用于识别新边沿 */
    uint32_t transition_count;    /* 实际发生的状态转换次数 */
} FlightSafetyContext;

/* 本周期输出决策；电机层只能消费motor_allowed，不能自行推断。 */
typedef struct {
    FlightSafetyState state;   /* 更新后的状态 */
    uint32_t latched_faults;   /* 更新后的故障集合 */
    uint8_t motor_allowed;     /* 1表示允许提交非停机输出 */
    uint8_t state_changed;     /* 1表示本周期发生状态转换 */
} FlightSafetyDecision;

/* 初始化与单步更新。 */
void FlightSafety_Init(FlightSafetyContext *context);
uint8_t FlightSafety_Update(FlightSafetyContext *context,
                            const FlightSafetyInput *input,
                            FlightSafetyDecision *decision);

#endif
