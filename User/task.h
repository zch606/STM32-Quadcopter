#ifndef __TASK_H
#define __TASK_H

#include "ucos_ii.h"          // µC/OS-II 核心
#include "SEGGER_SYSVIEW.h"   // SystemView（可选，如果任务中需要记录事件）
#include "hw290b.h"
#include "flight_safety.h"
#include "task_health.h"
#include "attitude.h"
// 任务优先级
#define PPM_TASK_PRIO      2
#define MOTOR_TASK_PRIO    3
#define SENSOR_TASK_PRIO   4
#define BT_TASK_PRIO       5
#define START_TASK_PRIO     1

// 任务栈大小
#define PPM_TASK_STK       256
#define MOTOR_TASK_STK    1024
#define SENSOR_TASK_STK    768
#define BT_TASK_STK       1536
#define START_TASK_STK     256

/* 匿名上位机遥测与状态帧周期。 */
#define ANO_TELEMETRY_TX_US       50000u
#define ANO_STATUS_TX_US         200000u

// 安全状态机最长检查周期和遥控完整帧失效阈值。
/* 电机任务按通知或超时执行安全检查。 */
#define FLIGHT_SAFETY_PERIOD_TICKS  4u
#define RC_FRAME_TIMEOUT_US     300000u

/* 任务完成票据阈值；单位与OS_TICKS_PER_SEC=1000一致，后续用SystemView复核。 */
#define TASK_HEALTH_PPM_TIMEOUT_TICKS       10u
#define TASK_HEALTH_SENSOR_TIMEOUT_TICKS    30u
#define TASK_HEALTH_STARTUP_GRACE_TICKS     30u

/* 连续3次读取失败作为链路告警；普通接入输出由最后有效数据50ms期限决定。 */
#define IMU_READ_FAILURE_LIMIT                3u
#if IMU_READ_FAILURE_LIMIT == 0u
#error "IMU_READ_FAILURE_LIMIT must be greater than zero"
#endif

/* RC_TARGET_CONFIG_BEGIN：遥控目标、解锁和恢复时限。 */
#define MOTOR_LINK_ARM_CONFIRM_US  40000u
#define MOTOR_LINK_GRAY_GRACE_US  100000u
#define MOTOR_LINK_RECOVERY_US    200000u
#define RC_TARGET_ROLL_MAX_RAD      0.3490658504f /* 20度，单轴范围。 */
#define RC_TARGET_PITCH_MAX_RAD     0.3490658504f
#define RC_TARGET_YAW_MAX_RADPS     1.0471975512f /* 60度/秒，机身Z速度。 */

/* 仅显式选择 2 才可经过仲裁提交活动输出，1 只做无输出验证。 */
#if !defined(S6_03_MOTOR_LINK_MODE) || ((S6_03_MOTOR_LINK_MODE != 1u) && (S6_03_MOTOR_LINK_MODE != 2u))
#error "S6_03_MOTOR_LINK_MODE must be explicitly set to 1 or 2"
#endif
/* RC_TARGET_CONFIG_END */

// 共享数据结构声明
typedef struct {
    HW290B_MPU6050_Data  mpu;
    SensorMpuSample     mpu_processed; /* 六面参数已加载；上电陀螺仪校准和本轮处理成功后valid=1。 */
    AttitudeSnapshot    attitude; /* 与MPU同轮发布；BT仅显示，不决定估计节奏。 */
    HW290B_HMC5883L_Data hmc;
    SensorMagSample hmc_processed;
    uint32_t           hmc_sequence; /* 接受一次完整读取才+1；不是芯片采样计数。 */
    uint32_t           hmc_read_finished_us; /* TIM5读取完成时间。 */
    uint8_t            hmc_sample_valid; /* 从未成功/超过250ms为0，成功读取恢复为1。 */
    HW290B_HmcDiagnostic hmc_diagnostic; /* 与原始数据在同一临界区发布。 */
    uint32_t           updated;   // 运行计数（每次Sensor任务循环+1）
    uint32_t           mpu_read_seq; /* MPU完整读取成功次数；不是芯片内部转换序号，失败不增加。 */
    uint32_t           mpu_read_finished_us; /* 最近一次MPU读取成功的完成时刻，不是芯片内部采样时刻。 */
    uint32_t           published_us; /* 最近一次传感器任务共享数据更新时刻。 */
} SensorData_t;

extern SensorData_t g_sensor;
// task.h 中添加
extern OS_STK StartTaskStk[];
extern volatile uint8_t g_os_ready;

extern volatile uint32_t g_heartbeatCounter; /* 仅表示SysTick计数，不具备喂狗授权 */
extern FlightSafetyContext g_flight_safety;
extern FlightSafetyDecision g_flight_safety_decision;

// 任务函数声明
void StartTask(void *p_arg);
void Task_PPM_Parse(void *p_arg);
void Task_Motor_Control(void *p_arg);
void Task_Sensor_Read(void *p_arg);
void Task_Bluetooth_TX(void *p_arg);

#endif
