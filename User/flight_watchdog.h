#ifndef __FLIGHT_WATCHDOG_H
#define __FLIGHT_WATCHDOG_H

/* IWDG硬件适配层：启动只执行一次，周期刷新权只授予电机安全任务。 */
#include <stdint.h>

#define FLIGHT_WATCHDOG_PRESCALER_DIV       32u
#define FLIGHT_WATCHDOG_RELOAD_VALUE       127u
#define FLIGHT_WATCHDOG_LSI_MIN_HZ       17000u
#define FLIGHT_WATCHDOG_LSI_TYP_HZ       32000u
#define FLIGHT_WATCHDOG_LSI_MAX_HZ       47000u

/* 初始化结果与运行期喂狗许可分开：失败不能伪装为已启动。 */
typedef enum {
    FLIGHT_WATCHDOG_INIT_NOT_STARTED = 0,
    FLIGHT_WATCHDOG_INIT_OK,
    FLIGHT_WATCHDOG_INIT_LSI_TIMEOUT,
    FLIGHT_WATCHDOG_INIT_UPDATE_TIMEOUT,
    FLIGHT_WATCHDOG_INIT_WAIT_LIMIT
} FlightWatchdogInitStatus;

/* 普通调试默认冻结IWDG，避免断点单步触发复位。 */
#ifndef FLIGHT_WATCHDOG_FREEZE_IN_DEBUG
#define FLIGHT_WATCHDOG_FREEZE_IN_DEBUG      1u
#endif

uint8_t FlightWatchdog_Start(void);
uint8_t FlightWatchdog_ServiceFromMotorTask(void);
uint8_t FlightWatchdog_IsStarted(void);

#endif
