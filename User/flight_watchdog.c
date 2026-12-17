/* 飞控独立看门狗硬件适配：集中全部IWDG寄存器操作，防止其他模块旁路喂狗。 */
#include "flight_watchdog.h"
#include "fc_time.h"
#include "stm32f4xx_dbgmcu.h"
#include "stm32f4xx_iwdg.h"
#include "stm32f4xx_rcc.h"

#define FLIGHT_WATCHDOG_WAIT_TIMEOUT_US       20000u
/* TIM5异常时的最后有界保护，不作为正常情况下的时间尺度。 */
#define FLIGHT_WATCHDOG_REGISTER_WAIT_LIMIT  1000000u

static volatile uint8_t g_flight_watchdog_started = 0u;
static volatile FlightWatchdogInitStatus g_init_status = FLIGHT_WATCHDOG_INIT_NOT_STARTED;
static volatile uint32_t g_init_register_status = 0u;

/* 等待LSI就绪；正常按微秒超时，备用循环上限防止时间基准失效后死等。 */
static uint8_t FlightWatchdog_WaitForLsi(void)
{
    uint32_t remaining = FLIGHT_WATCHDOG_REGISTER_WAIT_LIMIT;
    uint32_t started_us = FC_Time_NowUs();

    RCC_LSICmd(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_LSIRDY) == RESET) {
        if ((uint32_t)(FC_Time_NowUs() - started_us) >= FLIGHT_WATCHDOG_WAIT_TIMEOUT_US) {
            g_init_status = FLIGHT_WATCHDOG_INIT_LSI_TIMEOUT;
            return 0u;
        }
        if (remaining == 0u) {
            g_init_status = FLIGHT_WATCHDOG_INIT_WAIT_LIMIT;
            return 0u;
        }
        remaining--;
    }
    return 1u;
}

/* IWDG已经启用后，等待跨LSI时钟域的PR/RLR更新完成。 */
static uint8_t FlightWatchdog_WaitForRegisterUpdate(void)
{
    uint32_t remaining = FLIGHT_WATCHDOG_REGISTER_WAIT_LIMIT;
    uint32_t started_us = FC_Time_NowUs();

    while ((IWDG_GetFlagStatus(IWDG_FLAG_PVU) != RESET) ||
           (IWDG_GetFlagStatus(IWDG_FLAG_RVU) != RESET)) {
        if ((uint32_t)(FC_Time_NowUs() - started_us) >= FLIGHT_WATCHDOG_WAIT_TIMEOUT_US) {
            g_init_status = FLIGHT_WATCHDOG_INIT_UPDATE_TIMEOUT;
            return 0u;
        }
        if (remaining == 0u) {
            g_init_status = FLIGHT_WATCHDOG_INIT_WAIT_LIMIT;
            return 0u;
        }
        remaining--;
    }
    return 1u;
}

/* 仅StartTask调用：启用→配置→等待更新→首次重装，成功后才允许周期服务。 */
uint8_t FlightWatchdog_Start(void)
{
    if (g_flight_watchdog_started != 0u) return 1u;
    if (FlightWatchdog_WaitForLsi() == 0u) {
        g_init_register_status = IWDG->SR;
        return 0u;
    }

#if FLIGHT_WATCHDOG_FREEZE_IN_DEBUG == 1u
    DBGMCU_APB1PeriphConfig(DBGMCU_IWDG_STOP, ENABLE);
#else
    DBGMCU_APB1PeriphConfig(DBGMCU_IWDG_STOP, DISABLE);
#endif

    /* 先真正启用，再等待配置更新；不能在启用前卡在PVU/RVU轮询。
     * 参照ST官方F4初始化次序。启用后不可关闭，失败时保持停机并停止周期喂狗。 */
    IWDG_Enable();
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_32);
    IWDG_SetReload(FLIGHT_WATCHDOG_RELOAD_VALUE);
    if (FlightWatchdog_WaitForRegisterUpdate() == 0u) {
        g_init_register_status = IWDG->SR;
        return 0u;
    }

    /* 更新完成后首次装入127；运行期理论超时仍约87.15～240.94 ms。 */
    IWDG_ReloadCounter();
    g_init_register_status = IWDG->SR;
    g_init_status = FLIGHT_WATCHDOG_INIT_OK;
    g_flight_watchdog_started = 1u;
    return 1u;
}

uint8_t FlightWatchdog_ServiceFromMotorTask(void)
{
    if (g_flight_watchdog_started == 0u) return 0u;

    /* 本工程唯一周期重装语句；调用点必须位于Motor_Commit之后。 */
    IWDG_ReloadCounter();
    return 1u;
}

uint8_t FlightWatchdog_IsStarted(void)
{
    return g_flight_watchdog_started;
}
