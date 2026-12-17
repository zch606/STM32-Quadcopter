#include "bsp.h"
#include "i2c.h"
#include "bluetooth.h"
#include "motor.h"
#include "remote_control.h"
#include "hw290b.h"
#include "ucos_ii.h"
#include "stm32f4xx_rcc.h"
#include "fc_time.h"
#include "fault_log.h"

static uint32_t g_bsp_reset_cause = BSP_RESET_CAUSE_NONE;

/* RCC复位标志可能同时存在，必须先完整快照，再统一清除。 */
static void BSP_CaptureResetCause(void)
{
    uint32_t cause = BSP_RESET_CAUSE_NONE;

    if (RCC_GetFlagStatus(RCC_FLAG_BORRST) != RESET) cause |= BSP_RESET_CAUSE_BOR;
    if (RCC_GetFlagStatus(RCC_FLAG_PINRST) != RESET) cause |= BSP_RESET_CAUSE_PIN;
    if (RCC_GetFlagStatus(RCC_FLAG_PORRST) != RESET) cause |= BSP_RESET_CAUSE_POR;
    if (RCC_GetFlagStatus(RCC_FLAG_SFTRST) != RESET) cause |= BSP_RESET_CAUSE_SFT;
    if (RCC_GetFlagStatus(RCC_FLAG_IWDGRST) != RESET) cause |= BSP_RESET_CAUSE_IWDG;
    if (RCC_GetFlagStatus(RCC_FLAG_WWDGRST) != RESET) cause |= BSP_RESET_CAUSE_WWDG;
    if (RCC_GetFlagStatus(RCC_FLAG_LPWRRST) != RESET) cause |= BSP_RESET_CAUSE_LPWR;

    g_bsp_reset_cause = cause;
    RCC_ClearFlag();
}

uint32_t BSP_GetResetCause(void)
{
    return g_bsp_reset_cause;
}

//配置系统时钟 Y
void SystemClock_Config(void) {
	// 1. 配置FLASH等待状态
    FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN | FLASH_ACR_LATENCY_2WS;// 原理：因为时钟速度提高，FLASH读取需要等待84MHz(11.9ns)需要2个等待状态，否则CPU读取FLASH(物理特性，读取时间为30ns)会出错
	
    // 2. 打开HSE并等待稳定
    RCC->CR |= RCC_CR_HSEON;
    while(!(RCC->CR & RCC_CR_HSERDY));
    
    // 3. 配置PLL
    RCC->PLLCFGR  = (4 << 0) |   // M=4: 8MHz/4 = 2MHz,在VCO之前分频PLL输入时钟，VCO输入频率=2MHz可限制PPL抖动
					(168 << 6) | // N=168: 2MHz×168 = 336MHz, VCO输出频率 = VCO输入频率 × PLLN
					(1 << 16) |  // P=4: 336MHz/4 = 84MHz,
                    (7u << 24) | // PLLQ=7，336 MHz / 7 = 48 MHz
	RCC_PLLCFGR_PLLSRC_HSE;//[Bit22: 1],选择HSE振荡器时钟作为PLL的输入时钟
    
    // 4. 打开PLL并等待锁定
    RCC->CR |= RCC_CR_PLLON;
    while(!(RCC->CR & RCC_CR_PLLRDY));
    
    // 5. 配置总线分频
	//因为不同外设有最大频率限制，不同外设挂载在不同总线上
    RCC->CFGR |= RCC_CFGR_HPRE_DIV1;   // AHB不分频 = 84MHz
    RCC->CFGR |= RCC_CFGR_PPRE1_DIV2;  // APB1分频2 = 42MHz
    RCC->CFGR |= RCC_CFGR_PPRE2_DIV1;  // APB2不分频 = 84MHz
    
    // 6. 选择PLL作为系统时钟源并等待稳定
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL);
}
void BSP_NVIC_Prio(void){
	// 1. 设置中断优先级分组：4 位抢占优先级，0 位子优先级 
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);   // 使用标准库函数更清晰

	// PendSV 最低，SysTick 高一级。启动任务完成资源检查后才使能节拍。
	NVIC_SetPriority(PendSV_IRQn, 15);  //PendSV的优先级在OSStartHighReady中已经配置为最低。
	NVIC_SetPriority(SysTick_IRQn, 14);

	// 3. 设置其他外设中断优先级（示例）
	NVIC_SetPriority(TIM2_IRQn, 1);    // PPM 捕获，高于 PendSV
    // NVIC_SetPriority(USART1_IRQn, 2);  // 蓝牙接收，USART1 接收中断暂不使能 NVIC（当前工程未实现 USART1_IRQHandler）

	// 4. 使能外设中断
    NVIC_EnableIRQ(TIM2_IRQn);
    //NVIC_EnableIRQ(USART1_IRQn);

	//6. 使能 DWT 周期计数器（用于 SystemView 时间戳） 
	//  使能内核调试跟踪单元（解锁 DWT）
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	//  清零计数器
	DWT->CYCCNT = 0;
	//  使能 CYCCNT 开始计数
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}
void BSP_Clock_Init(void)
{
    // 将 SystemClock_Config() 移到这里
    SystemClock_Config();   // 你原来的函数
}

/* 仅用于调度前的传感器等待。TIM5 自由运行，允许计数跨零。 */
static void BSP_WaitSensorUs(uint32_t duration_us)
{
    uint32_t start = FC_Time_NowUs();
    while (FC_Time_ElapsedUs(start, FC_Time_NowUs()) < duration_us) {
    }
}

// 初始化蓝牙串口。
void BSP_Bluetooth_Init(void)
{
    Bluetooth_Init();   
}

void BSP_MotorPWM_Init(void)
{
    /* 初始化时保持四路停止输出。 */
    TIM3_Config();
}

void BSP_PPM_Capture_Init(void)
{
    RemoteControl_Init();   // 配置 TIM2 捕获，但中断中不要直接使用 OS 服务
}

/* 启动时只报告一次身份/配置回读，不在采样任务中反复查身份。 */
static void BSP_ReportHmcInit(void)
{
    HW290B_HmcDiagnostic diagnostic;
    char buffer[16];
    uint8_t i;
    HW290B_GetHmcDiagnostic(&diagnostic);
    Bluetooth_SendString("BOOT:HMC ID=");
    for (i = 0u; i < 3u; i++) {
        if (i != 0u) Bluetooth_SendString(",");
        Int2Str((int32_t)diagnostic.id[i], buffer, 0);
        Bluetooth_SendString(buffer);
    }
    Bluetooth_SendString(" CFG=");
    for (i = 0u; i < 3u; i++) {
        if (i != 0u) Bluetooth_SendString(",");
        Int2Str((int32_t)diagnostic.config[i], buffer, 0);
        Bluetooth_SendString(buffer);
    }
    Bluetooth_SendString(" VERIFIED=");
    Bluetooth_SendString(diagnostic.verified ? "1" : "0");
    Bluetooth_SendString(" WHY=");
    Int2Str((int32_t)diagnostic.reason, buffer, 0);
    Bluetooth_SendString(buffer);
    Bluetooth_SendString(" I2C=");
    Int2Str((int32_t)diagnostic.i2c_diag, buffer, 0);
    Bluetooth_SendString(buffer);
    Bluetooth_SendString("\r\n");
}

void BSP_HW290B_Init(void)
{
    uint8_t ok = 0;

    Bluetooth_SendString("BOOT:HW290B\r\n");

    // 冷启动时先给传感器和总线一点稳定时间，再进行初始化
    BSP_WaitSensorUs(300000u);

    // 允许有限次重试，避免第一次上电时器件还没 ready
    for (uint8_t attempt = 0; attempt < 3u; attempt++) {
        Bluetooth_SendString("BOOT:TRY\r\n");
        ok = HW290B_Init();
        BSP_ReportHmcInit();
        if (ok != 0u) {
            Bluetooth_SendString("BOOT:HW290B_OK\r\n");
            break;
        }
        Bluetooth_SendString("BOOT:HW290B_FAIL\r\n");
        BSP_WaitSensorUs(200000u);
        I2C1_Init();
    }
}
static void BSP_ReportResetCause(void)
{
    uint32_t cause = BSP_GetResetCause();

    Bluetooth_SendString("RST:");
    Bluetooth_SendString("BOR=");
    Bluetooth_SendString((cause & BSP_RESET_CAUSE_BOR) ? "1" : "0");
    Bluetooth_SendString(" PIN=");
    Bluetooth_SendString((cause & BSP_RESET_CAUSE_PIN) ? "1" : "0");
    Bluetooth_SendString(" POR=");
    Bluetooth_SendString((cause & BSP_RESET_CAUSE_POR) ? "1" : "0");
    Bluetooth_SendString(" SFT=");
    Bluetooth_SendString((cause & BSP_RESET_CAUSE_SFT) ? "1" : "0");
    Bluetooth_SendString(" IWDG=");
    Bluetooth_SendString((cause & BSP_RESET_CAUSE_IWDG) ? "1" : "0");
    Bluetooth_SendString(" WWDG=");
    Bluetooth_SendString((cause & BSP_RESET_CAUSE_WWDG) ? "1" : "0");
    Bluetooth_SendString(" LPWR=");
    Bluetooth_SendString((cause & BSP_RESET_CAUSE_LPWR) ? "1" : "0");
    Bluetooth_SendString("\r\n");
}

void BSP_Init(void)
{
    /* 第一时间保留上次复位原因，后续初始化不能再直接读取已清标志。 */
    BSP_CaptureResetCause();
    BSP_Clock_Init();
    /* 系统时钟稳定后先启动公共微秒计数，供后续外设和任务记录时刻。 */
    FC_Time_Init();
    BSP_NVIC_Prio();

    /* PWM停止值优先于串口日志和传感器重试，避免启动阻塞延迟安全输出。 */
    BSP_MotorPWM_Init();
    Fault_Boot(BSP_GetResetCause()); /* 先建立停止输出，再归档；尚未启动业务及看门狗。 */
    BSP_Bluetooth_Init();
    Bluetooth_SendString("BOOT:BT_OK\r\n");
    BSP_ReportResetCause();
    BSP_PPM_Capture_Init();
    BSP_HW290B_Init();
}
