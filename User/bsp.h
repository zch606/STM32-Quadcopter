#ifndef __BSP_H
#define __BSP_H

#include "stm32f4xx.h"

/* 最近一次启动的RCC复位原因位图；在清除硬件标志前先保存。 */
#define BSP_RESET_CAUSE_NONE  0u
#define BSP_RESET_CAUSE_BOR   (1u << 0)
#define BSP_RESET_CAUSE_PIN   (1u << 1)
#define BSP_RESET_CAUSE_POR   (1u << 2)
#define BSP_RESET_CAUSE_SFT   (1u << 3)
#define BSP_RESET_CAUSE_IWDG  (1u << 4)
#define BSP_RESET_CAUSE_WWDG  (1u << 5)
#define BSP_RESET_CAUSE_LPWR  (1u << 6)

void BSP_Init(void);        // 总初始化

// 以下为各模块的独立初始化，供 BSP_Init 内部调用
void BSP_Clock_Init(void);
void BSP_Bluetooth_Init(void);
void BSP_MotorPWM_Init(void);
void BSP_PPM_Capture_Init(void);
void BSP_HW290B_Init(void);
void BSP_NVIC_Prio(void);
uint32_t BSP_GetResetCause(void); /* 只读访问启动早期保存的复位原因 */
#endif
