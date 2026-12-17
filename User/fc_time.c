/* 飞控统一时间服务：独占TIM5作为1 MHz自由运行计数器，不产生周期中断。 */
#include "fc_time.h"

#ifndef FC_TIME_HOST_TEST
#include "stm32f4xx.h"

void FC_Time_Init(void)
{
    /* 当前工程HCLK=84 MHz、APB1=42 MHz；分频后的TIM5输入仍为84 MHz。 */
    RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;
    (void)RCC->APB1ENR; /* 读回确保外设时钟使能先于寄存器访问生效。 */

    TIM5->CR1 = 0u;
    TIM5->PSC = 83u;          /* 84 MHz / (83 + 1) = 1 MHz，即每计数1 us。 */
    TIM5->ARR = 0xFFFFFFFFu;  /* 使用完整32位计数范围。 */
    TIM5->EGR = TIM_EGR_UG;  /* 立即装载预分频值，不等第一次自然更新。 */
    TIM5->SR = 0u;           /* 清除软件更新产生的状态标志。 */
    TIM5->CNT = 0u;
    TIM5->CR1 = TIM_CR1_CEN; /* 从此保持自由运行，运行期不得再次清零。 */
}

uint32_t FC_Time_NowUs(void)
{
    return TIM5->CNT;
}
#endif

uint32_t FC_Time_ElapsedUs(uint32_t start_us, uint32_t end_us)
{
    /* C语言的无符号减法按模2^32运算，可正确跨越一次计数回绕。 */
    return (uint32_t)(end_us - start_us);
}
