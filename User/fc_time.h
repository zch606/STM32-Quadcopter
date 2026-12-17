/* 飞控统一微秒时间接口：TIM5计时，短时间差按32位无符号回绕计算。 */
#ifndef FC_TIME_H
#define FC_TIME_H

#include <stdint.h>

/* 必须在系统时钟配置完成后、首次读取时间前调用一次。 */
void FC_Time_Init(void);

/* 返回TIM5的微秒计数；约71.6分钟回绕，不是绝对日期时间。 */
uint32_t FC_Time_NowUs(void);

/* 仅适用于真实间隔小于2^32微秒的短时间差；数据有效性由调用方管理。 */
uint32_t FC_Time_ElapsedUs(uint32_t start_us, uint32_t end_us);

#endif
