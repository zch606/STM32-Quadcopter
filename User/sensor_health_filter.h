#ifndef __SENSOR_HEALTH_FILTER_H
#define __SENSOR_HEALTH_FILTER_H

/* 传感器读取健康滤波器：把偶发读取失败与连续链路故障分开处理。 */
#include <stdint.h>

typedef struct {
    uint8_t healthy;              /* 至少成功过一次，且连续失败尚未达到阈值 */
    uint8_t consecutive_failures; /* 连续失败次数，达到UINT8_MAX后保持饱和 */
} SensorHealthFilter;

void SensorHealthFilter_Init(SensorHealthFilter *filter);
uint8_t SensorHealthFilter_Record(SensorHealthFilter *filter,
                                  uint8_t sample_ok,
                                  uint8_t failure_limit);

#endif
