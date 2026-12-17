/* 传感器读取健康滤波器：只按新的实际采样结果累计，避免任务快循环重复计算同一次失败。 */
#include "sensor_health_filter.h"
#include <limits.h>

void SensorHealthFilter_Init(SensorHealthFilter *filter)
{
    if (filter == (SensorHealthFilter *)0) return;

    /* 首次成功读取前保持失败关闭，不能用尚未验证的数据参与解锁。 */
    filter->healthy = 0u;
    filter->consecutive_failures = 0u;
}

uint8_t SensorHealthFilter_Record(SensorHealthFilter *filter,
                                  uint8_t sample_ok,
                                  uint8_t failure_limit)
{
    if ((filter == (SensorHealthFilter *)0) || (failure_limit == 0u)) {
        return 0u;
    }

    if (sample_ok != 0u) {
        /* 任一次真实成功都结束当前失败序列，并允许上层重新评估健康状态。 */
        filter->consecutive_failures = 0u;
        filter->healthy = 1u;
    } else {
        if (filter->consecutive_failures < UINT8_MAX) {
            filter->consecutive_failures++;
        }

        /* 短暂失败期间继续使用上一帧有效数据；达到阈值后才宣告链路不健康。 */
        if (filter->consecutive_failures >= failure_limit) {
            filter->healthy = 0u;
        }
    }

    return 1u;
}
