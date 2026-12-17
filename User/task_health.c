/* 任务健康票据策略：使用32位无符号节拍差，支持OSTimeGet回绕且便于主机测试。 */
#include "task_health.h"

static void TaskHealth_SetClosedDecision(TaskHealthDecision *decision)
{
    if (decision != (TaskHealthDecision *)0) {
        decision->stale_mask = TASK_HEALTH_STALE_INTERNAL;
        decision->healthy = 0u;
        decision->in_startup_grace = 0u;
    }
}

uint8_t TaskHealth_Init(TaskHealthContext *context, uint32_t now_tick)
{
    uint8_t channel;

    if (context == (TaskHealthContext *)0) return 0u;

    context->start_tick = now_tick;
    for (channel = 0u; channel < (uint8_t)TASK_HEALTH_CHANNEL_COUNT; channel++) {
        context->tickets[channel].last_completed_tick = now_tick;
        context->tickets[channel].seen = 0u;
    }
    return 1u;
}

uint8_t TaskHealth_Report(TaskHealthContext *context,
                          TaskHealthChannel channel,
                          uint32_t now_tick)
{
    if ((context == (TaskHealthContext *)0) ||
        ((uint32_t)channel >= (uint32_t)TASK_HEALTH_CHANNEL_COUNT)) {
        return 0u;
    }

    /* 先写时刻、后置seen，避免首次读取看到“已出现”但仍是初始化时刻。 */
    context->tickets[channel].last_completed_tick = now_tick;
    context->tickets[channel].seen = 1u;
    return 1u;
}

uint8_t TaskHealth_Evaluate(const TaskHealthContext *context,
                            const TaskHealthLimits *limits,
                            uint32_t now_tick,
                            TaskHealthDecision *decision)
{
    uint32_t startup_age;
    uint32_t ppm_age;
    uint32_t sensor_age;

    TaskHealth_SetClosedDecision(decision);
    if ((context == (const TaskHealthContext *)0) ||
        (limits == (const TaskHealthLimits *)0) ||
        (decision == (TaskHealthDecision *)0) ||
        (limits->ppm_timeout_ticks == 0u) ||
        (limits->sensor_timeout_ticks == 0u) ||
        (limits->startup_grace_ticks == 0u)) {
        return 0u;
    }

    startup_age = now_tick - context->start_tick;
    decision->stale_mask = TASK_HEALTH_STALE_NONE;
    decision->in_startup_grace =
        (uint8_t)(startup_age <= limits->startup_grace_ticks);

    /* 启动任务刚删除时，低优先级传感器任务尚可能没有首次运行。 */
    if (decision->in_startup_grace != 0u) {
        decision->healthy = 1u;
        return 1u;
    }

    ppm_age = now_tick - context->tickets[TASK_HEALTH_CHANNEL_PPM].last_completed_tick;
    if ((context->tickets[TASK_HEALTH_CHANNEL_PPM].seen == 0u) ||
        (ppm_age > limits->ppm_timeout_ticks)) {
        decision->stale_mask |= TASK_HEALTH_STALE_PPM;
    }

    sensor_age = now_tick -
        context->tickets[TASK_HEALTH_CHANNEL_SENSOR].last_completed_tick;
    if ((context->tickets[TASK_HEALTH_CHANNEL_SENSOR].seen == 0u) ||
        (sensor_age > limits->sensor_timeout_ticks)) {
        decision->stale_mask |= TASK_HEALTH_STALE_SENSOR;
    }

    decision->healthy = (uint8_t)(decision->stale_mask == TASK_HEALTH_STALE_NONE);
    return 1u;
}
