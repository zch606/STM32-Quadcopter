#ifndef __TASK_HEALTH_H
#define __TASK_HEALTH_H

/* 任务健康票据模块：只判断关键任务是否按期完成循环，不判断业务数据是否有效。 */
#include <stdint.h>

typedef enum {
    TASK_HEALTH_CHANNEL_PPM = 0,
    TASK_HEALTH_CHANNEL_SENSOR,
    TASK_HEALTH_CHANNEL_COUNT
} TaskHealthChannel;

#define TASK_HEALTH_STALE_NONE      0u
#define TASK_HEALTH_STALE_PPM       (1u << 0)
#define TASK_HEALTH_STALE_SENSOR    (1u << 1)
#define TASK_HEALTH_STALE_INTERNAL  (1u << 31)

typedef struct {
    uint32_t last_completed_tick; /* 最近一次完整循环结束时刻 */
    uint8_t seen;                 /* 该任务是否至少完成过一次 */
} TaskHealthTicket;

typedef struct {
    uint32_t start_tick; /* 启动宽限期的起点 */
    TaskHealthTicket tickets[TASK_HEALTH_CHANNEL_COUNT];
} TaskHealthContext;

typedef struct {
    uint32_t ppm_timeout_ticks;
    uint32_t sensor_timeout_ticks;
    uint32_t startup_grace_ticks;
} TaskHealthLimits;

typedef struct {
    uint32_t stale_mask;       /* 过期或从未出现的关键任务位图 */
    uint8_t healthy;           /* 1表示关键任务均可继续授权喂狗 */
    uint8_t in_startup_grace;  /* 1表示仍在有限启动宽限期内 */
} TaskHealthDecision;

uint8_t TaskHealth_Init(TaskHealthContext *context, uint32_t now_tick);
uint8_t TaskHealth_Report(TaskHealthContext *context,
                          TaskHealthChannel channel,
                          uint32_t now_tick);
uint8_t TaskHealth_Evaluate(const TaskHealthContext *context,
                            const TaskHealthLimits *limits,
                            uint32_t now_tick,
                            TaskHealthDecision *decision);

#endif
