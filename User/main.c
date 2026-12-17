/* 飞控启动入口：初始化外设并启动µC/OS-II任务。 */
#include "stm32f4xx.h"
#include "ucos_ii.h"
#include "bsp.h"
#include "task.h"

/* 完成板级初始化，创建启动任务后，将调度交给操作系统。 */
int main(void)
{
    // 1. 初始化时钟、传感器、蓝牙、遥控接收和电机等板级外设。
    BSP_Init();

    // 2. BSP 已启动 DWT。内核初始化创建任务前先配置跟踪器。
    OS_TRACE_INIT();
    OSInit();

    // 3. 创建启动任务，由它继续创建各业务任务。
    static volatile INT8U start_task_error;
    start_task_error = OSTaskCreate(StartTask, (void *)0,
                                   &StartTaskStk[START_TASK_STK-1], START_TASK_PRIO);
    if (start_task_error != OS_ERR_NONE) {
        /* 保留初始停止输出和调试错误码，不启动调度。 */
        for (;;) { __WFI(); }
    }

    // 4. 启动任务调度，正常运行时不会返回。
    OSStart();
    return 0;
}
