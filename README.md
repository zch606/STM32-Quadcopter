# STM32 四轴飞控

面向 STM32F401RETx 的四轴飞控固件。系统使用 µC/OS-II 调度任务，从 HW-290B 采集惯性和磁场数据，完成姿态估计、遥控输入处理、闭环控制与四路电机输出。

## 从哪里读起

| 功能 | 入口 |
| --- | --- |
| 启动、时钟与任务调度 | [main.c](User/main.c)、[bsp.c](User/bsp.c)、[task.c](User/task.c) |
| 传感器与姿态解算 | [hw290b.c](User/hw290b.c)、[sensor_process.c](User/sensor_process.c)、[attitude.c](User/attitude.c) |
| 遥控与飞行控制 | [Remote_Control.c](User/Remote_Control.c)、[flight_control.c](User/flight_control.c) |
| 状态机与电机输出保护 | [flight_safety.c](User/flight_safety.c)、[motor_output_guard.c](User/motor_output_guard.c) |
| 看门狗与故障记录 | [flight_watchdog.c](User/flight_watchdog.c)、[fault_log.c](User/fault_log.c)、[故障解析操作手册](tools/故障解析操作手册.md) |

## 补齐驱动

仓库只保留了项目适配的时钟、中断和外设配置文件。构建前准备 ST 的 STM32F4xx Standard Peripherals Library V1.8.1（STSW-STM32065），从解压包的 Libraries 目录复制下列文件。使用标准外设库，HAL 库的接口不同。

| 来源（相对于 Libraries） | 工程目标 |
| --- | --- |
| `CMSIS/Include/` 中的 `core_cm4.h`、`core_cmFunc.h`、`core_cmInstr.h`、`core_cmSimd.h` | `DRIVER/CMSIS/` |
| `CMSIS/Device/ST/STM32F4xx/Include/` 中的 `stm32f4xx.h`、`system_stm32f4xx.h` | `DRIVER/CMSIS/` |
| `CMSIS/Device/ST/STM32F4xx/Source/Templates/arm/startup_stm32f401xx.s` | `DRIVER/CMSIS/` |
| `STM32F4xx_StdPeriph_Driver/inc/` 和 `src/` 中的头文件和源文件 | 分别复制到 `DRIVER/FWLib/inc/` 和 `DRIVER/FWLib/src/` |

保留仓库中的 `system_stm32f4xx.c`、`stm32f4xx_conf.h` 和 `stm32f4xx_it.c/.h`。项目通过 `User/bsp.c` 配置时钟。若发行包目录不同，可按表中的文件名查找。

## 编译

1. 在 Keil MDK 5 中准备 ARM Compiler 5.06 update 5 和 Keil STM32F4xx_DFP 2.16.0。
2. 打开 [project8.uvprojx](project8.uvprojx)，选择 `Target 1`。工程已定义 `STM32F401xx`、`USE_STDPERIPH_DRIVER` 和 `HSE_VALUE=8000000`。保留 [fault_log.sct](fault_log.sct) 的内存布局。
3. 执行 Rebuild，检查输出 `Objects/project8.axf`。本地使用配套驱动重建时，编译器提示未调用原厂的 `SetSysClock`。

**工程默认配置为 `S6_03_MOTOR_LINK_MODE=2`，可产生电机输出。** 台架调试前拆下桨叶，断开动力与执行器信号。仅验证无活动输出的逻辑时，将该宏改为 `1` 并重新编译。编译通过不代表完成实飞验证。

## 第三方组件

`uCOS-II/` 和 `SEGGER/` 保留各文件的版权与许可声明。µC/OS-II 的 Apache 2.0 许可文本见 [LICENSE.txt](uCOS-II/LICENSE.txt)。外部驱动按原厂发行包的许可使用。
