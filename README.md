# STM32 四轴飞控

面向 STM32F401RETx 的四轴飞控固件。系统使用 µC/OS-II 调度任务，从 HW-290B 采集惯性和磁场数据，完成姿态估计、遥控输入处理、闭环控制与四路电机输出。

## V8 通信与故障工具

本版使用匿名助手 V8 协议。需要旧版时可检出 [V7 基线 2d52bba](https://github.com/zch606/STM32-Quadcopter/tree/2d52bbaf3f5fb4afb1b69336e66c138b836a6f14)。本次验证范围为编译和离线测试，未完成实飞验收。PWM 遥测读取定时器比较寄存器，无法证明引脚波形或电机实际转速。

- 使用匿名助手 v2.0.1 时，先备份已有灵活帧配置，再导入 [V8 字段定义](tools/ano_v8/AnoAssistant_V8_F401RE.json)。HC-05 串口使用 115200、8N1。先连接，再搜索 F401RE（飞控地址 0xDB，上位机地址 0xFE）。
- 标准帧为 01～04，其中 02 使用三轴磁场和状态共 7 字节。F2、F4、F6～F9 各含 10 个 Int32。F4 在本次上电首次接受 BiasComp 写入后才持续发布。参数列表支持读取和调整 RAM 中的 Beta_x10000 和 BiasComp。
- 可选布局位于 [tools/ano_v8](tools/ano_v8/)。退出助手，备份 Windows 文档目录下 AnoAssistant2/config 中的同名文件，再复制 waveplot.json 和 protocol_data_dashboard.json。布局含 80 个波形通道和 30 张看板卡片。暂停后左键软盘保存 CSV，文件夹按钮回读。电脑时间可重复，未更新列沿用上次值，大整数标志位可能损失精度。
- [故障解析操作手册](tools/故障解析操作手册.md)介绍只读导出、历史识别、容量和单独清除。读日志无需运行清除工具。

## 从哪里读起

| 功能 | 入口 |
| --- | --- |
| 启动、时钟与任务调度 | [main.c](User/main.c)、[bsp.c](User/bsp.c)、[task.c](User/task.c) |
| 传感器与姿态解算 | [hw290b.c](User/hw290b.c)、[sensor_process.c](User/sensor_process.c)、[attitude.c](User/attitude.c) |
| 遥控与飞行控制 | [Remote_Control.c](User/Remote_Control.c)、[flight_control.c](User/flight_control.c) |
| 状态机与电机输出保护 | [flight_safety.c](User/flight_safety.c)、[motor_output_guard.c](User/motor_output_guard.c) |
| 看门狗与故障记录 | [flight_watchdog.c](User/flight_watchdog.c)、[fault_log.c](User/fault_log.c)、[故障解析操作手册](tools/故障解析操作手册.md) |

## 快速编译

工程已包含 STM32F4xx 标准外设库 V1.8.1、CMSIS、启动文件、µC/OS-II 和 SEGGER 源码。下载 ZIP 并完整解压，或克隆仓库即可。无需手动复制驱动，也无需连接开发板。

1. 准备 Keil MDK 5、ARM Compiler 5.06 update 5（build 528）和 Keil STM32F4xx_DFP 2.16.0。若只安装了 Arm Compiler 6，请先安装并在 µVision 中注册上述 ARMCC 5 工具链。编译器许可需支持超过 32 KiB 的程序。
2. 打开根目录的 [project8.uvprojx](project8.uvprojx)，选择 `Target 1`，确认设备为 STM32F401RETx。
3. 选择 **Project → Rebuild all target files**。链接成功后，固件位于 `Objects/project8.axf`，映射文件位于 `Listings/project8.map`。

工程按 8 MHz 外部晶振配置，时钟由 [bsp.c](User/bsp.c) 初始化。因此编译器可能报告原厂 `SetSysClock` 未被调用（#177-D）。保留 [fault_log.sct](fault_log.sct) 的内存布局，避免覆盖故障记录区。

**工程默认配置为 `S6_03_MOTOR_LINK_MODE=2`，可产生电机输出。** 台架调试前拆下桨叶，断开动力与执行器信号。仅验证无活动输出的逻辑时，将该宏改为 `1` 并重新编译。编译通过不代表完成实飞验证。

## 第三方组件

`uCOS-II/` 和 `SEGGER/` 保留各文件的版权与许可声明。µC/OS-II 的 Apache 2.0 许可文本见 [LICENSE.txt](uCOS-II/LICENSE.txt)。STM32F4 驱动和 CMSIS 的版权、许可及原厂链接见 [驱动许可说明](DRIVER/LICENSE.md)。
