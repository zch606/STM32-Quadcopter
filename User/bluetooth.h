#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H

#include "stm32f4xx.h"
#include "stm32f4xx_conf.h"
#include "ucos_ii.h"
#include <string.h>

// 蓝牙缓冲区大小
#define BLUETOOTH_RX_BUFFER_SIZE 128

/* HC-05 使用 115200/8N1。 */
#ifndef BLUETOOTH_UART_BAUD
#define BLUETOOTH_UART_BAUD 115200u
#endif

/* ATTITUDE_WIRE_TYPES_BEGIN：匿名上位机遥测。 */
/* 联调选择：1仅欧拉角、2仅显示四元数、3同时发送；不影响内部姿态。 */
#ifndef BLUETOOTH_ANO_POSE_FRAMES
#define BLUETOOTH_ANO_POSE_FRAMES 3u
#endif
#if (BLUETOOTH_ANO_POSE_FRAMES < 1u) || (BLUETOOTH_ANO_POSE_FRAMES > 3u)
#error "BLUETOOTH_ANO_POSE_FRAMES must be 1, 2 or 3"
#endif
#define BLUETOOTH_ANO_INERTIAL    0x01u
#define BLUETOOTH_ANO_MAGNETIC    0x02u
#define BLUETOOTH_ANO_EULER       0x03u
#define BLUETOOTH_ANO_QUATERNION  0x04u
#define BLUETOOTH_ANO_STATUS      0xF2u
#define BLUETOOTH_ANO_BIAS        0xF4u
#define BLUETOOTH_ANO_SAFETY      0xF8u /* 新格式：十个S32，独立安全诊断。 */
#define BLUETOOTH_ANO_RAW9         0xF9u /* 九轴原始计数及状态，不依赖SI校准。 */
#define BLUETOOTH_TELEMETRY_MAX  46u /* 最大载荷十个S32，另有帧头和校验。 */
typedef struct {
    uint32_t mpu_sequence, mpu_time_us;
    uint32_t raw_mpu_sequence, raw_mpu_time_us; /* 传感器值对应的来源，与姿态来源分开。 */
    uint32_t hmc_sequence, hmc_time_us;
    uint8_t attitude_valid, attitude_flags, calibrated;
    uint8_t mpu_valid, hmc_valid;
    float q_db[4], euler_rad[3];
    float accel_mps2[3], gyro_radps[3];
    int16_t hmc_raw[3];
    uint32_t mag_display_sequence, mag_display_time_us;
    float mag_calibrated[3]; /* 无量纲补偿值，02发送×1000。 */
    uint8_t mag_display_available, mag_display_valid;
    int16_t mpu_raw[6]; /* ACC XYZ、GYR XYZ，原始计数。 */
    uint8_t raw_mpu_valid, accel_calibrated, gyro_calibrated;
    float attitude_dt_s;
    int32_t bias[10]; /* F4：SEQ、开关、标志、ζ×1e8、bias/采用gyro各三轴×1e6。 */
    uint8_t bias_visible; /* 首次采用开关后持续显示，关闭也不能残留旧开启状态。 */
    int32_t safety[10]; /* F8不依赖姿态有效；状态/原因/首次原因/三年龄/失败/任务/CH5/停止。 */
} BluetoothTelemetrySample;
/* ATTITUDE_WIRE_TYPES_END */

/* 匿名协议编码。01 发送校准后的六轴量，F9 保留原始计数，F8 独立报告安全状态。 */
uint16_t Bluetooth_EncodeAno(const BluetoothTelemetrySample *sample,
    uint8_t frame_id, uint32_t now_us, uint8_t *output, uint16_t capacity);

/* ANO_PARAMETER_TYPES_BEGIN：本项目β参数，非匿名软件内置参数编号。 */
#ifndef BLUETOOTH_ANO_BETA_ID
#define BLUETOOTH_ANO_BETA_ID 0x7F01u
#endif
#define BLUETOOTH_ANO_BETA_SCALE 10000u
#define BLUETOOTH_ANO_BETA_MAX   10000u /* β范围0～1；0关闭重力纠偏。 */
#define BLUETOOTH_ANO_BIAS_ID    0x7F03u /* 项目自定义：0关闭、1开启，仅RAM。 */
#if (BLUETOOTH_ANO_BETA_ID > 65535u)
#error "BLUETOOTH_ANO_BETA_ID must fit U16"
#endif
/* 蓝牙任务有界处理匿名参数帧和 CTRL 文本。 */
void Bluetooth_AnoParameterPoll(uint32_t now_us);
/* 只由Sensor任务调用：取走一个待采用值，采用后发布实际值。
 * 值为β×10000；已在BT侧校验，调用者只修改beta，不复位四元数。 */
uint8_t Bluetooth_AnoTakeBeta(int32_t *scaled_beta);
void Bluetooth_AnoBetaApplied(int32_t scaled_beta);
uint8_t Bluetooth_AnoTakeBiasComp(int32_t *enabled);
void Bluetooth_AnoBiasCompApplied(int32_t enabled);
/* 手动Yaw调参：AP为零占位，完整命令不授予动力许可。 */
typedef struct {
    uint32_t received_us, gain[4]; /* AP/KP/KI/KD乘1e6。 */
    uint8_t valid;
} BluetoothCtrlCommand;
uint8_t Bluetooth_CtrlTakeCommand(BluetoothCtrlCommand *command);
void Bluetooth_CtrlPublish(const int32_t record[20]);
void Bluetooth_CtrlTransmit(void);
/* ANO_PARAMETER_TYPES_END */

// 函数声明
void Bluetooth_Init(void);
void Bluetooth_SendByte(uint8_t data);
void Bluetooth_SendString(char *str);
void Int2Str(int32_t num, char *str, uint8_t *len);  // 整型转字符串（复用）

uint8_t Bluetooth_ReadByte(uint8_t *data); // 读取一个字节，返回0表示无数据

#define BLUETOOTH_RX_FAULT_OVERFLOW 1u
#define BLUETOOTH_RX_FAULT_UART     2u
uint32_t Bluetooth_GetRxFaultCount(void);

// 串口1中断处理函数
void USART1_IRQHandler(void);

#endif
