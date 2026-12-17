/* HW-290B共用I2C1事务接口；所有操作在任务上下文同步执行。 */
#ifndef __I2C_H
#define __I2C_H

#include "stm32f4xx.h"  // 依赖STM32核心库（提供I2C/GPIO寄存器定义）
#include "stm32f4xx_conf.h"

// 错误码定义：外部调用时可判断操作结果
#define I2C_OK     0  // 操作成功
#define I2C_ERROR  1  // 操作失败；用I2C_GetLastDiag()查询原因
#define I2C_BUSY   2  // 历史保留值，当前同步接口不会返回

// 诊断码：记录 I2C 失败发生在哪一步，便于分段排查
#define I2C_DIAG_NONE              0u
#define I2C_DIAG_BUSY_WAIT         1u
#define I2C_DIAG_START_SELECT      2u
#define I2C_DIAG_ADDR_WRITE        3u
#define I2C_DIAG_REG_TRANSMIT      4u
#define I2C_DIAG_DATA_TRANSMIT     5u
#define I2C_DIAG_RESTART_SELECT    6u
#define I2C_DIAG_ADDR_READ         7u
#define I2C_DIAG_RX_WAIT           8u
#define I2C_DIAG_SINGLE_RX_WAIT    9u
#define I2C_DIAG_STOP_WAIT         10u
#define I2C_DIAG_NACK              11u
#define I2C_DIAG_BUS_ERROR         12u
#define I2C_DIAG_RECOVERY_FAILED   13u
#define I2C_DIAG_INVALID_ARGUMENT  14u

/**
 * @brief  初始化I2C1
 * @param  无
 * @retval 无
 */
void I2C1_Init(void);

/**
 * @brief  获取最近一次 I2C 失败的诊断码
 * @retval I2C_DIAG_* 之一
 */
uint8_t I2C_GetLastDiag(void);

/**
 * @brief  I2C写一个字节到从机寄存器
 * @param  I2Cx: I2C外设（如I2C1）
 * @param  slaveAddr: 从机地址（7位，如MPU6050的0x68）
 * @param  regAddr: 从机寄存器地址（如MPU6050的0x6B）
 * @param  data: 要写入的数据
 * @retval I2C_OK/I2C_ERROR
 */
uint8_t I2C_WriteByte(I2C_TypeDef* I2Cx, uint8_t slaveAddr, uint8_t regAddr, uint8_t data);

/**
 * @brief  I2C从从机寄存器读一个字节
 * @param  I2Cx: I2C外设（如I2C1）
 * @param  slaveAddr: 从机地址（7位）
 * @param  regAddr: 从机寄存器地址
 * @param  data: 存储读取数据的指针（外部需提前定义变量）
 * @retval I2C_OK/I2C_ERROR
 */
uint8_t I2C_ReadByte(I2C_TypeDef* I2Cx, uint8_t slaveAddr, uint8_t regAddr, uint8_t* data);

/**
 * @brief  I2C从从机寄存器连续读多个字节
 * @param  I2Cx: I2C外设（如I2C1）
 * @param  slaveAddr: 从机地址（7位）
 * @param  regAddr: 从机寄存器地址（读取起始地址）
 * @param  len: 要读取的字节数
 * @param  buf: 存储读取数据的缓冲区（外部需提前定义数组）
 * @retval I2C_OK/I2C_ERROR
 */
uint8_t I2C_ReadBytes(I2C_TypeDef* I2Cx, uint8_t slaveAddr, uint8_t regAddr, uint8_t len, uint8_t* buf);

#endif  // __I2C_H
