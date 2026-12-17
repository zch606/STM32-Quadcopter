/* HW-290B共用I2C1事务驱动：按字节数收尾，使用TIM5期限并集中处理失败。 */
#include "i2c.h"
#include "fc_time.h"

/* 80 kHz标准模式对照：14字节MPU读取理论线上时间约1.91 ms。
 * 12 ms仍是异常事务的总期限，不是正常读取耗时或Sensor任务周期。 */
#define I2C_TRANSACTION_TIMEOUT_US 12000u
#define I2C_RECOVERY_TIMEOUT_US     1000u

static volatile uint8_t s_i2c_last_diag = I2C_DIAG_NONE;

static uint8_t I2C_DeadlineReached(uint32_t start_us, uint32_t limit_us)
{
    return (uint8_t)(FC_Time_ElapsedUs(start_us, FC_Time_NowUs()) >= limit_us);
}

/* 所有事务共用起始时刻，分步等待不会重置12 ms总期限。 */
static uint8_t I2C_WaitSR1(I2C_TypeDef *i2c, uint16_t flag,
                           uint8_t timeout_diag, uint32_t start_us)
{
    uint16_t sr1;

    for (;;) {
        sr1 = i2c->SR1;
        if ((sr1 & I2C_SR1_AF) != 0u) {
            s_i2c_last_diag = I2C_DIAG_NACK;
            return I2C_ERROR;
        }
        if ((sr1 & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR)) != 0u) {
            s_i2c_last_diag = I2C_DIAG_BUS_ERROR;
            return I2C_ERROR;
        }
        if (I2C_DeadlineReached(start_us, I2C_TRANSACTION_TIMEOUT_US) != 0u) {
            s_i2c_last_diag = timeout_diag;
            return I2C_ERROR;
        }
        if ((sr1 & flag) != 0u) return I2C_OK;
    }
}

static uint8_t I2C_WaitBusFree(I2C_TypeDef *i2c, uint32_t start_us)
{
    while ((i2c->SR2 & I2C_SR2_BUSY) != 0u) {
        if (I2C_DeadlineReached(start_us, I2C_TRANSACTION_TIMEOUT_US) != 0u) {
            s_i2c_last_diag = I2C_DIAG_BUSY_WAIT;
            return I2C_ERROR;
        }
    }
    if (I2C_DeadlineReached(start_us, I2C_TRANSACTION_TIMEOUT_US) != 0u) {
        s_i2c_last_diag = I2C_DIAG_BUSY_WAIT;
        return I2C_ERROR;
    }
    return I2C_OK;
}

static uint8_t I2C_WaitStopDone(I2C_TypeDef *i2c, uint32_t start_us)
{
    while (((i2c->CR1 & I2C_CR1_STOP) != 0u) ||
           ((i2c->SR2 & I2C_SR2_BUSY) != 0u)) {
        if (I2C_DeadlineReached(start_us, I2C_TRANSACTION_TIMEOUT_US) != 0u) {
            s_i2c_last_diag = I2C_DIAG_STOP_WAIT;
            return I2C_ERROR;
        }
    }
    if (I2C_DeadlineReached(start_us, I2C_TRANSACTION_TIMEOUT_US) != 0u) {
        s_i2c_last_diag = I2C_DIAG_STOP_WAIT;
        return I2C_ERROR;
    }
    return I2C_OK;
}

/* 清ADDR必须顺序读取SR1和SR2；接收1/2字节时，ACK/POS须在调用前设置。 */
static void I2C_ClearADDR(I2C_TypeDef *i2c)
{
    volatile uint16_t status;
    status = i2c->SR1;
    status = i2c->SR2;
    (void)status;
}

void I2C1_Init(void)
{
    GPIO_InitTypeDef gpio;
    I2C_InitTypeDef config;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_OD;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;  /* 内部上拉不替代板上外部上拉验证。 */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource8, GPIO_AF_I2C1);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource9, GPIO_AF_I2C1);

    I2C_StructInit(&config);
    config.I2C_Mode = I2C_Mode_I2C;
    config.I2C_DutyCycle = I2C_DutyCycle_2;
    config.I2C_OwnAddress1 = 0u;
    config.I2C_Ack = I2C_Ack_Enable;
    config.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    /* ST ES0299 2.9.4：特定条件下88~100 kHz重复START建立时间可能不足。
     * 先降至80 kHz进行HMC对照，尚未确认异常根因；故障恢复也使用此配置。 */
    config.I2C_ClockSpeed = 80000u;
    I2C_Init(I2C1, &config);
    I2C_Cmd(I2C1, ENABLE);
}

uint8_t I2C_GetLastDiag(void)
{
    return s_i2c_last_diag;
}

/* 失败后统一发STOP并复位外设；从设备持续拉低线路时不无限重试。 */
static void I2C_Abort(I2C_TypeDef *i2c)
{
    uint32_t recovery_start_us;

    if (i2c != I2C1) return;

    if ((i2c->SR2 & I2C_SR2_MSL) != 0u) i2c->CR1 |= I2C_CR1_STOP;
    recovery_start_us = FC_Time_NowUs();
    while (((i2c->CR1 & I2C_CR1_STOP) != 0u) ||
           ((i2c->SR2 & I2C_SR2_BUSY) != 0u)) {
        if (I2C_DeadlineReached(recovery_start_us, I2C_RECOVERY_TIMEOUT_US) != 0u) {
            break;
        }
    }

    /* START/ADDR/ACK/POS/错误标志均回到初始化状态，避免污染下一笔事务。 */
    I2C_Cmd(i2c, DISABLE);
    I2C_DeInit(i2c);
    I2C1_Init();
    if ((i2c->SR2 & I2C_SR2_BUSY) != 0u) {
        s_i2c_last_diag = I2C_DIAG_RECOVERY_FAILED;
    }
}

static uint8_t I2C_Validate(I2C_TypeDef *i2c, uint8_t address,
                            uint8_t length, const uint8_t *buffer)
{
    s_i2c_last_diag = I2C_DIAG_NONE;
    if ((i2c != I2C1) || (address > 0x7Fu) ||
        (length == 0u) || (buffer == (const uint8_t *)0)) {
        s_i2c_last_diag = I2C_DIAG_INVALID_ARGUMENT;
        return I2C_ERROR;
    }
    return I2C_OK;
}

/* 支持普通START和事务内重复START，不在此函数里重置超时起点。 */
static uint8_t I2C_StartAddress(I2C_TypeDef *i2c, uint8_t address,
                                uint8_t read, uint8_t start_diag,
                                uint32_t start_us)
{
    i2c->CR1 |= I2C_CR1_START;
    if (I2C_WaitSR1(i2c, I2C_SR1_SB, start_diag, start_us) != I2C_OK) {
        return I2C_ERROR;
    }
    i2c->DR = (uint16_t)(((uint16_t)address << 1) | read);
    return I2C_OK;
}

static uint8_t I2C_Begin(I2C_TypeDef *i2c, uint8_t address,
                         uint8_t read, uint32_t start_us)
{
    if (I2C_WaitBusFree(i2c, start_us) != I2C_OK) return I2C_ERROR;
    i2c->CR1 &= (uint16_t)~I2C_CR1_POS;
    i2c->CR1 |= I2C_CR1_ACK;
    return I2C_StartAddress(i2c, address, read,
                            I2C_DIAG_START_SELECT, start_us);
}

static uint8_t I2C_EndWrite(I2C_TypeDef *i2c, uint32_t start_us)
{
    i2c->CR1 |= I2C_CR1_STOP;
    return I2C_WaitStopDone(i2c, start_us);
}

static uint8_t I2C_WritePayload(I2C_TypeDef *i2c, uint8_t byte,
                                uint8_t timeout_diag, uint32_t start_us)
{
    i2c->DR = byte;
    return I2C_WaitSR1(i2c, I2C_SR1_BTF, timeout_diag, start_us);
}

/* 单字节和双字节必须在清ADDR之前改变ACK；多字节最后3个使用BTF收尾。 */
static uint8_t I2C_ReadPayload(I2C_TypeDef *i2c, uint8_t length,
                               uint8_t *buffer, uint32_t start_us)
{
    uint8_t remaining = length;
    uint8_t index = 0u;
    uint32_t primask;

    if (I2C_WaitSR1(i2c, I2C_SR1_ADDR,
                    I2C_DIAG_ADDR_READ, start_us) != I2C_OK) return I2C_ERROR;

    if (length == 1u) {
        primask = __get_PRIMASK();
        __disable_irq();
        i2c->CR1 &= (uint16_t)~I2C_CR1_ACK;
        I2C_ClearADDR(i2c);
        i2c->CR1 |= I2C_CR1_STOP;
        __set_PRIMASK(primask);
        if (I2C_WaitSR1(i2c, I2C_SR1_RXNE,
                        I2C_DIAG_SINGLE_RX_WAIT, start_us) != I2C_OK) return I2C_ERROR;
        buffer[0] = (uint8_t)i2c->DR;
    } else if (length == 2u) {
        primask = __get_PRIMASK();
        __disable_irq();
        i2c->CR1 |= I2C_CR1_POS;
        i2c->CR1 &= (uint16_t)~I2C_CR1_ACK;
        I2C_ClearADDR(i2c);
        __set_PRIMASK(primask);
        if (I2C_WaitSR1(i2c, I2C_SR1_BTF,
                        I2C_DIAG_RX_WAIT, start_us) != I2C_OK) return I2C_ERROR;
        primask = __get_PRIMASK();
        __disable_irq();
        i2c->CR1 |= I2C_CR1_STOP;
        buffer[0] = (uint8_t)i2c->DR;
        buffer[1] = (uint8_t)i2c->DR;
        __set_PRIMASK(primask);
    } else {
        I2C_ClearADDR(i2c);
        while (remaining > 3u) {
            if (I2C_WaitSR1(i2c, I2C_SR1_RXNE,
                            I2C_DIAG_RX_WAIT, start_us) != I2C_OK) return I2C_ERROR;
            buffer[index++] = (uint8_t)i2c->DR;
            remaining--;
        }
        if (I2C_WaitSR1(i2c, I2C_SR1_BTF,
                        I2C_DIAG_RX_WAIT, start_us) != I2C_OK) return I2C_ERROR;
        primask = __get_PRIMASK();
        __disable_irq();
        i2c->CR1 &= (uint16_t)~I2C_CR1_ACK;
        buffer[index++] = (uint8_t)i2c->DR; /* N-2 */
        __set_PRIMASK(primask);
        if (I2C_WaitSR1(i2c, I2C_SR1_BTF,
                        I2C_DIAG_RX_WAIT, start_us) != I2C_OK) return I2C_ERROR;
        primask = __get_PRIMASK();
        __disable_irq();
        i2c->CR1 |= I2C_CR1_STOP;
        buffer[index++] = (uint8_t)i2c->DR; /* N-1 */
        buffer[index] = (uint8_t)i2c->DR;   /* N */
        __set_PRIMASK(primask);
    }

    if (I2C_WaitStopDone(i2c, start_us) != I2C_OK) return I2C_ERROR;
    i2c->CR1 &= (uint16_t)~I2C_CR1_POS;
    i2c->CR1 |= I2C_CR1_ACK;
    return I2C_OK;
}

uint8_t I2C_WriteByte(I2C_TypeDef *i2c, uint8_t address,
                      uint8_t reg_addr, uint8_t data)
{
    uint32_t start_us;
    if (I2C_Validate(i2c, address, 1u, &data) != I2C_OK) return I2C_ERROR;
    start_us = FC_Time_NowUs();
    if (I2C_Begin(i2c, address, 0u, start_us) != I2C_OK) goto failed;
    if (I2C_WaitSR1(i2c, I2C_SR1_ADDR,
                    I2C_DIAG_ADDR_WRITE, start_us) != I2C_OK) goto failed;
    I2C_ClearADDR(i2c);
    if (I2C_WritePayload(i2c, reg_addr,
                         I2C_DIAG_REG_TRANSMIT, start_us) != I2C_OK) goto failed;
    if (I2C_WritePayload(i2c, data,
                         I2C_DIAG_DATA_TRANSMIT, start_us) != I2C_OK) goto failed;
    if (I2C_EndWrite(i2c, start_us) != I2C_OK) goto failed;
    return I2C_OK;
failed:
    I2C_Abort(i2c);
    return I2C_ERROR;
}

uint8_t I2C_ReadBytes(I2C_TypeDef *i2c, uint8_t address,
                      uint8_t reg_addr, uint8_t length, uint8_t *buffer)
{
    uint32_t start_us;
    if (I2C_Validate(i2c, address, length, buffer) != I2C_OK) return I2C_ERROR;
    start_us = FC_Time_NowUs();
    if (I2C_Begin(i2c, address, 0u, start_us) != I2C_OK) goto failed;
    if (I2C_WaitSR1(i2c, I2C_SR1_ADDR,
                    I2C_DIAG_ADDR_WRITE, start_us) != I2C_OK) goto failed;
    I2C_ClearADDR(i2c);
    if (I2C_WritePayload(i2c, reg_addr,
                         I2C_DIAG_REG_TRANSMIT, start_us) != I2C_OK) goto failed;
    if (I2C_StartAddress(i2c, address, 1u,
                         I2C_DIAG_RESTART_SELECT, start_us) != I2C_OK) goto failed;
    if (I2C_ReadPayload(i2c, length, buffer, start_us) != I2C_OK) goto failed;
    return I2C_OK;
failed:
    I2C_Abort(i2c);
    return I2C_ERROR;
}

uint8_t I2C_ReadByte(I2C_TypeDef *i2c, uint8_t address,
                     uint8_t reg_addr, uint8_t *data)
{
    return I2C_ReadBytes(i2c, address, reg_addr, 1u, data);
}
