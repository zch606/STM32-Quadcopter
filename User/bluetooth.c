// 蓝牙串口通信模块，提供 USART1 初始化、收发与接收缓冲管理。
#include "bluetooth.h"
#include "attitude.h" /* 参数读回的上电默认值与估计器使用同一常量。 */
#include <math.h> /* 仅遥测副本的范数与显示Yaw包装。 */

extern volatile uint8_t g_os_ready;

/* ATTITUDE_WIRE_ENCODER_BEGIN：独立于USART/RTOS的有界编码，主机测试复用本段。 */
/* 明确逐字节写小端整数，不把带填充的C结构体直接发到PC。 */
static void Bluetooth_WireU32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)value; p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16); p[3] = (uint8_t)(value >> 24);
}

/* ATTITUDE_WIRE_ENCODER_END */

/* ANO_ENCODER_BEGIN：纯协议适配，主机测试直接提取本段实际实现。 */
/* 位检查兼容ARMCC5，拒绝NaN/Inf，不依赖不同C库的isfinite宏。 */
static uint8_t Bluetooth_AnoFinite(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (uint8_t)((bits & 0x7F800000u) != 0x7F800000u);
}

/* 先在double范围内舍入/检查，再转S32，避免极值浮点转整数的未定义行为。 */
static uint8_t Bluetooth_AnoScale(float value, float scale,
    int32_t low, int32_t high, int32_t *result)
{
    double rounded;
    if (Bluetooth_AnoFinite(value) == 0u) return 0u;
    rounded = (double)value * (double)scale;
    /* 完成舍入后再判界，确保恰好可表示的S16/S32端点不会被误拒绝。 */
    rounded = (rounded >= 0.0) ? floor(rounded + 0.5) : ceil(rounded - 0.5);
    if ((rounded < (double)low) || (rounded > (double)high)) return 0u;
    *result = (int32_t)rounded;
    return 1u;
}

/* 显式区分尚无来源的全零状态；正常源时间使用32位短间隔差。 */
static uint8_t Bluetooth_AnoFresh(uint32_t sequence, uint32_t stamp,
    uint32_t now_us, uint32_t limit_us)
{
    return (uint8_t)(((sequence != 0u) || (stamp != 0u)) &&
        ((uint32_t)(now_us - stamp) <= limit_us));
}

/* 姿态显示有效性：原始快照、启动校准、时间、欧拉角与四元数均须可信。 */
static uint8_t Bluetooth_AnoPoseValid(const BluetoothTelemetrySample *s,
    uint32_t now_us)
{
    float norm2 = 0.0f;
    uint8_t i;
    if ((s->attitude_valid == 0u) || (s->calibrated == 0u) ||
        !Bluetooth_AnoFresh(s->mpu_sequence, s->mpu_time_us, now_us, 50000u)) return 0u;
    for (i = 0u; i < 4u; ++i) {
        if (!Bluetooth_AnoFinite(s->q_db[i]) || (s->q_db[i] < -1.05f) ||
            (s->q_db[i] > 1.05f)) return 0u;
        norm2 += s->q_db[i] * s->q_db[i];
    }
    for (i = 0u; i < 3u; ++i)
        if (!Bluetooth_AnoFinite(s->euler_rad[i])) return 0u;
    return (uint8_t)((norm2 >= 0.9025f) && (norm2 <= 1.1025f) &&
        (fabsf(s->euler_rad[0]) <= 3.14160f) &&
        (fabsf(s->euler_rad[1]) <= 1.57080f));
}

/* 原始六轴只要求本轮完整读取和新鲜来源，不等待实测校准。
 * 01内置显示和F9校准采集共用此判断；不能因此放行SI、姿态或控制。 */
static uint8_t Bluetooth_AnoRawMpuValid(const BluetoothTelemetrySample *s,
    uint32_t now_us)
{
    return (uint8_t)((s->raw_mpu_valid != 0u) && (s->raw_mpu_sequence != 0u) &&
        Bluetooth_AnoFresh(s->raw_mpu_sequence, s->raw_mpu_time_us, now_us, 50000u));
}

/* 校准后MPU保持机身FLU；SI有效位和来源新鲜度不能用发送时刻替代。 */
static uint8_t Bluetooth_AnoMpuValid(const BluetoothTelemetrySample *s,
    uint32_t now_us)
{
    uint8_t i;
    int32_t unused;
    if ((s->mpu_valid == 0u) || (s->calibrated == 0u) || (s->raw_mpu_sequence == 0u) ||
        !Bluetooth_AnoFresh(s->raw_mpu_sequence, s->raw_mpu_time_us, now_us, 50000u)) return 0u;
    for (i = 0u; i < 3u; ++i) {
        if (!Bluetooth_AnoScale(s->accel_mps2[i], 1000.0f, -2147483647L, 2147483647L, &unused) ||
            !Bluetooth_AnoScale(s->gyro_radps[i], 57295.779513f, -2147483647L, 2147483647L, &unused)) return 0u;
    }
    return 1u;
}

/* 将有效快照编码为匿名V7小端帧。所有检查先完成，失败不写调用者缓冲。 */
uint16_t Bluetooth_EncodeAno(const BluetoothTelemetrySample *s,
    uint8_t frame_id, uint32_t now_us, uint8_t *output, uint16_t capacity)
{
    int32_t values[10];
    uint32_t age;
    float norm2, inv_norm, q[4], yaw;
    uint8_t i, count, payload, sc = 0u, ac = 0u, pose_valid, mpu_valid;
    uint16_t total, bits;
    if ((s == 0) || (output == 0)) return 0u;
    switch (frame_id) {
        case BLUETOOTH_ANO_INERTIAL: payload = 13u; count = 6u; break;
        case BLUETOOTH_ANO_MAGNETIC: payload = 14u; count = 3u; break;
        case BLUETOOTH_ANO_EULER: payload = 7u; count = 3u; break;
        case BLUETOOTH_ANO_QUATERNION: payload = 9u; count = 4u; break;
        case BLUETOOTH_ANO_STATUS: payload = 40u; count = 10u; break;
        case BLUETOOTH_ANO_BIAS: payload = 40u; count = 10u; break;
        case BLUETOOTH_ANO_RAW9: payload = 40u; count = 10u; break;
        case BLUETOOTH_ANO_SAFETY: payload = 40u; count = 10u; break;
        default: return 0u;
    }
    total = (uint16_t)(payload + 6u);
    if (capacity < total) return 0u;
    pose_valid = Bluetooth_AnoPoseValid(s, now_us);
    mpu_valid = Bluetooth_AnoMpuValid(s, now_us);
    if (frame_id == BLUETOOTH_ANO_SAFETY) {
        /* 源输入失效时也必须保留状态和原因，不能受pose_valid门控。 */
        for (i = 0u; i < 10u; i++) values[i] = s->safety[i];
    } else if (frame_id == BLUETOOTH_ANO_RAW9) {
        /* F9独立于姿态/实测校准。过期轴清零并清有效位，不以零值冒充新数据。
         * bit0 MPU新鲜，bit1 HMC新鲜，bit2加速度已标定，bit3gyro已标定。 */
        uint8_t raw_ok = Bluetooth_AnoRawMpuValid(s, now_us);
        uint8_t mag_ok = (uint8_t)(s->hmc_valid && (s->hmc_sequence != 0u) &&
            Bluetooth_AnoFresh(s->hmc_sequence, s->hmc_time_us, now_us, 250000u));
        for (i = 0u; i < 6u; i++) values[i] = raw_ok ? s->mpu_raw[i] : 0;
        for (i = 0u; i < 3u; i++) values[6u + i] = mag_ok ? s->hmc_raw[i] : 0;
        values[9] = raw_ok | (mag_ok << 1) | ((s->accel_calibrated != 0u) << 2) |
            ((s->gyro_calibrated != 0u) << 3);
    } else if ((frame_id == BLUETOOTH_ANO_EULER) || (frame_id == BLUETOOTH_ANO_QUATERNION)) {
        if (pose_valid == 0u) return 0u;
        if (frame_id == BLUETOOTH_ANO_EULER) {
            yaw = fmodf(s->euler_rad[2], 6.283185307f);
            if (yaw > 3.141592654f) yaw -= 6.283185307f;
            if (yaw < -3.141592654f) yaw += 6.283185307f;
            for (i = 0u; i < 3u; ++i)
                if (!Bluetooth_AnoScale((i == 2u) ? yaw : s->euler_rad[i],
                    5729.5779513f, -32768L, 32767L, &values[i])) return 0u;
        } else {
            /* 与估计器/控制器共用D系，只归一化发送副本，不再旋转参考。 */
            norm2 = 0.0f;
            for (i = 0u; i < 4u; ++i) norm2 += s->q_db[i] * s->q_db[i];
            inv_norm = 1.0f / sqrtf(norm2);
            for (i = 0u; i < 4u; ++i) q[i] = s->q_db[i];
            for (i = 0u; i < 4u; ++i)
                if (!Bluetooth_AnoScale(q[i] * inv_norm, 10000.0f,
                    -32768L, 32767L, &values[i])) return 0u;
        }
    } else if (frame_id == BLUETOOTH_ANO_MAGNETIC) {
        /* 显示不依赖MPU校准/姿态有效，但不重发过期的磁场来源。
         * 显示校准后无量纲磁场×1000，来源为正常完整读取。 */
        if ((s->mag_display_available == 0u) || !Bluetooth_AnoFresh(
            s->mag_display_sequence, s->mag_display_time_us, now_us, 250000u)) return 0u;
        if (!s->mag_display_valid) return 0u;
        for (i = 0u; i < 3u; i++)
            if (!Bluetooth_AnoScale(s->mag_calibrated[i],1000.0f,-32768L,32767L,&values[i])) return 0u;
    } else if (frame_id == BLUETOOTH_ANO_INERTIAL) {
        if (mpu_valid == 0u) return 0u;
        /* 内置FC通道：ACC单位cm/s²，GYR单位0.1°/s。 */
        for (i=0u;i<3u;i++) {
            if (!Bluetooth_AnoScale(s->accel_mps2[i],100.0f,-32768L,32767L,&values[i]) ||
                !Bluetooth_AnoScale(s->gyro_radps[i],572.95779513f,-32768L,32767L,&values[i+3u])) return 0u;
        }
    } else if (frame_id == BLUETOOTH_ANO_BIAS) {
        for (i = 0u; i < 10u; i++) values[i] = s->bias[i];
        /* F4须属于本轮姿态来源；过期后保留开关/估计用于诊断，但清本轮状态。 */
        if ((pose_valid == 0u) || ((uint32_t)s->bias[0] != s->mpu_sequence)) {
            values[2] = 0;
            for (i = 7u; i < 10u; i++) values[i] = 0;
        }
    } else {
        memset(values, 0, sizeof(values));
        for (i = 0u; i < 4u; ++i)
            (void)Bluetooth_AnoScale(s->q_db[i], 1000000.0f,
                -2147483647L, 2147483647L, &values[i]);
        values[4] = pose_valid; values[5] = mpu_valid;
        values[6] = (s->calibrated != 0u) ? 1L : 0L;
        values[7] = (s->hmc_valid != 0u) && Bluetooth_AnoFresh(
            s->hmc_sequence, s->hmc_time_us, now_us, 250000u);
        /* F2第8项：bit0磁场新鲜，bit1本轮姿态实际使用磁场。 */
        if (pose_valid && (s->attitude_flags & 0x20u)) values[7] |= 2;
        if (s->attitude_dt_s >= 0.0f)
            (void)Bluetooth_AnoScale(s->attitude_dt_s, 1000000.0f,
                0L, 2147483647L, &values[8]);
        age = (uint32_t)(now_us - s->mpu_time_us);
        values[9] = ((s->mpu_sequence == 0u) && (s->mpu_time_us == 0u)) ? -1L :
            (int32_t)((age > 2147483647u) ? 2147483647u : age);
    }
    memset(output, 0, total);
    output[0] = 0xAAu; output[1] = 0xFFu;
    output[2] = frame_id; output[3] = payload;
    /* 02布局：MAG三个S16、ALT_BAR S32、TMP S16、BAR_STA/MAG_STA。
     * 本轮只显示地磁，气压/温度字段零占位且BAR_STA=0，不能当成实测。 */
    if (frame_id == BLUETOOTH_ANO_MAGNETIC) output[17] = s->mag_display_valid ? 1u : 0u;
    for (i = 0u; i < count; ++i) {
        if (frame_id < 0xF0u) {
            bits = (uint16_t)values[i];
            output[4u + 2u*i] = (uint8_t)bits;
            output[5u + 2u*i] = (uint8_t)(bits >> 8);
        } else Bluetooth_WireU32(output + 4u + 4u*i, (uint32_t)values[i]);
    }
    /* 只有03/04使用融合状态候选映射1=有效，需上位机实测。
     * 01末尾为SHOCK_STA，尚未实现震动检测，保持memset置0的占位值。 */
    if ((frame_id == BLUETOOTH_ANO_EULER) ||
        (frame_id == BLUETOOTH_ANO_QUATERNION)) output[3u + payload] = 1u;
    for (i = 0u; i < total - 2u; ++i) {
        sc = (uint8_t)(sc + output[i]);
        ac = (uint8_t)(ac + sc);
    }
    output[total - 2u] = sc; output[total - 1u] = ac;
    return total;
}
/* ANO_ENCODER_END */

// 蓝牙接收环形缓冲区
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;
static uint8_t  bluetooth_rx_buf_internal[BLUETOOTH_RX_BUFFER_SIZE];

/* ISR 锁存接收故障，蓝牙任务丢弃残帧后恢复。 */
static volatile uint8_t s_rx_faults;
static volatile uint32_t s_rx_fault_count;

void USART1_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    
    // 1. 使能GPIOB和USART1时钟
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
    
    // 2. 配置PB6(USART_TX)和PB7(USART_RX)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    
    // 3. 引脚复用配置
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_USART1);
    
	USART_Cmd(USART1, DISABLE);
    // 4. USART配置
    USART_InitStructure.USART_BaudRate = BLUETOOTH_UART_BAUD;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);
    
    // 6. 使能接收中断（TXE在发送时按需使能，避免空缓冲区触发中断风暴）
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART1, USART_IT_ERR, ENABLE);

    // 7. 配置NVIC
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    // 8. 使能USART
    USART_Cmd(USART1, ENABLE);
}

// 阻塞轮询发送单字节；只能由低优先级蓝牙任务调用，不能阻塞电机任务。
void Bluetooth_SendByte(uint8_t data) {
    // 直接轮询发送，绕开发送缓冲区和 TXE 中断，先把链路问题隔离出来
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {
    }
    USART_SendData(USART1, data);
}

// 阻塞发送字符串；任何波特率下都必须与电机停止检查解耦。
void Bluetooth_SendString(char* str)
{
    while(*str) {
        Bluetooth_SendByte(*str++);
    }
}

// 极快整数转字符串（替代 snprintf）
void Int2Str(int32_t num, char *str, uint8_t *len)
{
    char buf[12];
    uint8_t i = 0, j;
    uint8_t neg = 0;

    if (num < 0) { neg = 1; num = -num; }
    if (num == 0) buf[i++] = '0';
    while (num) { buf[i++] = (num % 10) + '0'; num /= 10; }
    if (neg) buf[i++] = '-';

    for (j = 0; j < i; j++) str[j] = buf[i - j - 1];
    str[i] = 0;
    if (len != (uint8_t *)0) {
        *len = i;
    }
}

// 蓝牙模块初始化
void Bluetooth_Init(void)
{
    // 配置USART1
    USART1_Init();
    
}

/* ISR接收核心：只入队/记录故障；错误和溢出后拒绝残帧。 */
static void Bluetooth_ReceiveFromIsr(uint8_t data, uint8_t uart_error)
{
    uint16_t next;
    /* 故障后暂停入队，由BT清空故障前的半帧再恢复。 */
    if (s_rx_faults != 0u) return;
    if (uart_error != 0u) {
        s_rx_faults = BLUETOOTH_RX_FAULT_UART;
        s_rx_fault_count++;
        return;
    }
    next = (uint16_t)((rx_head + 1u) % BLUETOOTH_RX_BUFFER_SIZE);
    if (next == rx_tail) {
        s_rx_faults = BLUETOOTH_RX_FAULT_OVERFLOW;
        s_rx_fault_count++;
        return;
    }
    bluetooth_rx_buf_internal[rx_head] = data;
    rx_head = next;
}

/* 按SR后DR顺序清除RXNE/ORE/FE/NE；ISR不解析命令、不写PWM、不喂狗。 */
void USART1_IRQHandler(void)
{
    uint32_t status;
    uint8_t data;
    const uint8_t os_ready = g_os_ready;
#if OS_CRITICAL_METHOD == 3u
    OS_CPU_SR cpu_sr;
#endif
    if (os_ready != 0u) {
        OS_ENTER_CRITICAL();
        OSIntEnter();
        OS_EXIT_CRITICAL();
    }
    status = USART1->SR;
    if ((status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE |
                   USART_SR_NE | USART_SR_PE)) != 0u) {
        data = (uint8_t)USART1->DR;
        Bluetooth_ReceiveFromIsr(data, (uint8_t)((status &
            (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0u));
    }
    
    if (os_ready != 0u) {
        OSIntExit();
    }
}

//------------ 蓝牙接收环形缓冲区读取接口 ------------//

// 从接收缓冲区读取一个字节（返回0表示无数据）
uint8_t Bluetooth_ReadByte(uint8_t *data) {
    if (data == 0) return 0u;
    if (rx_head == rx_tail) return 0;  // 缓冲区空
    *data = bluetooth_rx_buf_internal[rx_tail];
    rx_tail = (rx_tail + 1) % BLUETOOTH_RX_BUFFER_SIZE;
    return 1;
}

/* ANO_PARAMETER_CORE_BEGIN：有界收包与单参数交接，均在既有任务中运行。 */
typedef struct {
    uint8_t bytes[12], used;
    uint32_t first_us;
} BluetoothAnoParser;
typedef struct {
    uint8_t id, sc, ac, text;
    uint16_t parameter, count;
    int32_t value;
    uint32_t ctrl_gain[4]; /* 完整四参文本，二进制β载荷不变。 */
} BluetoothAnoRequest;
static BluetoothAnoParser s_ano_parser;
/* 二进制参数帧与 CTRL 文本共用队列。无效文本在换行或空闲后清除。 */
enum { ANO_IDLE, ANO_BINARY, ANO_DISCARD, ANO_CTRL };
static struct {
    uint8_t mode;
    uint32_t last_us;
    char ctrl_line[128];
    uint8_t ctrl_length;
} s_ano_input;
/* 0空闲、1待Sensor取走、2正在采用、3已采用待应答；只允许一笔在途写。
 * active为已采用值；不能用pending冒充实际值。短临界区保护跨任务交接。 */
typedef struct {
    uint8_t state, sc, ac;
    int32_t pending, active;
} BluetoothAnoParameter;
static BluetoothAnoParameter s_ano_beta = {0u, 0u, 0u, 0,
    (int32_t)(ATTITUDE_DEFAULT_BETA * BLUETOOTH_ANO_BETA_SCALE + 0.5f)};
static BluetoothAnoParameter s_ano_bias;
static uint16_t s_ano_read_next, s_ano_read_left;

/* CTRL_BT_BEGIN：整组邮箱与有界遥测队列，仅Motor消费参数。 */
static BluetoothCtrlCommand s_ctrl_command;
static uint8_t s_ctrl_pending, s_ctrl_head, s_ctrl_tail;
static int32_t s_ctrl_records[16][20];
static uint8_t s_ctrl_dropped;
/* 单槽采用最新完整请求，绝不合并两条命令的字段。 */
uint8_t Bluetooth_CtrlTakeCommand(BluetoothCtrlCommand *command)
{
    uint8_t found;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    if (!command) return 0;
    OS_ENTER_CRITICAL(); found=s_ctrl_pending;
    if (found) { *command=s_ctrl_command; s_ctrl_pending=0; }
    OS_EXIT_CRITICAL(); return found;
}
/* 队满丢整组并标记状态bit3，不阻塞控制，不拆散F6/F7。 */
void Bluetooth_CtrlPublish(const int32_t record[20])
{
    uint8_t next;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    OS_ENTER_CRITICAL(); next=(uint8_t)((s_ctrl_head+1u)%16u);
    if (next==s_ctrl_tail) s_ctrl_dropped=1;
    else {
        memcpy(s_ctrl_records[s_ctrl_head],record,sizeof(s_ctrl_records[0]));
        if (s_ctrl_dropped) s_ctrl_records[s_ctrl_head][19] |= 8;
        s_ctrl_head=next;
    }
    OS_EXIT_CRITICAL();
}
/* F6/F7固定十个S32，独立完整匿名帧，普通β显示仍保持原格式。 */
static void Bluetooth_CtrlSend(uint8_t id, const int32_t data[10])
{
    uint8_t frame[46], i, j, sc = 0u, ac = 0u;
    uint32_t bits;
    frame[0] = 0xAAu; frame[1] = 0xFFu; frame[2] = id; frame[3] = 40u;
    for (i = 0u; i < 10u; i++) {
        bits = (uint32_t)data[i];
        for (j = 0u; j < 4u; j++) frame[4u + i*4u + j] = (uint8_t)(bits >> (j*8u));
    }
    for (i = 0u; i < 44u; i++) { sc = (uint8_t)(sc+frame[i]); ac = (uint8_t)(ac+sc); }
    frame[44] = sc; frame[45] = ac;
    for (i = 0u; i < 46u; i++) Bluetooth_SendByte(frame[i]);
}

/* BT每轮最多发送一个完整F6/F7对，区外发送，不改变β遥测。 */
void Bluetooth_CtrlTransmit(void)
{
    int32_t data[20]; uint8_t available;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    OS_ENTER_CRITICAL(); available=(uint8_t)(s_ctrl_head!=s_ctrl_tail);
    if (available) {
        memcpy(data,s_ctrl_records[s_ctrl_tail],sizeof(data));
        s_ctrl_tail=(uint8_t)((s_ctrl_tail+1u)%16u);
    }
    OS_EXIT_CRITICAL();
    if (available) { Bluetooth_CtrlSend(0xF6u,data); Bluetooth_CtrlSend(0xF7u,data+10); }
}
/* CTRL_BT_END */

/* 发送小端参数或ACK；所有调用者都是BT任务，帧之间不会插入其他TX。 */
static void Bluetooth_AnoParameterSend(uint8_t id, const uint8_t *data, uint8_t length)
{
    uint8_t frame[12], i, sc = 0u, ac = 0u;
    frame[0] = 0xAAu;
    frame[1] = (id == 0x00u) ? 0xFFu : 0xAFu; /* 手册：ACK广播，参数返回发上位机。 */
    frame[2] = id; frame[3] = length;
    memcpy(frame + 4u, data, length);
    for (i = 0u; i < (uint8_t)(length + 4u); i++) {
        sc = (uint8_t)(sc + frame[i]); ac = (uint8_t)(ac + sc);
    }
    frame[4u + length] = sc; frame[5u + length] = ac;
    for (i = 0u; i < (uint8_t)(length + 6u); i++) Bluetooth_SendByte(frame[i]);
}

/* E2读取返回：未知参数为INT32_MIN，上位机可将其标为禁用。 */
static void Bluetooth_AnoParameterValue(uint16_t parameter, int32_t value)
{
    uint8_t data[6], i;
    uint32_t bits = (uint32_t)value;
    data[0] = (uint8_t)parameter; data[1] = (uint8_t)(parameter >> 8);
    for (i = 0u; i < 4u; i++) data[2u + i] = (uint8_t)(bits >> (8u * i));
    Bluetooth_AnoParameterSend(0xE2u, data, 6u);
}

/* 12字节滑动窗口查找完整合法帧，损坏帧不依赖换行或声称的长度恢复。
 * 一个候选窗口最多保留100ms；CRC失败仍可从后续AA重新同步。 */
static uint8_t Bluetooth_AnoParseByte(uint8_t byte, uint32_t now,
    BluetoothAnoRequest *request)
{
    uint8_t i, j, length, sc, ac, *frame;
    uint32_t bits;
    if ((s_ano_parser.used != 0u) &&
        ((uint32_t)(now - s_ano_parser.first_us) >= 100000u)) s_ano_parser.used = 0u;
    if (s_ano_parser.used == sizeof(s_ano_parser.bytes)) {
        memmove(s_ano_parser.bytes, s_ano_parser.bytes + 1u, 11u);
        s_ano_parser.used--;
    }
    if (s_ano_parser.used == 0u) s_ano_parser.first_us = now;
    s_ano_parser.bytes[s_ano_parser.used++] = byte;
    for (i = 0u; i + 6u <= s_ano_parser.used; i++) {
        frame = s_ano_parser.bytes + i;
        if ((frame[0] != 0xAAu) || ((frame[1] != 0x05u) && (frame[1] != 0xFFu))) continue;
        length = frame[3];
        if (!(((frame[2] == 0xE1u) && ((length == 2u) || (length == 4u))) ||
              ((frame[2] == 0xE2u) && (length == 6u)))) continue;
        if ((uint16_t)i + length + 6u != s_ano_parser.used) continue;
        sc = 0u; ac = 0u;
        for (j = 0u; j < length + 4u; j++) {
            sc = (uint8_t)(sc + frame[j]); ac = (uint8_t)(ac + sc);
        }
        if ((frame[4u + length] != sc) || (frame[5u + length] != ac)) continue;
        request->id = frame[2]; request->sc = sc; request->ac = ac; request->text = 0u;
        request->parameter = (uint16_t)(frame[4] | ((uint16_t)frame[5] << 8));
        request->count = 1u; request->value = 0;
        if (request->id == 0xE2u) {
            bits = (uint32_t)frame[6] | ((uint32_t)frame[7] << 8) |
                ((uint32_t)frame[8] << 16) | ((uint32_t)frame[9] << 24);
            /* 避免超出INT32_MAX的无符号到有符号转换依赖实现。 */
            request->value = (bits <= 0x7FFFFFFFu) ? (int32_t)bits :
                (-1 - (int32_t)(0xFFFFFFFFu - bits));
        } else if (length == 4u) {
            request->count = (uint16_t)(frame[6] | ((uint16_t)frame[7] << 8));
        }
        s_ano_parser.used = 0u;
        return 1u;
    }
    return 0u;
}

/* CTRL_PARSE_BEGIN：固定四参，Yaw无AP外环，AP只允许0占位。
 * 内环各限0～10；不接受符号/指数/省略/尾随字符。 */
static uint8_t Bluetooth_CtrlParse(const char *text, uint32_t gain[4])
{
    static const char *keys[4]={"CTRL YAW AP="," KP="," KI="," KD="};
    uint8_t i, digits; uint32_t whole, fraction, scale, max;
    for (i=0;i<4;i++) {
        if (strncmp(text,keys[i],strlen(keys[i]))!=0) return 0;
        text+=strlen(keys[i]); whole=0; fraction=0; scale=1000000u; digits=0;
        max=(i==0)?0u:10u;
        while (*text>='0' && *text<='9') {
            whole=whole*10u+(uint32_t)(*text++-'0'); digits=1;
            if (whole>max) return 0;
        }
        if (!digits) return 0;
        if (*text=='.') {
            text++; digits=0;
            while (*text>='0' && *text<='9') {
                if (scale==1u) return 0;
                scale/=10u; fraction+=(uint32_t)(*text++-'0')*scale; digits=1;
            }
            if (!digits) return 0;
        }
        gain[i]=whole*1000000u+fraction;
        if (gain[i]>max*1000000u) return 0;
    }
    return (uint8_t)(*text=='\0');
}
/* CTRL_PARSE_END */

/* 只把完整的 CTRL 文本提交给参数邮箱。 */
static uint8_t Bluetooth_AnoTextFinish(BluetoothAnoRequest *request)
{
    if (s_ano_input.mode == ANO_CTRL) {
        s_ano_input.ctrl_line[s_ano_input.ctrl_length]='\0';
        memset(request->ctrl_gain,0,sizeof(request->ctrl_gain));
        request->value=Bluetooth_CtrlParse(s_ano_input.ctrl_line,request->ctrl_gain);
        s_ano_input.mode=ANO_IDLE;
        request->id=0xE2u; request->parameter=0u; request->count=1u;
        request->text=1u; request->sc=request->ac=0u;
        return 1u;
    }
    s_ano_input.mode = ANO_IDLE;
    return 0u;
}

/* 二进制输入只交给匿名协议校验器。 */
static uint8_t Bluetooth_AnoInputByte(uint8_t byte, uint32_t now,
    BluetoothAnoRequest *request)
{
    if ((s_ano_input.mode == ANO_BINARY) &&
        ((uint32_t)(now - s_ano_input.last_us) >= 200000u)) {
        s_ano_input.mode = ANO_IDLE; s_ano_parser.used = 0u;
    }
    s_ano_input.last_us = now;
    if (byte == 0xAAu) {
        s_ano_input.mode = ANO_BINARY; /* 半条文本不执行，等待二进制帧完整校验。 */
    }
    if (s_ano_input.mode == ANO_BINARY) {
        if (Bluetooth_AnoParseByte(byte, now, request) == 0u) return 0u;
        s_ano_input.mode = ANO_IDLE;
        return 1u;
    }
    if ((byte == '\r') || (byte == '\n')) return Bluetooth_AnoTextFinish(request);
    if ((s_ano_input.mode == ANO_IDLE) && (byte == 'C')) {
        s_ano_input.mode = ANO_CTRL; s_ano_input.ctrl_length = 0u;
    }
    if (s_ano_input.mode == ANO_CTRL) {
        if (s_ano_input.ctrl_length >= sizeof(s_ano_input.ctrl_line) - 1u)
            s_ano_input.mode = ANO_DISCARD;
        else s_ano_input.ctrl_line[s_ano_input.ctrl_length++] = (char)byte;
        return 0u;
    }
    s_ano_input.mode = ANO_DISCARD;
    return 0u;
}

/* 队列已空且超过 200 ms 未接收字节，结束本次输入。 */
static uint8_t Bluetooth_AnoInputIdle(uint32_t now, BluetoothAnoRequest *request)
{
    if ((s_ano_input.mode == ANO_IDLE) ||
        ((uint32_t)(now - s_ano_input.last_us) < 200000u)) return 0u;
    s_ano_parser.used = 0u;
    return Bluetooth_AnoTextFinish(request);
}

/* Sensor独占估计器：仅取整型待采用值，返回后区外更新beta。 */
uint8_t Bluetooth_AnoTakeBeta(int32_t *scaled_beta)
{
    uint8_t found = 0u;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    if (scaled_beta == 0) return 0u;
    OS_ENTER_CRITICAL();
    if (s_ano_beta.state == 1u) {
        *scaled_beta = s_ano_beta.pending;
        s_ano_beta.state = 2u; found = 1u;
    }
    OS_EXIT_CRITICAL();
    return found;
}

/* Sensor已完成赋值后再公布实际β；旧四元数、样本号和时间均不动。 */
void Bluetooth_AnoBetaApplied(int32_t scaled_beta)
{
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    OS_ENTER_CRITICAL();
    if ((s_ano_beta.state == 2u) && (scaled_beta == s_ano_beta.pending)) {
        s_ano_beta.active = scaled_beta; s_ano_beta.state = 3u;
    }
    OS_EXIT_CRITICAL();
}

/* 零偏补偿开关单独交接，Sensor 采用后才确认。 */
uint8_t Bluetooth_AnoTakeBiasComp(int32_t *enabled)
{
    uint8_t found = 0u;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    if (enabled == 0) return 0u;
    OS_ENTER_CRITICAL();
    if (s_ano_bias.state == 1u) {
        *enabled = s_ano_bias.pending; s_ano_bias.state = 2u; found = 1u;
    }
    OS_EXIT_CRITICAL();
    return found;
}

void Bluetooth_AnoBiasCompApplied(int32_t enabled)
{
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    OS_ENTER_CRITICAL();
    if ((s_ano_bias.state == 2u) && (s_ano_bias.pending == enabled)) {
        s_ano_bias.active = enabled; s_ano_bias.state = 3u;
    }
    OS_EXIT_CRITICAL();
}

/* 每次BT唤醒最多32字节/一条请求；ACK及一次实际值回读最多21字节。
 * 未确认写不覆盖；调用方等待应答后再写。ISR不解析、不发送、不碰估计器。 */
void Bluetooth_AnoParameterPoll(uint32_t now_us)
{
    BluetoothAnoRequest request;
    uint8_t i, byte, received, ack = 0u, ack_data[3];
    int32_t active;
    uint16_t ack_parameter = BLUETOOTH_ANO_BETA_ID;
    BluetoothAnoParameter *parameter;
#if OS_CRITICAL_METHOD == 3
    OS_CPU_SR cpu_sr = 0;
#endif
    OS_ENTER_CRITICAL();
    active = s_ano_beta.active;
    if (s_ano_beta.state == 3u) {
        ack_data[0] = 0xE2u; ack_data[1] = s_ano_beta.sc; ack_data[2] = s_ano_beta.ac;
        s_ano_beta.state = 0u; ack = 1u;
    } else if (s_ano_bias.state == 3u) {
        ack_data[0] = 0xE2u; ack_data[1] = s_ano_bias.sc; ack_data[2] = s_ano_bias.ac;
        s_ano_bias.state = 0u; ack = 1u;
        ack_parameter = BLUETOOTH_ANO_BIAS_ID; active = s_ano_bias.active;
    }
    OS_EXIT_CRITICAL();
    if (ack != 0u) {
        Bluetooth_AnoParameterSend(0x00u, ack_data, 3u);
        Bluetooth_AnoParameterValue(ack_parameter, active);
        return;
    }
    for (i = 0u; i < 32u; i++) {
        OS_ENTER_CRITICAL();
        if (s_rx_faults != 0u) {
            rx_tail = rx_head; s_rx_faults = 0u; s_ano_parser.used = 0u;
            memset(&s_ano_input, 0, sizeof(s_ano_input));
            received = 0u;
        } else received = Bluetooth_ReadByte(&byte);
        OS_EXIT_CRITICAL();
        if (received == 0u) {
            if (Bluetooth_AnoInputIdle(now_us, &request) == 0u) break;
        } else if (Bluetooth_AnoInputByte(byte, now_us, &request) == 0u) continue;
        if (request.text != 0u) {
            OS_ENTER_CRITICAL();
            memcpy(s_ctrl_command.gain,request.ctrl_gain,sizeof(request.ctrl_gain));
            s_ctrl_command.valid=(uint8_t)request.value;
            s_ctrl_command.received_us=now_us; s_ctrl_pending=1u;
            OS_EXIT_CRITICAL();
        } else if (request.id == 0xE1u) {
            /* 不让畸形批量请求造成无界回复；完整参数表可分批读取。 */
            if ((request.count != 0u) && (request.count <= 256u) &&
                ((uint32_t)request.parameter + request.count <= 65536u)) {
                s_ano_read_next = request.parameter; s_ano_read_left = request.count;
            }
        } else if (((request.parameter == BLUETOOTH_ANO_BETA_ID) ||
                    (request.parameter == BLUETOOTH_ANO_BIAS_ID)) &&
                   (request.value >= 0) && (request.value <=
                    ((request.parameter == BLUETOOTH_ANO_BETA_ID) ? (int32_t)BLUETOOTH_ANO_BETA_MAX :
                    1))) {
            parameter = (request.parameter == BLUETOOTH_ANO_BETA_ID) ? &s_ano_beta : &s_ano_bias;
            OS_ENTER_CRITICAL();
            if (parameter->state == 0u) {
                parameter->pending = request.value;
                parameter->sc = request.sc; parameter->ac = request.ac;
                parameter->state = 1u;
            }
            OS_EXIT_CRITICAL();
        } else {
            Bluetooth_AnoParameterValue(request.parameter,
                (request.parameter == BLUETOOTH_ANO_BETA_ID) ? active :
                ((request.parameter == BLUETOOTH_ANO_BIAS_ID) ? s_ano_bias.active : INT32_MIN));
        }
        break;
    }
    if (s_ano_read_left != 0u) {
        Bluetooth_AnoParameterValue(s_ano_read_next,
            (s_ano_read_next == BLUETOOTH_ANO_BETA_ID) ? active :
            ((s_ano_read_next == BLUETOOTH_ANO_BIAS_ID) ? s_ano_bias.active : INT32_MIN));
        s_ano_read_next++; s_ano_read_left--;
    }
}
/* ANO_PARAMETER_CORE_END */

/* 故障记录读取累计的串口错误及溢出次数。 */
uint32_t Bluetooth_GetRxFaultCount(void)
{
    return s_rx_fault_count;
}
