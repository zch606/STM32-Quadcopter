/* HW-290B九轴采集：MPU6050与HMC5883L；BMP180本轮不接入。 */
#ifndef HW290B_H
#define HW290B_H
#include "stm32f4xx.h"
#include "stm32f4xx_conf.h"
#include "i2c.h"
#include "sensor_process.h"
#define MPU6050_ADDR 0x68u
#define HMC5883L_ADDR 0x1Eu
// 统一的传感器读取状态：0=失败，1=成功，2=忙/无效
typedef enum {
    HW290B_READ_FAIL = 0u,
    HW290B_READ_OK   = 1u,
    HW290B_READ_WAIT = 2u
} HW290B_ReadStatus;

// 传感器数据结构体（外部需要定义变量存储数据，必须声明）
// MPU6050数据（加速度、陀螺仪）
typedef SensorMpuRaw HW290B_MPU6050_Data;

// HMC5883L数据（磁场）
typedef struct {
    int16_t hx, hy, hz;       // 原始磁场
    float hx_g, hy_g, hz_g;   // 磁场（高斯G）
} HW290B_HMC5883L_Data;

/* HMC专用原因，不改变MPU使用的通用读取状态。 */
typedef enum {
    HMC_DIAG_OK = 0u,
    HMC_DIAG_INTERVAL,       /* 距上次尝试不足70 ms，正常等待。 */
    HMC_DIAG_NOT_READY,      /* RDY为0，正常等待。 */
    HMC_DIAG_LOCK_RECOVERED, /* 已完整读六字节解除锁定，该组丢弃。 */
    HMC_DIAG_I2C_FAIL,
    HMC_DIAG_OVERFLOW,       /* 任一轴为手册规定的-4096。 */
    HMC_DIAG_RANGE,
    HMC_DIAG_NOT_VERIFIED,
    HMC_DIAG_ARGUMENT,
    HMC_DIAG_ID_MISMATCH,
    HMC_DIAG_CONFIG_MISMATCH,
    HMC_DIAG_GAIN_SETTLING,  /* 初始化改增益后首个RDY完整样本丢弃，正常WAIT。 */
} HW290B_HmcReason;
typedef struct {
    uint8_t id[3];          /* 实际身份寄存器，期望H43。 */
    uint8_t config[3];      /* 实际CRA/CRB/MODE回读值。 */
    uint8_t verified;
    uint8_t status;         /* 最近一次实际读取的状态寄存器。 */
    uint8_t i2c_diag;       /* 本次HMC通信失败原因，供任务快照保留。 */
    HW290B_HmcReason reason;
    uint32_t fail_count;     /* 累计失败，避免低频蓝牙漏看短暂故障。 */
    uint32_t overflow_count; /* 累计-4096溢出样本。 */
    uint32_t lock_count;     /* 累计完整读取解锁次数。 */
    /* 最近一次完整读回但被拒绝的样本；成功/WAIT/I2C失败均不覆盖。
     * 仅供定位溢出/越界，绝不能作为有效磁场参加校准或姿态解算。 */
    uint32_t bad_sequence;   /* 每次拒绝+1，跳过0；0表示尚无此类记录。 */
    uint32_t bad_time_us;    /* TIM5记录时间，不是芯片内部采样时间。 */
    HW290B_HmcReason bad_reason;
    uint8_t bad_status;      /* 该帧读出前的状态寄存器。 */
    uint8_t bad_bytes[6];    /* 寄存器原顺序：X高/低、Z高/低、Y高/低。 */
    int16_t bad_axes[3];     /* 解析后的X/Y/Z，原始计数。 */
} HW290B_HmcDiagnostic;

#define HMC_READ_INTERVAL_US 70000u
#define HMC_GAIN_CONFIG 0xA0u /* ±4.7 G，与下面计数比例配套。 */
#define HMC_COUNTS_PER_GAUSS 390.0f
#define HMC_SAMPLE_MAX_AGE_US 250000u
/* HW290B_TYPES_END：主机测试提取到此，不包含器件头文件。 */
uint8_t HW290B_Init(void);
HW290B_ReadStatus HW290B_ReadMPU6050(HW290B_MPU6050_Data *data);
HW290B_ReadStatus HW290B_ReadHMC5883L(HW290B_HMC5883L_Data *data);
void HW290B_GetHmcDiagnostic(HW290B_HmcDiagnostic *diagnostic);
#endif
