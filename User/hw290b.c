/* HW-290B唯一传感器驱动：完整MPU六轴、HMC三轴采集及必要诊断。 */
#include "hw290b.h"
#include "SEGGER_RTT.h"
#include "fc_time.h"
static uint8_t s_mpu_config_verified;
static HW290B_HmcDiagnostic s_hmc_diag;
static uint8_t s_hmc_discard_first, s_hmc_has_attempt;
static uint32_t s_hmc_last_attempt_us;

void HW290B_GetHmcDiagnostic(HW290B_HmcDiagnostic *diagnostic)
{
    if (diagnostic != (HW290B_HmcDiagnostic *)0) *diagnostic = s_hmc_diag;
}

static HW290B_ReadStatus HMC5883L_Result(HW290B_ReadStatus result, HW290B_HmcReason reason)
{
    s_hmc_diag.reason = reason;
    if (result == HW290B_READ_FAIL) s_hmc_diag.fail_count++;
    if (reason == HMC_DIAG_OVERFLOW) s_hmc_diag.overflow_count++;
    if (reason == HMC_DIAG_LOCK_RECOVERED) s_hmc_diag.lock_count++;
    if (reason == HMC_DIAG_I2C_FAIL) s_hmc_diag.i2c_diag = I2C_GetLastDiag();
    return result;
}

static uint8_t MPU6050_ReadRegister(uint8_t reg, uint8_t *value)
{
    return (uint8_t)(I2C_ReadByte(I2C1, MPU6050_ADDR, reg, value) == I2C_OK);
}

/* 初始化后回读量程/滤波/BYPASS，只有核验成功才发布MPU。 */
uint8_t MPU6050_Init(void){
    uint8_t id = 0u;
    SensorMpuRegisterConfig config;
    s_mpu_config_verified = 0u;
    // 读取WHO_AM_I寄存器验证通信
    if (I2C_ReadByte(I2C1, MPU6050_ADDR, 0x75, &id) != I2C_OK) return 0u;
    if (id != 0x68) return 0;  // 通信失败
    
    // 唤醒MPU6050（关闭休眠），时钟源选择X轴陀螺仪
    if(I2C_WriteByte(I2C1, MPU6050_ADDR, 0x6B, 0x01) !=I2C_OK) return 0;
    // 配置加速度计量程±8g
    if(I2C_WriteByte(I2C1, MPU6050_ADDR, 0x1C, 0x10) !=I2C_OK) return 0;
    // 配置陀螺仪量程±2000°/s
    if(I2C_WriteByte(I2C1, MPU6050_ADDR, 0x1B, 0x18) !=I2C_OK) return 0;
    // 配置低通滤波器（42Hz）
    if(I2C_WriteByte(I2C1, MPU6050_ADDR, 0x1A, 0x03) !=I2C_OK) return 0;
	// 内部1kHz经8分频，器件输出约125Hz；任务仍约100Hz读取。
    if (I2C_WriteByte(I2C1, MPU6050_ADDR, 0x19, 0x07) != I2C_OK) return 0; // 8分频
	// 关键：设置BYPASS模式，让外部设备可以直接访问
    if (I2C_WriteByte(I2C1, MPU6050_ADDR, 0x37, 0x02) != I2C_OK) return 0;

    
    // 可选：禁用I2C主模式
    if (I2C_WriteByte(I2C1, MPU6050_ADDR, 0x6A, 0x00) != I2C_OK) return 0;

    /* 比例换算依赖这些设置；任何一项不符就不发布MPU数据。 */
    if (MPU6050_ReadRegister(0x6Bu, &config.power) == 0u) return 0u;
    if (MPU6050_ReadRegister(0x1Cu, &config.accel_range) == 0u) return 0u;
    if (MPU6050_ReadRegister(0x1Bu, &config.gyro_range) == 0u) return 0u;
    if (MPU6050_ReadRegister(0x1Au, &config.dlpf) == 0u) return 0u;
    if (MPU6050_ReadRegister(0x19u, &config.divider) == 0u) return 0u;
    if (SensorProcess_MpuConfigMatches(&config) == 0u) return 0u;
    if ((MPU6050_ReadRegister(0x37u, &id) == 0u) || ((id & 0x02u) == 0u)) return 0u;
    if ((MPU6050_ReadRegister(0x6Au, &id) == 0u) || ((id & 0x20u) != 0u)) return 0u;
    s_mpu_config_verified = 1u;

    
    return 1;  // 初始化成功
}

/* HMC连续正常测量，改变增益后的首个完整RDY样本仍须丢弃。 */
uint8_t HMC5883L_Init(void){
    uint8_t discard[6];
    uint8_t i;
    /* HW-290B只使用连续正常测量；配置与计数比例一致。 */
    static const uint8_t expected[3] = {0x50u, HMC_GAIN_CONFIG, 0x00u};
    static const uint8_t mask[3] = {0x7Fu, 0xE0u, 0x03u};
    HW290B_HmcDiagnostic empty = {0};
    s_hmc_diag = empty;
    s_hmc_has_attempt = 0u;
    s_hmc_discard_first = 1u;
    if (I2C_ReadBytes(I2C1, HMC5883L_ADDR, 0x0Au, 3u, s_hmc_diag.id) != I2C_OK) {
        (void)HMC5883L_Result(HW290B_READ_FAIL, HMC_DIAG_I2C_FAIL);
        return 0u;
    }
    if ((s_hmc_diag.id[0] != 0x48u) || (s_hmc_diag.id[1] != 0x34u) ||
        (s_hmc_diag.id[2] != 0x33u)) {
        (void)HMC5883L_Result(HW290B_READ_FAIL, HMC_DIAG_ID_MISMATCH);
        return 0u;
    }
    for (i = 0u; i < 3u; i++) {
        if (I2C_WriteByte(I2C1, HMC5883L_ADDR, i, expected[i]) != I2C_OK) {
            (void)HMC5883L_Result(HW290B_READ_FAIL, HMC_DIAG_I2C_FAIL);
            return 0u;
        }
    }
    for (i = 0u; i < 3u; i++) {
        if (I2C_ReadByte(I2C1, HMC5883L_ADDR, i, &s_hmc_diag.config[i]) != I2C_OK) {
            (void)HMC5883L_Result(HW290B_READ_FAIL, HMC_DIAG_I2C_FAIL);
            return 0u;
        }
        if ((s_hmc_diag.config[i] & mask[i]) != expected[i]) {
            (void)HMC5883L_Result(HW290B_READ_FAIL, HMC_DIAG_CONFIG_MISMATCH);
            return 0u;
        }
    }
    /* 读MODE可锁住输出寄存器；完整读六字节解除锁定，不当作首个样本。
     * 不忙等首个转换，运行时再检查RDY；失败时不宣告初始化成功。 */
    if (I2C_ReadBytes(I2C1, HMC5883L_ADDR, 0x03u, 6u, discard) != I2C_OK) {
        (void)HMC5883L_Result(HW290B_READ_FAIL, HMC_DIAG_I2C_FAIL);
        return 0u;
    }
    s_hmc_diag.verified = 1u;
    s_hmc_diag.reason = HMC_DIAG_OK;
    return 1u;
}

/* 新板只初始化已实现的两颗器件，不访问气压计地址。 */
uint8_t HW290B_Init(void)
{
    HW290B_HmcDiagnostic empty = {0};
    s_hmc_diag = empty;
    s_hmc_diag.reason = HMC_DIAG_NOT_VERIFIED;
    s_mpu_config_verified = 0u;
    I2C1_Init();
    if (MPU6050_Init() == 0u) {
        SEGGER_RTT_WriteString(0, "HW290B: MPU6050 FAIL\r\n");
        return 0u;
    }
    if (HMC5883L_Init() == 0u) {
        SEGGER_RTT_WriteString(0, "HW290B: HMC5883L FAIL\r\n");
        return 0u;
    }
    SEGGER_RTT_WriteString(0, "HW290B: MPU6050+HMC5883L OK BMP180=DISABLED\r\n");
    return 1u;
}

HW290B_ReadStatus HW290B_ReadMPU6050(HW290B_MPU6050_Data* data) {
    uint8_t buf[14];  // MPU6050数据寄存器共14字节（加速度6字节+温度2字节+陀螺仪6字节）
    if ((data == (HW290B_MPU6050_Data *)0) || (s_mpu_config_verified == 0u)) {
        return HW290B_READ_FAIL;
    }
    // 1. 读原始数据：从0x3B寄存器开始读14字节
    if (I2C_ReadBytes(I2C1, MPU6050_ADDR, 0x3B, 14, buf) != I2C_OK) {
        return HW290B_READ_FAIL;
    }
    
    /* 0..5为加速度XYZ，6..7为温度，8..13为陀螺仪XYZ。 */
    return (SensorProcess_DecodeMpuRaw(buf, data) != 0u) ?
           HW290B_READ_OK : HW290B_READ_FAIL;
}

/* 完整读六字节后才提交XYZ，通信失败不输出半帧。 */
HW290B_ReadStatus HW290B_ReadHMC5883L(HW290B_HMC5883L_Data* data) {
    uint8_t buf[6], status;
    HW290B_HMC5883L_Data candidate;
    uint32_t now_us;
    s_hmc_diag.i2c_diag = I2C_DIAG_NONE;
    if (data == (HW290B_HMC5883L_Data *)0)
        return HMC5883L_Result(HW290B_READ_FAIL, HMC_DIAG_ARGUMENT);
    if (s_hmc_diag.verified == 0u)
        return HMC5883L_Result(HW290B_READ_FAIL, HMC_DIAG_NOT_VERIFIED);
    now_us = FC_Time_NowUs();
    /* Sensor约10 ms一轮，而HMC仅15 Hz；正常等待无需额外占用I2C。
     * 无符号减法支持短间隔回绕。序号表示接受的读取，不是芯片采样计数。 */
    if ((s_hmc_has_attempt != 0u) &&
        ((uint32_t)(now_us - s_hmc_last_attempt_us) < HMC_READ_INTERVAL_US))
        return HMC5883L_Result(HW290B_READ_WAIT, HMC_DIAG_INTERVAL);
    s_hmc_has_attempt = 1u;
    s_hmc_last_attempt_us = now_us;
    if (I2C_ReadByte(I2C1, HMC5883L_ADDR, 0x09u, &status) != I2C_OK)
        return HMC5883L_Result(HW290B_READ_FAIL, HMC_DIAG_I2C_FAIL);
    s_hmc_diag.status = status;
    /* LOCK优先于RDY：部分读取失败后必须完整读六字节解锁，不能一直等。 */
    if ((status & 0x02u) != 0u) {
        if (I2C_ReadBytes(I2C1, HMC5883L_ADDR, 0x03u, 6u, buf) != I2C_OK)
            return HMC5883L_Result(HW290B_READ_FAIL, HMC_DIAG_I2C_FAIL);
        return HMC5883L_Result(HW290B_READ_WAIT, HMC_DIAG_LOCK_RECOVERED);
    }
    if ((status & 0x01u) == 0u)
        return HMC5883L_Result(HW290B_READ_WAIT, HMC_DIAG_NOT_READY);
    if (I2C_ReadBytes(I2C1, HMC5883L_ADDR, 0x03u, 6u, buf) != I2C_OK)
        return HMC5883L_Result(HW290B_READ_FAIL, HMC_DIAG_I2C_FAIL);
    /* 手册：改变增益后的第一组测量仍可能使用旧增益。
     * 初始化的解锁读不能证明已完成新转换；这里等待RDY并完整读出再丢弃。
     * 未就绪或通信失败不清除此标志；不计ERR/OVF，也不发布有效数据。 */
    if (s_hmc_discard_first != 0u) {
        s_hmc_discard_first = 0u;
        return HMC5883L_Result(HW290B_READ_WAIT, HMC_DIAG_GAIN_SETTLING);
    }
    /* 寄存器排列为X/Z/Y，但输出结构仍是器件XYZ；不在此猜机身轴映射。 */
    candidate.hx = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    candidate.hz = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    candidate.hy = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
    if ((candidate.hx == -4096) || (candidate.hy == -4096) || (candidate.hz == -4096)) {
        s_hmc_diag.bad_reason = HMC_DIAG_OVERFLOW;
    }
    else if ((candidate.hx < -2048) || (candidate.hx > 2047) ||
             (candidate.hy < -2048) || (candidate.hy > 2047) ||
             (candidate.hz < -2048) || (candidate.hz > 2047)) {
        s_hmc_diag.bad_reason = HMC_DIAG_RANGE;
    }
    else {
        /* 合法帧不进入失败记录分支，仍按原逻辑换算和提交。 */
        candidate.hx_g = candidate.hx / HMC_COUNTS_PER_GAUSS;
        candidate.hy_g = candidate.hy / HMC_COUNTS_PER_GAUSS;
        candidate.hz_g = candidate.hz / HMC_COUNTS_PER_GAUSS;
        *data = candidate;
        return HMC5883L_Result(HW290B_READ_OK, HMC_DIAG_OK);
    }
    /* 只在六字节完整读回后保存证据，通信失败的半帧不可用于诊断轴值。
     * 原始输出data保持不变；这里锁存的是独立的坏帧副本。 */
    s_hmc_diag.bad_sequence++;
    if (s_hmc_diag.bad_sequence == 0u) s_hmc_diag.bad_sequence = 1u;
    s_hmc_diag.bad_time_us = FC_Time_NowUs();
    s_hmc_diag.bad_status = status;
    s_hmc_diag.bad_bytes[0] = buf[0]; s_hmc_diag.bad_bytes[1] = buf[1];
    s_hmc_diag.bad_bytes[2] = buf[2]; s_hmc_diag.bad_bytes[3] = buf[3];
    s_hmc_diag.bad_bytes[4] = buf[4]; s_hmc_diag.bad_bytes[5] = buf[5];
    s_hmc_diag.bad_axes[0] = candidate.hx;
    s_hmc_diag.bad_axes[1] = candidate.hy;
    s_hmc_diag.bad_axes[2] = candidate.hz;
    return HMC5883L_Result(HW290B_READ_FAIL, s_hmc_diag.bad_reason);
}
