/* 真实传感器循环与数据发布，硬件和操作系统用替身。 */
#include "attitude.h"
#include "sensor_health_filter.h"
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
/* ACTUAL_TYPES */
#define OS_TICKS_PER_SEC 1000u
#define OS_CRITICAL_METHOD 0
#define OS_ENTER_CRITICAL() do { critical_depth++; } while (0)
#define OS_EXIT_CRITICAL() do { critical_depth--; } while (0)
#define I2C_DIAG_NONE 0u
#define HMC_SAMPLE_MAX_AGE_US 250000u
#define IMU_READ_FAILURE_LIMIT 3u
#define TASK_HEALTH_CHANNEL_SENSOR 1u
static SensorData_t g_sensor;
static AttitudeContext g_attitude;
static SensorMpuCalibration g_mpu_calibration;
static SensorGyroStartupCalibration g_gyro_startup;
static SensorHealthFilter g_mpu_health_filter;
static uint32_t g_mpu_read_failures;
static uint8_t g_gyro_cal_done,g_sensor_mpu_healthy;
static HW290B_ReadStatus g_sensor_mpu_ok;
static uint32_t clock_us,os_tick;
static unsigned reads,loops,tickets,critical_depth;
static jmp_buf task_exit;
static unsigned wakes;
static void Task_RequestMotorWake(void) { assert(!critical_depth && tickets==reads && g_sensor.updated==reads); wakes++; }
/* 只替换硬件/OS，校准、换算、估计与发布保持真实实现。 */
static uint32_t OSTimeGet(void) { return os_tick; }
static uint32_t FC_Time_NowUs(void) { return clock_us; }
static void Task_ReportHealthCompletion(unsigned channel)
{
    assert(channel==TASK_HEALTH_CHANNEL_SENSOR); tickets++;
}
static HW290B_ReadStatus HW290B_ReadMPU6050(HW290B_MPU6050_Data *raw)
{
    assert(critical_depth==0); reads++; clock_us+=2000; os_tick+=2;
    if(reads==450) return HW290B_READ_FAIL;
    raw->ax=0; raw->ay=0; raw->az=4096;
    raw->gx=80; raw->gy=-16; raw->gz=13;
    return HW290B_READ_OK;
}
static HW290B_ReadStatus HW290B_ReadHMC5883L(HW290B_HMC5883L_Data *raw)
{
    assert(critical_depth==0);
    if(reads%7u==1u) {raw->hx=100;raw->hy=-17;raw->hz=-100;return HW290B_READ_OK;}
    return HW290B_READ_WAIT;
}
void HW290B_GetHmcDiagnostic(HW290B_HmcDiagnostic *diagnostic)
{
    memset(diagnostic,0,sizeof(*diagnostic));
}

/* 每轮等待检查刚发布的快照，500轮后退出无限任务。 */
static void OSTimeDly(uint32_t ticks)
{
    assert(critical_depth==0 && ticks>0); loops++;
    assert(g_sensor.updated==loops);
    assert(g_sensor.mpu_read_seq==reads-(reads>=450));
    if(reads<400) assert(!g_sensor.attitude.valid);
    if(reads==450) {
        assert(g_mpu_read_failures==1);
        assert(!g_sensor.attitude.valid && !g_sensor.mpu_processed.valid);
        assert(g_sensor.attitude.input_sequence==449);
    }
    if(reads==451) {
        assert(g_sensor.attitude.valid);
        assert(fabsf(g_sensor.attitude.dt_s-0.02f)<1e-6f);
    }
    if(g_sensor.attitude.valid) {
        assert(g_sensor.mpu_processed.valid);
        assert(g_sensor.attitude.input_sequence==g_sensor.mpu_read_seq);
        assert(g_sensor.attitude.sample_time_us==g_sensor.mpu_read_finished_us);
    }
    /* 默认加载真实六面参数，gyro完成后应自然产生有效SI与姿态，无测试注入。 */
    if(reads==410) {
        assert(g_gyro_cal_done && g_mpu_calibration.accel_valid && g_sensor.mpu_processed.valid);
    }
    if(loops==500) longjmp(task_exit,1);
    os_tick+=ticks; clock_us+=ticks*1000;
}
/* ACTUAL_SENSOR */
int main(void)
{
    SensorProcess_MpuCalibrationInit(&g_mpu_calibration);
    SensorProcess_GyroStartupInit(&g_gyro_startup,0);
    SensorHealthFilter_Init(&g_mpu_health_filter);
    assert(Attitude_Reset(&g_attitude,ATTITUDE_DEFAULT_BETA));
    if(setjmp(task_exit)==0) Task_Sensor_Read(0);
    assert(tickets==500 && g_gyro_cal_done && g_gyro_startup.gyro.count>=200);
    assert(g_sensor_mpu_healthy && g_sensor_mpu_ok==HW290B_READ_OK);
    assert(wakes==500 && g_sensor.hmc_sample_valid);
    assert(g_sensor.attitude.valid && g_sensor.attitude.input_sequence==499);
    puts("PASS: Sensor 500 rounds, calibration, identity, recovery and wake order");
    return 0;
}
