"""提取实际C编码/任务/RX，用独立Python字节向量验证；不连接开发板或COM。"""
import json
import math
from pathlib import Path
import re
import struct
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
GCC = 'gcc'


def section(path, begin, end):
    text = (ROOT / path).read_text(encoding='utf-8')
    return text[text.index(begin):text.index(end, text.index(begin) + len(begin))]


def actual_encoder():
    return ('#include <stdint.h>\n#include <string.h>\n#include <math.h>\n'
            '#include <stdio.h>\n#include <assert.h>\n#include <float.h>\n' +
            section('User/bluetooth.h', '/* ATTITUDE_WIRE_TYPES_BEGIN', '/* ATTITUDE_WIRE_TYPES_END') +
            section('User/bluetooth.c', '/* ATTITUDE_WIRE_ENCODER_BEGIN', '/* ATTITUDE_WIRE_ENCODER_END') +
            section('User/bluetooth.c', '/* ANO_ENCODER_BEGIN', '/* ANO_ENCODER_END'))


def compile_run(source, *arguments, defines=()):
    with tempfile.TemporaryDirectory(prefix='ano_actual_') as directory:
        exe = str(Path(directory) / 'ano.exe')
        built = subprocess.run([GCC, '-std=c99', '-Wall', '-Wextra', '-Werror', '-O2',
                                '-I', str(ROOT / 'User'), *defines, '-x', 'c', '-', '-lm', '-o', exe],
                               input=source.encode('utf-8'), capture_output=True)
        if built.returncode:
            raise AssertionError(built.stderr.decode('utf-8', errors='replace'))
        return subprocess.check_output([exe, *arguments], text=True).splitlines()


def reference_frame(frame_id, payload):
    """独立参考：SC为总和，AC为带位置权重的和，不复制C中的逐字节累积写法。"""
    data = bytes([0xab, 0xdb, 0xfe, frame_id, len(payload), 0]) + payload
    return data + bytes([sum(data) % 256,
                         sum((len(data) - i) * byte for i, byte in enumerate(data)) % 256])


ENCODE_MAIN = r'''
static BluetoothTelemetrySample sample;
static uint8_t output[70];
static void emit(uint8_t id) {
    unsigned i, n = Bluetooth_EncodeAno(&sample, id, 102000u, output, sizeof(output));
    assert(n); for (i = 0; i < n; i++) printf("%02X", output[i]); puts("");
}
int main(void) {
    unsigned i; uint8_t id; int32_t quantized; BluetoothTelemetrySample before;
    sample.mpu_sequence = sample.raw_mpu_sequence = 42;
    sample.mpu_time_us = sample.raw_mpu_time_us = 100000;
    sample.attitude_valid = sample.mpu_valid = sample.calibrated = 1;
    sample.raw_mpu_valid = 1;
    sample.mpu_raw[0]=-1234;sample.mpu_raw[1]=2048;sample.mpu_raw[2]=4096;
    sample.mpu_raw[3]=-81;sample.mpu_raw[4]=17;sample.mpu_raw[5]=16;
    sample.q_db[0] = 1.0f; sample.attitude_dt_s = .01f;
    sample.accel_mps2[0] = -1.25f; sample.accel_mps2[2] = 9.7922f;
    sample.gyro_radps[1] = .5f;
    before = sample;
    emit(3); emit(4); emit(0xf2);
    assert(memcmp(&before, &sample, sizeof(sample)) == 0);
    /* 真实水平参考、q与-q、负倾角：同时验证发送副本和内部原始值。 */
    sample.q_db[0] = -1; emit(4); sample.q_db[0] = cosf(.1f);
    sample.q_db[1] = sinf(.1f); sample.euler_rad[0] = .2f; emit(3); emit(4);
    sample.euler_rad[0] = -.2f; sample.q_db[1] = -sinf(.1f); emit(3); emit(4);
    sample.q_db[0] = 1; sample.q_db[1] = 0; sample.euler_rad[0] = 0;
    sample.euler_rad[2] = 6.283185307f + .2f; emit(3);
    sample.euler_rad[2] = 0;
    sample.euler_rad[1] = .523598776f;
    sample.q_db[0] = cosf(.261799388f); sample.q_db[2] = sinf(.261799388f);
    emit(3); emit(4);
    sample.euler_rad[1] = 0; sample.euler_rad[2] = -1.047197551f;
    sample.q_db[0] = cosf(.523598776f); sample.q_db[2] = 0; sample.q_db[3] = -.5f;
    emit(3); emit(4);
    sample.euler_rad[2] = 0; sample.q_db[0] = 1; sample.q_db[3] = 0;
    emit(1);
    for (id = 0; id < 5; id++) {
        uint8_t ids[] = {1, 3, 4, 0xf2, 0xf9};
        unsigned sizes[] = {21, 15, 17, 48, 48};
        memset(output, 0xcc, sizeof(output));
        assert(!Bluetooth_EncodeAno(&sample, ids[id], 102000, output, sizes[id]-1));
        for (i=0;i<sizeof(output);i++) assert(output[i]==0xcc);
        assert(Bluetooth_EncodeAno(&sample, ids[id], 102000, output, sizes[id]) == sizes[id]);
        for (i=sizes[id];i<sizeof(output);i++) assert(output[i]==0xcc);
    }
    assert(!Bluetooth_EncodeAno(&sample,0xf1,102000,output,70));
    assert(!Bluetooth_EncodeAno(&sample,0xf3,102000,output,70));
    assert(!Bluetooth_EncodeAno(&sample,0xf5,102000,output,70));
    assert(!Bluetooth_EncodeAno(0,3,0,output,70));
    assert(!Bluetooth_EncodeAno(&sample,3,0,0,70));
    assert(!Bluetooth_EncodeAno(&sample,2,0,output,70));
    sample.q_db[0] = NAN;
    assert(!Bluetooth_EncodeAno(&sample,3,102000,output,70));
    assert(!Bluetooth_EncodeAno(&sample,4,102000,output,70));
    assert(Bluetooth_EncodeAno(&sample,0xf2,102000,output,70)==48 && output[22]==0);
    sample.q_db[0] = 2;
    assert(!Bluetooth_EncodeAno(&sample,4,102000,output,70));
    sample.q_db[0] = 1; sample.euler_rad[1] = INFINITY;
    assert(!Bluetooth_EncodeAno(&sample,3,102000,output,70)); sample.euler_rad[1] = 0;
    sample.gyro_radps[0] = FLT_MAX;
    assert(!Bluetooth_EncodeAno(&sample,1,102000,output,70)); sample.gyro_radps[0] = 0;
    sample.accel_mps2[0] = NAN;
    assert(!Bluetooth_EncodeAno(&sample,1,102000,output,70)); sample.accel_mps2[0] = 0;
    sample.accel_mps2[0]=400.0f;
    assert(!Bluetooth_EncodeAno(&sample,1,102000,output,70));
    sample.accel_mps2[0]=0;
    sample.raw_mpu_sequence=0;
    assert(!Bluetooth_EncodeAno(&sample,1,102000,output,70));
    sample.raw_mpu_sequence=42;
    assert(Bluetooth_AnoScale(32767,1,-32768,32767,&quantized) && quantized==32767);
    assert(Bluetooth_AnoScale(-32768,1,-32768,32767,&quantized) && quantized==-32768);
    assert(Bluetooth_AnoScale(.5f,1,-32768,32767,&quantized) && quantized==1);
    assert(Bluetooth_AnoScale(-.5f,1,-32768,32767,&quantized) && quantized==-1);
    assert(!Bluetooth_AnoScale(32767.5f,1,-32768,32767,&quantized));
    assert(!Bluetooth_EncodeAno(&sample,3,150001,output,70));
    assert(!Bluetooth_EncodeAno(&sample,1,150001,output,70));
    sample.mpu_valid = 0;
    assert(!Bluetooth_EncodeAno(&sample,1,102000,output,70)); sample.mpu_valid = 1;
    sample.calibrated = 0;
    assert(!Bluetooth_EncodeAno(&sample,1,102000,output,70));
    assert(!Bluetooth_EncodeAno(&sample,3,102000,output,70)); emit(0xf2);
    sample.calibrated = 1; sample.mpu_time_us = 0xfffffff0u;
    assert(Bluetooth_EncodeAno(&sample,3,20,output,70)==15);
    sample.raw_mpu_time_us = 0xfffffff0u;
    assert(Bluetooth_EncodeAno(&sample,1,20,output,70)==21);
    assert(Bluetooth_EncodeAno(&sample,1,49984u,output,70)==21); /* 恰好50ms。 */
    assert(!Bluetooth_EncodeAno(&sample,1,49985u,output,70));
    sample.mpu_sequence = sample.mpu_time_us = 0;
    assert(Bluetooth_EncodeAno(&sample,0xf2,20,output,70)==48);
    assert(output[42]==0xff && output[43]==0xff && output[44]==0xff && output[45]==0xff);
    return 0;
}
'''


TASK_FIXTURE = r'''
#include <setjmp.h>
#include "attitude.h"
#define ANO_TELEMETRY_TX_US 50000u
#define ANO_STATUS_TX_US 200000u
#define OS_CRITICAL_METHOD 0
static int critical;
#define OS_ENTER_CRITICAL() (++critical)
#define OS_EXIT_CRITICAL() (--critical)
static struct {
    AttitudeSnapshot attitude;
    SensorMpuSample mpu_processed;
    SensorMpuRaw mpu;
    uint32_t mpu_read_seq, mpu_read_finished_us, hmc_sequence, hmc_read_finished_us;
    uint8_t hmc_sample_valid;
    struct { int16_t hx, hy, hz; } hmc;
    struct { float magnetic[3]; uint8_t valid; } hmc_processed;
} g_sensor;
static uint8_t g_gyro_cal_done;
#define HW290B_READ_OK 1u
static uint8_t g_sensor_mpu_ok;
static SensorMpuCalibration g_mpu_calibration;
static int32_t g_bias_wire[10];
static uint8_t g_bias_diag_visible;
static int32_t g_motor_link_diag[10];
static uint32_t clock_us, elapsed_us;
static jmp_buf done;
static uint8_t tx[16384];
static unsigned tx_n, frame_pos, frame_size, frame_count, paused;
static uint32_t starts[512];
static uint32_t FC_Time_NowUs(void) { return clock_us; }
/* 参数收发由ano_beta_test检验；本组只隔离验证遥测调度。 */
static void Bluetooth_AnoParameterPoll(uint32_t now) { (void)now; }
static void Bluetooth_CtrlTransmit(void) {}
/* OS和UART均模拟耗时；中途停顿400ms用于验证不追赶补发。 */
static void OSTimeDly(unsigned ticks) {
    clock_us += ticks * 1000; elapsed_us += ticks * 1000;
    if (!paused && elapsed_us >= 900000u) {
        clock_us += 400000u; elapsed_us += 400000u; paused = 1;
    }
    if (elapsed_us >= 3000000u) longjmp(done, 1);
    g_sensor_mpu_ok = HW290B_READ_OK;
    g_sensor.mpu.az = 4096;
    g_gyro_cal_done = (elapsed_us >= 500000u);
    g_sensor.attitude.input_sequence = elapsed_us / 10000u + 1u;
    g_sensor.attitude.sample_time_us = clock_us - elapsed_us % 10000u;
    g_sensor.attitude.roll_rad = 0;
    g_sensor.mpu_read_seq = g_sensor.attitude.input_sequence;
    g_sensor.mpu_read_finished_us = g_sensor.attitude.sample_time_us;
    g_sensor.mpu_processed.accel_mps2[0] = g_sensor.mpu_read_seq * .001f;
}
static void Bluetooth_SendByte(uint8_t byte) {
    assert(!critical && tx_n < sizeof(tx));
    if (!frame_pos) { assert(frame_count < 512); starts[frame_count++] = elapsed_us; }
    tx[tx_n++] = byte; frame_pos++;
    if (frame_pos == 5) frame_size = byte + 8u;
    if (frame_pos == 6) frame_size += ((unsigned)byte << 8);
    if (frame_pos == frame_size && frame_pos > 6) frame_pos = frame_size = 0;
    clock_us += 87; elapsed_us += 87;
    /* 模拟Sensor在发送过程中抢占，后续帧仍须使用本组同一快照。 */
    g_sensor.attitude.roll_rad = 9.9f;
    g_sensor.mpu_processed.accel_mps2[0] = -999;
    g_sensor.mpu.az = -123; /* 后续F9必须沿用原快照的4096。 */
}
/* ACTUAL_TASK */
int main(int argc, char **argv) {
    unsigned i, j, n, f;
    TaskAnoSource source = {0};
    (void)argv;
    assert(Task_AnoSourceFresh(&source, 1, 0xfffffff0u, 20, 50000));
    assert(!Task_AnoSourceFresh(&source, 1, 0xfffffff0u, 100000, 50000));
    assert(!Task_AnoSourceFresh(&source, 1, 0xfffffff0u, 20, 50000));
    assert(Task_AnoSourceFresh(&source, 2, 20, 20, 50000));
    assert(!Task_AnoSourceFresh(&source, 0, 0, 20, 50000));
    assert(!Task_AnoSourceFresh(&source, 3, 20, 100000, 50000));
    g_mpu_calibration.accel_valid = 1;
    g_sensor.attitude.q_db[0] = 1;
    g_sensor.attitude.valid = g_sensor.mpu_processed.valid = 1;
    g_sensor.attitude.dt_s = .01f;
    g_sensor.mpu_processed.accel_mps2[2] = 9.7922f;
    clock_us = (argc > 1) ? 0xffff0000u : 0u;
    if (!setjmp(done)) Task_Bluetooth_TX(NULL);
    assert(!critical && !frame_pos);
    f = 0;
    for (i=0;i<tx_n;i+=n) {
        n = tx[i+4] + 8u; assert(i+n<=tx_n && tx[i]==0xab && tx[i+5]==0);
        printf("%u:", (unsigned)starts[f++]);
        for (j=0;j<n;j++) { printf("%02X",tx[i+j]); } puts("");
    }
    assert(f == frame_count);
    return 0;
}
'''


class AnoTests(unittest.TestCase):
    def test_assistant_201_flexible_profile(self):
        # 2.0.1 未加载定义时会自动建 Float 字段，长度正确也会读错值。
        profile = json.loads((ROOT / 'tools/ano_v8/AnoAssistant_V8_F401RE.json').read_text(encoding='utf-8'))
        m = 1000000
        expected = {
            0xf2: ('Q0_Hi Q1_Hi Q2_Hi Q3_Hi PoseOK MPU_OK CalOK MagFlags PoseDt_us MpuAge_us', [m]*4+[0]*6),
            0xf4: ('BiasSeq BiasOn BiasFlags Zeta BiasX BiasY BiasZ UsedGX UsedGY UsedGZ', [0]*3+[100000000]+[m]*6),
            0xf6: ('YawRefNA YawDeg YawRateRef YawRate YawErr YawP YawI YawD YawRaw YawAxis', [1000]*5+[m]*5),
            0xf7: ('YawApNA YawKp YawKi YawKd Thrust PWM1_us PWM2_us PWM3_us PWM4_us CtrlFlags', [m]*5+[0]*5),
            0xf8: ('State Reason FirstStop ImuAge_us RcAge_us CmdAge_us MpuFail TaskMask CH5 StopCount', [0]*10),
            0xf9: ('RawAX RawAY RawAZ RawGX RawGY RawGZ RawMX RawMY RawMZ RawFlags', [0]*10),
        }
        for fid, (names, scales) in expected.items():
            with self.subTest(frame=hex(fid)):
                frame, = [f for f in profile['frames'] if int(f['id'], 16) == fid]
                self.assertEqual(frame['default_format'], 'Int32')
                self.assertEqual([x['type'] for x in frame['fields']], ['Int32']*10)
                self.assertEqual([x['name'] for x in frame['fields']], names.split())
                self.assertEqual([x['mul'] for x in frame['fields']], scales)

    def test_f8_safety_without_imu_and_capacity(self):
        """新F8十个S32，与姿态有效位无关，旧8字节布局不再使用。"""
        rows=compile_run(actual_encoder()+r'''
int main(void) {
    BluetoothTelemetrySample s={0},before; uint8_t out[68]; unsigned i,n;
    for(i=0;i<10;i++) s.safety[i]=(int32_t)i-3;
    s.safety[6]=2147483647; s.safety[7]=(int32_t)0x80000000u;
    before=s; memset(out,0xcc,sizeof(out));
    assert(!Bluetooth_EncodeAno(&s,0xf8,100000,out,47));
    for(i=0;i<sizeof(out);i++) assert(out[i]==0xcc);
    n=Bluetooth_EncodeAno(&s,0xf8,100000,out,sizeof(out)); assert(n==48 && out[4]==40 && out[5]==0);
    for(i=0;i<n;i++) printf("%02X",out[i]); puts("");
    assert(!memcmp(&s,&before,sizeof(s)));
    return 0;
}
''')
        values=(-3,-2,-1,0,1,2,2147483647,-2147483648,5,6)
        self.assertEqual(bytes.fromhex(rows[0]),reference_frame(0xf8,struct.pack('<10i',*values)))

    def test_bias_f4_wire_capacity_stale_and_source(self):
        rows=compile_run(actual_encoder()+r'''
int main(void) {
    BluetoothTelemetrySample s={0},before; uint8_t out[68]; unsigned i,n;
    s.mpu_sequence=42; s.mpu_time_us=100000; s.attitude_valid=s.calibrated=1; s.q_db[0]=1;
    s.bias[0]=42; s.bias[1]=1; s.bias[2]=7; s.bias[3]=10000;
    s.bias[4]=1000; s.bias[5]=-2000; s.bias[7]=3000; s.bias[8]=-4000;
    before=s;
    memset(out,0xcc,sizeof(out));
    assert(!Bluetooth_EncodeAno(&s,0xf4,100000,out,47));
    for(i=0;i<68;i++) assert(out[i]==0xcc);
    n=Bluetooth_EncodeAno(&s,0xf4,100000,out,48); assert(n==48);
    for(i=0;i<n;i++) printf("%02X",out[i]); puts("");
    assert(!memcmp(&before,&s,sizeof(s)));
    n=Bluetooth_EncodeAno(&s,0xf4,150001,out,68);
    for(i=0;i<n;i++) printf("%02X",out[i]); puts("");
    s.bias[0]=41; n=Bluetooth_EncodeAno(&s,0xf4,100000,out,68);
    for(i=0;i<n;i++) printf("%02X",out[i]); puts(""); return 0;
}
''')
        expected=(42,1,7,10000,1000,-2000,0,3000,-4000,0)
        self.assertEqual(bytes.fromhex(rows[0]),reference_frame(0xf4,struct.pack('<10i',*expected)))
        for row in rows[1:]:
            values=struct.unpack('<10i',bytes.fromhex(row)[6:-2])
            self.assertEqual(values[2],0)
            self.assertEqual(values[7:],(0,0,0))
            self.assertEqual(values[4:7],expected[4:7])

    def test_bias_f4_actual_task_default_hidden_and_off_status(self):
        task=section('User/task.c','/* ATTITUDE_TELEMETRY_TASK_BEGIN','/* ATTITUDE_TELEMETRY_TASK_END')
        fixture=TASK_FIXTURE.replace('    g_sensor.attitude.roll_rad = 0;',r'''
    g_bias_diag_visible=(elapsed_us>=500000);
    g_bias_wire[0]=(int32_t)g_sensor.attitude.input_sequence;
    g_bias_wire[1]=(elapsed_us<1500000);
    g_bias_wire[2]=g_bias_wire[1]?7:1;
    g_bias_wire[3]=10000;
    g_sensor.attitude.roll_rad = 0;''')
        rows=compile_run(actual_encoder()+fixture.replace('/* ACTUAL_TASK */',task))
        packets=[(int(row.split(':')[0]),bytes.fromhex(row.split(':')[1])) for row in rows]
        records=[(t,struct.unpack('<10i',p[6:-2])) for t,p in packets if p[3]==0xf4]
        self.assertTrue(records)
        self.assertTrue(all(t>=500000 for t,v in records))
        self.assertTrue(any(v[1]==1 for t,v in records))
        self.assertEqual(records[-1][1][1],0)
        self.assertTrue(all(b[0]-a[0]>=200000 for a,b in zip(records,records[1:])))

    def test_encoder_golden_units_coordinates_invalid_and_capacity(self):
        rows = [bytes.fromhex(line) for line in compile_run(actual_encoder() + ENCODE_MAIN)]
        expected = [
            reference_frame(3, struct.pack('<hhhB', 0, 0, 0, 1)),
            reference_frame(4, struct.pack('<hhhhB', 10000, 0, 0, 0, 1)),
            reference_frame(0xf2, struct.pack('<10i', 1000000, 0, 0, 0, 1, 1, 1, 0, 10000, 2000)),
            reference_frame(4, struct.pack('<hhhhB', -10000, 0, 0, 0, 1)),
            reference_frame(3, struct.pack('<hhhB', 1146, 0, 0, 1)),
            reference_frame(4, struct.pack('<hhhhB', 9950, 998, 0, 0, 1)),
            reference_frame(3, struct.pack('<hhhB', -1146, 0, 0, 1)),
            reference_frame(4, struct.pack('<hhhhB', 9950, -998, 0, 0, 1)),
            reference_frame(3, struct.pack('<hhhB', 0, 0, 1146, 1)),
            reference_frame(3, struct.pack('<hhhB', 0, 3000, 0, 1)),
            reference_frame(4, struct.pack('<hhhhB', 9659, 0, 2588, 0, 1)),
            reference_frame(3, struct.pack('<hhhB', 0, 0, -6000, 1)),
            reference_frame(4, struct.pack('<hhhhB', 8660, 0, 0, -5000, 1)),
            reference_frame(1, struct.pack('<6hB', -125, 0, 979, 0, 469, 0, 0)),
        ]
        self.assertEqual(rows[:len(expected)], expected)
        self.assertEqual(struct.unpack('<10i', rows[len(expected)][6:-2])[4:8], (0, 0, 0, 0))
        self.assertEqual(expected[0].hex(), 'abdbfe030700000000000000018f3b')
        self.assertEqual(expected[1].hex(), 'abdbfe040900102700000000000001c941')

    def test_active_frames_exclude_retired_telemetry(self):
        task = section('User/task.c', '/* ATTITUDE_TELEMETRY_TASK_BEGIN', '/* ATTITUDE_TELEMETRY_TASK_END')
        rows = compile_run(actual_encoder() + TASK_FIXTURE.replace('/* ACTUAL_TASK */', task))
        ids = [bytes.fromhex(row.split(':')[1])[3] for row in rows]
        self.assertNotIn(0xf1, ids)
        self.assertFalse({0xf3, 0xf5}.intersection(ids))
        for frame_id in (1, 3, 4, 0xf2, 0xf8, 0xf9):
            self.assertIn(frame_id, ids)

    def test_actual_motor_link_f8_continues_without_valid_imu(self):
        task=section('User/task.c','/* ATTITUDE_TELEMETRY_TASK_BEGIN','/* ATTITUDE_TELEMETRY_TASK_END')
        fixture=TASK_FIXTURE.replace('/* ACTUAL_TASK */',task)
        fixture=fixture.replace('    g_sensor.attitude.roll_rad = 0;',r'''
    g_sensor.attitude.roll_rad = 0;
    if(elapsed_us>=1500000) {
        g_sensor.attitude.valid=g_sensor.mpu_processed.valid=0;
        g_motor_link_diag[0]=4; g_motor_link_diag[2]=15;
    }''')
        rows=compile_run(actual_encoder()+fixture)
        frames=[(int(row.split(':')[0]),bytes.fromhex(row.split(':')[1])) for row in rows]
        records=[(t,struct.unpack('<10i',p[6:-2])) for t,p in frames if p[3]==0xf8]
        self.assertGreaterEqual(len(records),10)
        self.assertTrue(all(b[0]-a[0]>=200000 for a,b in zip(records,records[1:])))
        self.assertTrue(any(t<500000 for t,_ in records))
        self.assertEqual(records[-1][1][0],4)
        self.assertEqual(records[-1][1][2],15)
        self.assertTrue(any(t>2000000 for t,_ in records))
        self.assertFalse(any(p[3]==0xf1 for _,p in frames))
        for _,p in frames:
            self.assertEqual(p,reference_frame(p[3],p[6:-2]))

    def test_actual_task_grouping_rates_pause_wrap_and_stale_latch(self):
        task = section('User/task.c', '/* ATTITUDE_TELEMETRY_TASK_BEGIN', '/* ATTITUDE_TELEMETRY_TASK_END')
        source = actual_encoder() + TASK_FIXTURE.replace('/* ACTUAL_TASK */', task)
        for args in ((), ('wrap',)):
            rows = compile_run(source, *args)
            frames = [(int(row.split(':')[0]), bytes.fromhex(row.split(':')[1])) for row in rows]
            self.assertFalse(any(p[3] in (0xf1,0xf3,0xf5) for _,p in frames))
            by_id = {key: [(t, b) for t, b in frames if b[3] == key] for key in (1, 3, 4, 0xf8, 0xf2)}
            for t, frame in frames:
                self.assertEqual(frame, reference_frame(frame[3], frame[6:-2]))
            for key in (3, 4, 1):
                self.assertTrue(all(t >= 500000 for t, _ in by_id[key]))
                self.assertGreaterEqual(len(by_id[key]), 38)
                self.assertLessEqual(len(by_id[key]), 50)
            self.assertEqual(len(by_id[3]), len(by_id[4]))
            self.assertEqual(len(by_id[1]),len(by_id[3]))
            self.assertTrue(all(t>=500000 for t,_ in by_id[1]))
            for _, native in by_id[1]:
                self.assertEqual(struct.unpack('<6hB', native[6:-2])[2],979)
            self.assertGreaterEqual(len(by_id[0xf2]), 10)
            self.assertLessEqual(len(by_id[0xf2]), 14)
            pose_times = [t for t, _ in by_id[3]]
            self.assertTrue(all(b-a >= 50000 for a, b in zip(pose_times, pose_times[1:])))
            self.assertTrue(any(b-a >= 400000 for a, b in zip(pose_times, pose_times[1:])))
            for t, frame in by_id[3]:
                self.assertEqual(struct.unpack('<hhhB', frame[6:-2]), (0, 0, 0, 1))
            for t, frame in by_id[1]:
                self.assertGreater(struct.unpack('<6hB', frame[6:-2])[0], 0)
            self.assertEqual(struct.unpack('<10i', by_id[0xf2][0][1][6:-2])[4:8], (0, 0, 0, 0))
            self.assertEqual(struct.unpack('<10i', by_id[0xf2][-1][1][6:-2])[4:8], (1, 1, 1, 0))

    def test_pose_source_compile_selection(self):
        task = section('User/task.c', '/* ATTITUDE_TELEMETRY_TASK_BEGIN', '/* ATTITUDE_TELEMETRY_TASK_END')
        source = actual_encoder() + TASK_FIXTURE.replace('/* ACTUAL_TASK */', task)
        for mode, ids in ((1, {1, 3, 0xf8, 0xf2, 0xf9}), (2, {1, 4, 0xf8, 0xf2, 0xf9})):
            rows = compile_run(source, defines=(f'-DBLUETOOTH_ANO_POSE_FRAMES={mode}',))
            self.assertEqual({bytes.fromhex(row.split(':')[1])[3] for row in rows}, ids)

    def test_actual_rx_binary_queue_faults(self):
        state = section('User/bluetooth.c', 'static volatile uint16_t rx_head', 'void USART1_Init')
        receive = section('User/bluetooth.c', '/* ISR接收核心', '/* 按SR后DR')
        prefix = ('#include <stdint.h>\n#include <assert.h>\n'
                  '#define BLUETOOTH_RX_BUFFER_SIZE 128u\n'
                  '#define BLUETOOTH_RX_FAULT_UART 2u\n#define BLUETOOTH_RX_FAULT_OVERFLOW 1u\n')
        main = r'''
int main(void) {
    unsigned i;
    for (i=0;i<2000;i++) Bluetooth_ReceiveFromIsr(0xaa, 0);
    for (i=0;i<2000;i++) Bluetooth_ReceiveFromIsr(0, 1);
    assert(rx_head==127 && !rx_tail && s_rx_faults && s_rx_fault_count==1);
    return 0;
}
'''
        compile_run(prefix + state + receive + main)

    def test_configuration_and_keil_protocol_isolation(self):
        types = section('User/bluetooth.h', '/* ATTITUDE_WIRE_TYPES_BEGIN', '/* ATTITUDE_WIRE_TYPES_END')
        task = re.sub(r'^#include[^\n]*', '', (ROOT / 'User/task.h').read_text(encoding='utf-8'), flags=re.M)
        for link, pose, allowed in [(1,3,True),(2,3,True),(0,3,False),(3,3,False),
                                    (None,3,False),(2,0,False),(2,4,False)]:
            args=[] if link is None else [f'-DS6_03_MOTOR_LINK_MODE={link}']
            result = subprocess.run([GCC, '-E', '-P', '-x', 'c', '-', *args,
                                     f'-DBLUETOOTH_ANO_POSE_FRAMES={pose}'],
                                    input=(types + task).encode('utf-8'), capture_output=True)
            self.assertEqual(result.returncode == 0, allowed)
        targets = ET.parse(ROOT / 'project8.uvprojx').findall('./Targets/Target')
        defines = {node.findtext('TargetName'): node.findtext('./TargetOption/TargetArmAds/Cads/VariousControls/Define') for node in targets}
        self.assertEqual(list(defines), ['Target 1'])
        self.assertIn('S6_03_MOTOR_LINK_MODE=2', defines['Target 1'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
