"""标准02与正常HMC发布测试：真实编码/发布函数，不连接设备。"""
import struct
import unittest
from ano_telemetry_test import ROOT,section,compile_run,actual_encoder,reference_frame,TASK_FIXTURE


class MagTests(unittest.TestCase):
    def test_02_golden_capacity_and_independent_validity(self):
        rows=compile_run(actual_encoder()+r'''
int main(void) {
    BluetoothTelemetrySample s={0}; uint8_t out[68]; unsigned i,n;
    s.mag_display_sequence=1; s.mag_display_time_us=100;
    s.mag_display_available=1;s.mag_display_valid=1;
    s.mag_calibrated[0]=-.413f;s.mag_calibrated[1]=-.406f;s.mag_calibrated[2]=.139f;
    memset(out,0xcc,sizeof(out));
    assert(!Bluetooth_EncodeAno(&s,2,200,out,14));
    for(i=0;i<sizeof(out);i++) assert(out[i]==0xcc);
    n=Bluetooth_EncodeAno(&s,2,200,out,15); assert(n==15);
    for(i=0;i<n;i++) printf("%02X",out[i]); puts("");
    assert(out[15]==0xcc && out[12]==1 && out[4]==7 && out[5]==0);
    s.mag_calibrated[0]=-32.768f;s.mag_calibrated[2]=32.767f;
    n=Bluetooth_EncodeAno(&s,2,200,out,68); assert(n==15 && out[12]==1);
    for(i=0;i<n;i++) printf("%02X",out[i]); puts("");
    assert(!Bluetooth_EncodeAno(&s,2,250101,out,68));
    s.mag_display_available=0; assert(!Bluetooth_EncodeAno(&s,2,200,out,68));
    s.mag_display_available=1;s.mag_display_valid=1; s.mag_display_sequence=0; s.mag_display_time_us=0;
    assert(!Bluetooth_EncodeAno(&s,2,200,out,68));
    return 0;
}
''')
        self.assertEqual(bytes.fromhex(rows[0]),reference_frame(2,struct.pack('<hhhB',-413,-406,139,1)))
        self.assertEqual(bytes.fromhex(rows[1]),reference_frame(2,struct.pack('<hhhB',-32768,-406,32767,1)))

    def test_real_sensor_normal_publish_and_age(self):
        prefix = r'''
#include <stdint.h>
#include <assert.h>
#include <string.h>
#include "attitude.h"
'''
        types=section('User/hw290b.h','typedef enum {','/* HW290B_TYPES_END')+section('User/task.h','typedef struct {','extern SensorData_t')
        helper=section('User/task.c','static void Task_UpdateHmcSnapshot','/* 调度用OS节拍')
        main=r'''
int main(void) {
    SensorData_t s={0}; HW290B_HMC5883L_Data raw={0}; HW290B_HmcDiagnostic d={0};
    raw.hx=11;raw.hy=-22;raw.hz=33;
    Task_UpdateHmcSnapshot(&s,&raw,HW290B_READ_OK,&d,100);
    assert(s.hmc_sample_valid && s.hmc_sequence==1 && s.hmc.hy==-22);
    Task_UpdateHmcSnapshot(&s,&raw,HW290B_READ_WAIT,&d,250100);
    assert(s.hmc_sample_valid);
    Task_UpdateHmcSnapshot(&s,&raw,HW290B_READ_WAIT,&d,250101);
    assert(!s.hmc_sample_valid && s.hmc_read_finished_us==100);
    s.hmc_sequence=UINT32_MAX;Task_UpdateHmcSnapshot(&s,&raw,HW290B_READ_OK,&d,250200);
    assert(s.hmc_sample_valid && s.hmc_sequence==1);
    return 0;
}
'''
        compile_run(prefix+types+helper+main)

    def test_actual_task_5hz_and_same_source(self):
        fixture=TASK_FIXTURE.replace('    g_sensor.attitude.input_sequence =',
            '    g_sensor.hmc_sequence=elapsed_us/100000+1;\n'
            '    g_sensor.hmc_read_finished_us=clock_us; g_sensor.hmc_sample_valid=1;\n'
            '    g_sensor.hmc.hx=-123; g_sensor.hmc.hy=45; g_sensor.hmc.hz=67;\n'
            '    g_sensor.hmc_processed.valid=1;g_sensor.hmc_processed.magnetic[0]=-.123f;g_sensor.hmc_processed.magnetic[1]=.045f;g_sensor.hmc_processed.magnetic[2]=.067f;\n'
            '    g_sensor.attitude.input_sequence =')
        task=section('User/task.c','/* ATTITUDE_TELEMETRY_TASK_BEGIN','/* ATTITUDE_TELEMETRY_TASK_END')
        rows=compile_run(actual_encoder()+fixture.replace('/* ACTUAL_TASK */',task))
        frames=[(int(r.split(':')[0]),bytes.fromhex(r.split(':')[1])) for r in rows if bytes.fromhex(r.split(':')[1])[3]==2]
        self.assertTrue(8<=len(frames)<=15)
        self.assertTrue(all(b[0]-a[0]>=200000 for a,b in zip(frames,frames[1:])))
        for _,f in frames: self.assertEqual(f,reference_frame(2,struct.pack('<hhhB',-123,45,67,1)))


    def test_raw9_golden_uncalibrated_capacity_and_age(self):
        rows=compile_run(actual_encoder()+r'''
int main(void) {
    BluetoothTelemetrySample s={0}; uint8_t out[68]; unsigned i,n;
    s.raw_mpu_sequence=s.hmc_sequence=1; s.raw_mpu_time_us=s.hmc_time_us=100;
    s.raw_mpu_valid=s.hmc_valid=1;
    for(i=0;i<6;i++) s.mpu_raw[i]=(int16_t)(-100+(int)i);
    s.mpu_raw[0]=-32768;s.mpu_raw[1]=32767;
    s.hmc_raw[0]=123;s.hmc_raw[1]=-456;s.hmc_raw[2]=789;
    memset(out,0xcc,sizeof(out));
    assert(!Bluetooth_EncodeAno(&s,0xf9,200,out,47));
    for(i=0;i<68;i++) assert(out[i]==0xcc);
    n=Bluetooth_EncodeAno(&s,0xf9,200,out,48); assert(n==48 && out[48]==0xcc);
    for(i=0;i<n;i++) printf("%02X",out[i]); puts("");
    s.gyro_calibrated=1;
    n=Bluetooth_EncodeAno(&s,0xf9,50101,out,68);
    for(i=0;i<n;i++) printf("%02X",out[i]); puts("");
    n=Bluetooth_EncodeAno(&s,0xf9,250101,out,68);
    for(i=0;i<n;i++) printf("%02X",out[i]); puts("");
    s.raw_mpu_sequence=2;s.raw_mpu_time_us=0xfffffff0u;s.hmc_valid=0;
    n=Bluetooth_EncodeAno(&s,0xf9,20,out,68);
    for(i=0;i<n;i++) printf("%02X",out[i]); puts("");
    return 0;
}
''')
        raw=(-32768,32767,-98,-97,-96,-95)
        self.assertEqual(bytes.fromhex(rows[0]), reference_frame(0xf9,struct.pack('<10i',*raw,123,-456,789,3)))
        self.assertEqual(bytes.fromhex(rows[1]), reference_frame(0xf9,struct.pack('<10i',*([0]*6),123,-456,789,10)))
        self.assertEqual(bytes.fromhex(rows[2]), reference_frame(0xf9,struct.pack('<10i',*([0]*9),8)))
        self.assertEqual(bytes.fromhex(rows[3]), reference_frame(0xf9,struct.pack('<10i',*raw,0,0,0,9)))

    def test_raw9_actual_task_works_before_accel_calibration(self):
        fixture=TASK_FIXTURE.replace('g_mpu_calibration.accel_valid = 1;', 'g_mpu_calibration.accel_valid = 0;')
        task=section('User/task.c','/* ATTITUDE_TELEMETRY_TASK_BEGIN','/* ATTITUDE_TELEMETRY_TASK_END')
        rows=compile_run(actual_encoder()+fixture.replace('/* ACTUAL_TASK */',task))
        frames=[(int(r.split(':')[0]),bytes.fromhex(r.split(':')[1])) for r in rows]
        self.assertFalse(any(f[3] in (3,4,0xf1) for _,f in frames))
        native=[struct.unpack('<6hB',f[6:-2]) for _,f in frames if f[3]==1]
        self.assertEqual(len(native),0) # 缺少校准时内置01不再发送原始计数。
        raw=[(t,struct.unpack('<10i',f[6:-2])) for t,f in frames if f[3]==0xf9]
        self.assertTrue(35<=len(raw)<=60)
        self.assertTrue(all(b[0]-a[0]>=50000 for a,b in zip(raw,raw[1:])))
        self.assertTrue(all(v[2]==4096 and v[9]&1 and not v[9]&4 for _,v in raw))
        self.assertEqual(raw[0][1][9],1)
        self.assertEqual(raw[-1][1][9],9)
        for _,f in frames:
            if f[3]==0xf2:self.assertEqual(struct.unpack('<10i',f[6:-2])[6],0)

    def test_raw9_exact_signed_counts_and_status(self):
        values = (-32768,32767,-1,0,1,2,3,4,5,11)
        frame = reference_frame(0xf9,struct.pack('<10i',*values))
        self.assertEqual(frame[:6],bytes.fromhex('AB DB FE F9 28 00'))
        self.assertEqual(struct.unpack('<10i',frame[6:-2]),values)


if __name__=='__main__': unittest.main(verbosity=2)
