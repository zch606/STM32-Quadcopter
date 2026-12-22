"""离线提取真实蓝牙参数核心及Sensor采用代码；独立字节向量，不打开COM。"""
import struct
import unittest
import subprocess
import tempfile
from pathlib import Path

from ano_telemetry_test import ROOT, GCC, compile_run, section


def frame(identifier, data, address=0xdb, sender=0xfe):
    """独立金标准，按位置权重计算附加校验。"""
    data = struct.pack('<BBBBH',0xab,sender,address,identifier,len(data)) + data
    return data + bytes([sum(data) & 255,
                         sum((len(data)-i)*b for i,b in enumerate(data)) & 255])


def reply(identifier, data):
    return frame(identifier,data,0xfe,0xdb)


BETA = 0


def read(identifier=BETA):
    return frame(0xe0,struct.pack('<BH',2,identifier))


def write(value, identifier=BETA, address=0xdb):
    return frame(0xe1,struct.pack('<Hi',identifier,value),address)


PREFIX = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "attitude.h"
#define FC_HOST_TEST 1
#define BLUETOOTH_RX_BUFFER_SIZE 128
#define BLUETOOTH_RX_FAULT_UART 2u
#define BLUETOOTH_RX_FAULT_OVERFLOW 1u
#define OS_CRITICAL_METHOD 0
static unsigned critical;
#define OS_ENTER_CRITICAL() (++critical)
#define OS_EXIT_CRITICAL() (--critical)
static uint8_t tx[8192]; static unsigned tx_used;
static void Bluetooth_SendByte(uint8_t b) {
    assert(!critical && tx_used < sizeof(tx)); tx[tx_used++] = b;
}
'''


HELPERS = r'''
static AttitudeContext g_attitude;
static uint32_t now;
static void inject(const char *hex) {
    unsigned b;
    while (*hex) {
        assert(sscanf(hex,"%2x",&b)==1); Bluetooth_ReceiveFromIsr((uint8_t)b,0); hex+=2;
    }
}
static void poll(void) { Bluetooth_AnoParameterPoll(now); assert(!critical); }
static void dump(void) {
    unsigned i; for(i=0;i<tx_used;i++) printf("%02X",tx[i]); puts(""); tx_used=0;
}
static void apply(void) {
    int32_t requested_beta;
    uint8_t bias_visible = 0u;
    /* ACTUAL_APPLY */
    (void)bias_visible;
}
'''


def source(main):
    task = (ROOT / 'User/task.c').read_text(encoding='utf-8')
    apply = task[task.index('        if (Bluetooth_AnoTakeBeta('):]
    apply = apply[:apply.index('        hmc_status =')]
    # 使用真实Sensor代码，不另写一次beta赋值逻辑。
    return (PREFIX +
            section('User/bluetooth.h','/* ATTITUDE_WIRE_TYPES_BEGIN','/* ATTITUDE_WIRE_TYPES_END') +
            section('User/bluetooth.c','/* ATTITUDE_WIRE_ENCODER_BEGIN','/* ATTITUDE_WIRE_ENCODER_END') +
            section('User/bluetooth.h', '/* ANO_PARAMETER_TYPES_BEGIN', '/* ANO_PARAMETER_TYPES_END') +
            section('User/bluetooth.c', 'static volatile uint16_t rx_head', 'void USART1_Init') +
            section('User/bluetooth.c', '/* ISR接收核心', '/* 按SR后DR') +
            section('User/bluetooth.c', 'uint8_t Bluetooth_ReadByte(', '/* ANO_PARAMETER_CORE_BEGIN') +
            section('User/bluetooth.c', '/* ANO_PARAMETER_CORE_BEGIN', '/* ANO_PARAMETER_CORE_END') +
            (ROOT / 'User/attitude.c').read_text(encoding='utf-8') +
            HELPERS.replace('/* ACTUAL_APPLY */', apply) +
            'int main(void) {\n'
            '(void)sizeof(&inject); (void)sizeof(&poll); (void)sizeof(&dump); (void)sizeof(&apply);\n' +
            main + '\nreturn 0; }')


def decode_many(rows):
    result = []
    for row in rows:
        data = bytes.fromhex(row)
        while data:
            n = int.from_bytes(data[4:6],"little") + 8
            current, data = data[:n], data[n:]
            assert current == reply(current[3], current[6:-2])
            result.append(current)
    return result


class BetaTest(unittest.TestCase):
    def test_retired_commands_are_inert(self):
        # 数字、旧维护命令不得修改正式参数。已退役的编号按未知参数返回。
        rows = compile_run(source(f'''
    BluetoothCtrlCommand cmd;
    inject("31320d0a"); poll(); now+=220000; poll();
    inject("4d54205354415455530d0a"); poll();
    assert(!tx_used && !Bluetooth_CtrlTakeCommand(&cmd));
    inject("{write(1, 0x7f02).hex()}"); poll(); dump();
    assert(!s_ano_beta.state && !s_ano_bias.state && !Bluetooth_CtrlTakeCommand(&cmd));
    inject("{write(200).hex()}"); poll(); assert(s_ano_beta.state == 1);
    '''))
        self.assertEqual(decode_many(rows), [])

    def test_bias_switch_adoption_idempotence_invalid_and_query(self):
        bias = 1
        w = write(1,bias)
        rows = compile_run(source(f'''
    AttitudeContext before;
    assert(Attitude_Reset(&g_attitude,.05f));
    {{float a[3]={{0,0,SENSOR_GRAVITY_MPS2}};
      assert(Attitude_InitFromAccel(&g_attitude,a,1,10000));}}
    before=g_attitude;
    inject("{read(bias).hex()}"); poll(); dump();
    inject("{w.hex()}"); poll(); assert(!tx_used && s_ano_bias.state==1);
    inject("{read(bias).hex()}"); poll(); dump();
    apply(); assert(g_attitude.bias.enabled && s_ano_bias.state==3);
    assert(!memcmp(&before.output,&g_attitude.output,sizeof(before.output)));
    poll(); dump();
    g_attitude.bias.residual_radps[0]=.001f;
    inject("{w.hex()}"); poll(); apply(); poll(); dump();
    assert(g_attitude.bias.residual_radps[0]==.001f);
    inject("{write(2,bias).hex()}"); poll(); dump();
    inject("{write(-1,bias).hex()}"); poll(); dump();
    assert(!s_ano_bias.state && g_attitude.bias.enabled);
    inject("{write(0,bias).hex()}"); poll(); apply(); poll(); dump();
    assert(!g_attitude.bias.enabled && g_attitude.bias.residual_radps[0]==0);
    assert(g_attitude.beta==.05f && !s_ano_beta.state);
'''))
        packets=decode_many(rows)
        values=[struct.unpack('<Hi',p[6:-2]) for p in packets if p[3]==0xe1]
        self.assertEqual(values,[(bias,v) for v in (0,0,1,1,1,1,0)])
        self.assertEqual(sum(p[3]==0 for p in packets),3)

    def test_read_apply_ack_and_real_attitude_continuity(self):
        w = write(200)
        rows = compile_run(source(f'''
    AttitudeContext before, expected;
    SensorMpuSample sample = {{0}};
    assert(Attitude_Reset(&g_attitude, ATTITUDE_DEFAULT_BETA));
    {{ float a[3]={{0,-1,9.7f}};
       assert(Attitude_InitFromAccel(&g_attitude,a,22,10000)); }}
    before=g_attitude;
    inject("{read().hex()}"); poll(); dump();
    inject("{w.hex()}"); poll(); assert(!tx_used);
    assert(s_ano_beta.state==1 && s_ano_beta.active==500);
    /* 采用前回读仍是旧值，不把收包当成生效。 */
    inject("{read().hex()}"); poll(); dump();
    apply(); assert(s_ano_beta.state==3 && s_ano_beta.active==200);
    before.beta=g_attitude.beta;
    assert(!memcmp(&before,&g_attitude,sizeof(before)));
    assert(fabsf(g_attitude.beta-.02f)<1e-7f);
    poll(); dump();
    inject("{read().hex()}"); poll(); dump();
    expected=g_attitude;
    sample.valid=1; sample.accel_mps2[2]=SENSOR_GRAVITY_MPS2;
    sample.gyro_radps[0]=.1f;
    assert(Attitude_Update(&g_attitude,&sample,23,20000));
    assert(Attitude_Update(&expected,&sample,23,20000));
    assert(!memcmp(&expected,&g_attitude,sizeof(expected)));
    assert(g_attitude.output.input_sequence==23 && g_attitude.output.dt_s>.009f);
'''))
        self.assertEqual(decode_many(rows), [
            reply(0xe1, struct.pack('<Hi', BETA, 500)),
            reply(0xe1, struct.pack('<Hi', BETA, 500)),
            reply(0, bytes([0xe1, *w[-2:]])),
            reply(0xe1, struct.pack('<Hi', BETA, 200)),
            reply(0xe1, struct.pack('<Hi', BETA, 200))])

    def test_fragmentation_concatenation_and_checksum_noise(self):
        r = read()
        bad = bytearray(write(1000)); bad[-1] ^= 1
        rows = compile_run(source(f'''
    unsigned i;
    inject("{r[:3].hex()}"); poll(); assert(!tx_used);
    now+=3000;
    inject("{r[3:].hex()}"); poll(); dump();
    inject("{(bytes(bad)+r+r).hex()}");
    poll(); dump(); poll(); dump(); assert(!s_ano_beta.state);
    /* AB作为参数载荷的一部分，不应被当成第二个帧头打断。 */
    inject("{write(171).hex()}"); poll(); apply(); poll(); dump();
    for(i=0;i<3000;i++) {{ Bluetooth_ReceiveFromIsr((uint8_t)(i*17),0); poll(); }}
    assert(!s_ano_beta.state); assert(s_ano_beta.active==171);
'''))
        parsed = decode_many(rows)
        self.assertEqual(len(parsed), 5)
        self.assertEqual(parsed[:3], [reply(0xe1, struct.pack('<Hi', BETA, 500))]*3)
        self.assertEqual(parsed[-1], reply(0xe1, struct.pack('<Hi', BETA, 171)))

    def test_reject_unknown_address_lengths_and_range(self):
        commands = [write(-1), write(10001), write(-(2**31)),
                    write(2**31-1), write(1000, 1234), write(1000, address=0xaf),
                    frame(0xe2, struct.pack('<Hi', BETA, 1000)+b'\0\0\0\0'),
                    frame(0xe1, b'\x01')]
        main = ''.join(f'inject("{b.hex()}"); poll();\n' for b in commands)
        rows = compile_run(source(main + '''
    assert(!s_ano_beta.state && s_ano_beta.active==500); dump();
'''))
        parsed = decode_many(rows)
        self.assertEqual(parsed, [reply(0xe1,struct.pack('<Hi',0,500))]*4)

    def test_discovery_and_parameter_table(self):
        commands = [frame(0xe0,struct.pack('<BH',cmd,i),0xff)
                    for cmd,i in [(0,0),(1,0),(3,0),(3,1),(3,2),(2,2),(16,0xab)]]
        rows = compile_run(source(''.join(f'inject("{b.hex()}"); poll(); dump();\n' for b in commands)))
        self.assertEqual(decode_many(rows),[
            reply(0xe3,struct.pack('<B4H',0xdb,0,0,0,8)+b'F401RE'),
            reply(0xe0,b'\x01\x02\x00'),
            reply(0xe2,struct.pack('<HBii20s',0,5,0,10000,b'Beta_x10000')+b'RAM: beta x 10000'),
            reply(0xe2,struct.pack('<HBii20s',1,5,0,1,b'BiasComp')+b'RAM: 0 off, 1 on')])

    def test_no_nested_commands_or_broadcast_write(self):
        cmd = b'\nCTRL YAW AP=0 KP=1 KI=0 KD=0\n'
        hostile = [frame(0xc0,cmd+write(321)), write(1,address=255),
                   frame(0xe1,write(321)[6:-2],sender=0x80),
                   bytes.fromhex('abfedbe1ffff')+cmd+write(400),
                   bytes.fromhex('aaff')+cmd+write(400)]
        main = 'BluetoothCtrlCommand c;\n'
        for data in hostile:
            main += f'inject("{data.hex()}"); poll(); poll(); poll(); now+=210000; poll();\n'
            main += 'assert(!Bluetooth_CtrlTakeCommand(&c) && !s_ano_beta.state && !tx_used);\n'
        main += f'inject("{read().hex()}"); poll(); dump();'
        self.assertEqual(decode_many(compile_run(source(main))),[reply(0xe1,struct.pack('<Hi',0,500))])

    def test_pending_duplicate_and_endpoints(self):
        rows = compile_run(source(f'''
    inject("{write(200).hex()}"); poll();
    inject("{write(1000).hex()}"); poll();
    assert(s_ano_beta.pending==200 && !tx_used);
    {{ int32_t value; assert(Bluetooth_AnoTakeBeta(&value) && value==200);
       assert(!Bluetooth_AnoTakeBeta(&value));
       Bluetooth_AnoBetaApplied(1000); assert(s_ano_beta.state==2);
       Bluetooth_AnoBetaApplied(200); }}
    poll(); dump();
    /* ACK丢失后重发相同值，结果幂等、可再次确认。 */
    inject("{write(200).hex()}"); poll(); apply(); poll(); dump();
    inject("{write(0).hex()}"); poll(); apply(); poll(); dump();
    assert(g_attitude.beta==0);
    inject("{write(10000).hex()}"); poll(); apply(); poll(); dump();
    assert(g_attitude.beta==1);
    inject("{write(500).hex()}"); poll(); apply(); poll(); dump();
    assert(fabsf(g_attitude.beta-ATTITUDE_DEFAULT_BETA)<1e-7f);
'''))
        parsed = decode_many(rows)
        self.assertEqual(len(parsed), 10)
        self.assertEqual([struct.unpack('<Hi', parsed[i][6:-2])[1] for i in (1,3,5,7,9)],
                         [200,200,0,10000,500])

    def test_burst_queries_one_reply_per_poll(self):
        request = frame(0xe0,b'\x02\x00\x00')
        rows = compile_run(source(f'''
    unsigned i;
    inject("{(request*11).hex()}");
    for (i=0; i<11; ++i) {{
        poll(); assert(tx_used==14 && !s_rx_faults); dump(); now+=2000;
    }}
    poll(); assert(!tx_used && rx_head==rx_tail);
'''))
        self.assertEqual(decode_many(rows),[reply(0xe1,struct.pack('<Hi',0,500))]*11)

    def test_uart_loss_cannot_activate_trailing_commands(self):
        line = b'\nCTRL YAW AP=0 KP=1 KI=0 KD=0\n'
        rows = compile_run(source(f'''
    BluetoothCtrlCommand c;
    inject("abfedbe10600"); poll();
    Bluetooth_ReceiveFromIsr(0,1); poll();
    inject("{(line+write(321)).hex()}"); poll(); poll();
    assert(!s_ano_beta.state && !tx_used && !Bluetooth_CtrlTakeCommand(&c));
    now+=200000u;
    inject("{read().hex()}"); poll(); dump();
'''))
        self.assertEqual(decode_many(rows),[reply(0xe1,struct.pack('<Hi',0,500))])

    def test_timeout_wrap_uart_and_ring_overflow_recovery(self):
        w = write(200)
        rows = compile_run(source(f'''
    unsigned i;
    now=0xfffffff0u;
    inject("{w[:5].hex()}"); poll(); now+=100000u;
    inject("{w[5:].hex()}"); poll(); assert(!s_ano_beta.state);
    inject("{w[:5].hex()}"); poll(); Bluetooth_ReceiveFromIsr(0,1);
    inject("{w[5:].hex()}"); poll(); assert(!s_ano_beta.state && !s_rx_faults);
    for(i=0;i<2000;i++) Bluetooth_ReceiveFromIsr(0xaa,0);
    assert(s_rx_faults); poll(); assert(!s_rx_faults && rx_head==rx_tail);
    assert(!s_ano_beta.state && s_rx_fault_count==2);
    now+=200000u; poll();
    now=0xfffffff0u;
    inject("{w[:6].hex()}"); poll(); now+=2000u;
    inject("{w[6:].hex()}"); poll(); apply(); poll(); dump();
    assert(s_ano_beta.active==200 && !s_ano_beta.state);
'''))
        self.assertEqual(len(decode_many(rows)), 2)

    def test_sensor_update_boundary_and_existing_compilation(self):
        task = (ROOT / 'User/task.c').read_text(encoding='utf-8')
        sensor = task[task.index('void Task_Sensor_Read(void *p_arg)\n{'):]
        sensor = sensor[:sensor.index('void Task_Motor_Control(void *p_arg)\n{')]
        self.assertLess(sensor.index('Bluetooth_AnoTakeBeta'), sensor.index('Attitude_Update'))
        block = sensor[sensor.index('if (Bluetooth_AnoTakeBeta'):sensor.index('Attitude_Update')]
        self.assertNotIn('Attitude_Reset(', block)
        self.assertNotIn('Motor_', block)
        self.assertIn('Attitude_Update9(', sensor)

    def test_actual_sensor_loop_applies_once_without_reinitializing(self):
        task = (ROOT / 'User/task.c').read_text(encoding='utf-8')
        types = section('User/hw290b.h','typedef enum {','/* HW290B_TYPES_END') + \
            section('User/task.h','typedef struct {','extern SensorData_t')
        sensor = section('User/task.c','static void Task_UpdateHmcSnapshot',
                         'void Task_Motor_Control(void *p_arg)\n{')
        fixture = (ROOT / 'helloagents/tests/attitude_integration_test.c').read_text(encoding='utf-8')
        adapter = r'''
static int32_t g_bias_wire[10];
static uint8_t g_bias_diag_visible;
static unsigned bias_count;
static AttitudeSnapshot before_bias;
static uint8_t Bluetooth_AnoTakeBiasComp(int32_t *enabled) {
    if(reads!=430 && reads!=460) return 0;
    before_bias=g_attitude.output; *enabled=(reads==430); return 1;
}
static void Bluetooth_AnoBiasCompApplied(int32_t enabled) {
    assert(enabled==(reads==430) && g_attitude.bias.enabled==enabled);
    assert(!memcmp(&before_bias,&g_attitude.output,sizeof(before_bias))); bias_count++;
}
static unsigned beta_count;
static AttitudeContext before_beta;
static uint8_t Bluetooth_AnoTakeBeta(int32_t *value) {
    if(reads!=420) return 0;
    assert(g_attitude.output.input_sequence==419 && g_attitude.output.valid);
    before_beta=g_attitude; *value=200; return 1;
}
static void Bluetooth_AnoBetaApplied(int32_t value) {
    assert(value==200 && fabsf(g_attitude.beta-.02f)<1e-7f);
    before_beta.beta=g_attitude.beta;
    assert(!memcmp(&before_beta,&g_attitude,sizeof(before_beta))); beta_count++;
}
'''
        fixture = '#define BLUETOOTH_ANO_BETA_SCALE 10000u\n' + fixture
        fixture = fixture.replace('/* ACTUAL_TYPES */',types).replace('/* ACTUAL_SENSOR */',adapter+sensor)
        fixture = fixture.replace('assert(tickets==500', 'assert(beta_count==1 && g_attitude.beta==.02f && bias_count==2 && g_bias_diag_visible);\n    assert(!g_attitude.bias.enabled && !g_attitude.bias.residual_radps[0]);\n    assert(tickets==500')
        with tempfile.TemporaryDirectory(prefix='beta_sensor_') as directory:
            exe = str(Path(directory)/'sensor.exe')
            built = subprocess.run([GCC,'-std=c99','-Wall','-Wextra','-Werror','-O2',
                '-I',str(ROOT/'User'),'-x','c','-','-x','none',
                *[str(ROOT/'User'/f'{name}.c') for name in ('attitude','sensor_process','sensor_health_filter')],
                '-lm','-o',exe],input=fixture.encode('utf-8'),capture_output=True)
            self.assertEqual(built.returncode,0,built.stderr.decode('utf-8',errors='replace'))
            run = subprocess.run([exe],capture_output=True)
            self.assertEqual(run.returncode,0,run.stderr.decode('utf-8',errors='replace'))

if __name__ == '__main__':
    unittest.main(verbosity=2)
