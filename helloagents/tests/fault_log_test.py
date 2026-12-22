"""主机编译生产归档函数，模拟 Flash 单向写入和中途失败，不连接设备。"""
import struct
import subprocess
import sys
import tempfile
from pathlib import Path
root = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/"tools"))
from fault_log import Firmware, report, decode, read_jlink
from unittest.mock import patch
import zlib

source=(root/"User/fault_log.c").read_text(encoding="utf-8")
body=source[source.index("#define LIVE"):source.index("/* 事件：")]
body=body.replace("0x08060000u","((uintptr_t)flash)").replace("(uint32_t)&d[i]","(uintptr_t)&d[i]")
body=body.replace("*(volatile uint16_t *)0x1FFF7A22u","device_size").replace("(DBGMCU->IDCODE & 0xfffu)","0x433u")
body=body.replace("(uint32_t)&Load$$LR$$LR_IROM1$$Length","9").replace("(const void *)0x08000000u",'"123456789"')
body=body[:body.index("__attribute__")]+body[body.index("static volatile uint32_t rec"):]
body=body[:body.index("static const uint8_t prios")]+body[body.index("static uint32_t crc"):]
src=r'''
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define __DSB()
#define __DMB()
#define FLASH_COMPLETE 1
#define FLASH_ClearFlag(x) ((void)0)
#define OS_TRACE_EN 1
#define BSP_RESET_CAUSE_IWDG 16
#define BSP_RESET_CAUSE_WWDG 32
#define BSP_RESET_CAUSE_POR 4
#define BSP_RESET_CAUSE_BOR 1
static uint32_t flash[32768];
static int device_size=512, unlocked, writes, fail=-1;
static void FLASH_Unlock(void){assert(!unlocked); unlocked=1;}
static void FLASH_Lock(void){assert(unlocked); unlocked=0;}
static int FLASH_ProgramByte(uintptr_t addr, uint8_t value){
    uint8_t *p=(uint8_t*)addr;
    assert(unlocked && addr>=(uintptr_t)flash && addr<(uintptr_t)(flash+32768) && *p==255);
    if(writes++==fail)return 0;
    *p=value; return 1;
}
''' + body + r'''
static void boot(unsigned reset){ active=0; fault_archive_status=0; Fault_Boot(reset); assert(!unlocked); }
int main(void){
    int before;
    memset(flash,255,sizeof flash);
    device_size=256; boot(4); assert(!active && !writes && fault_archive_status==5);
    device_size=512; boot(4); assert(active && !writes && rec[5]==0xcbf43926);
    boot(4|16); assert(!writes);
    rec[6]=3; rec[69]=2; rec[78]=0x08003300; rec[79]=0x01000000; rec[48]=0x8200;
    rec[14]=225; rec[128]=225; rec[130]=1; rec[131]=0x203;
    seal(); rec[100]^=1; boot(16); assert(!active && !writes && fault_archive_status==4);
    rec[100]^=1;
    fail=100; boot(16); assert(!active && fault_archive_status==3 && flash[0]!=SEALED);
    fail=-1; boot(8); assert(active && fault_archive_status==1 && flash[1024]==SEALED);
    before=writes;
    memcpy((void*)rec,flash+1024,4096); boot(8);
    assert(writes==before && active && fault_archive_status==1);
    rec[19]=2; boot(16); assert(flash[2048]==SEALED && active);
    FILE *f=fopen("fault_raw.bin","wb"); assert(f); fwrite(flash,1,sizeof flash,f); fclose(f);
    memset(flash,0,sizeof flash); before=writes; boot(16);
    assert(fault_archive_status==2 && !active && writes==before && rec[0]==SEALED);
    return 0;
}
'''
with tempfile.TemporaryDirectory() as t:
    d=Path(t)
    exe=d/"test.exe"
    subprocess.run(["gcc","-O2","-std=c99","-x","c","-","-o",exe],
                   input=src,encoding="utf-8",check=True)
    subprocess.run([exe],check=True,cwd=t)
    rs=report(d)
    assert len(rs)==2 and rs[0]["类型"]=="HardFault" and rs[0]["复位"]==["IWDG"]
    assert rs[0]["事件"]==[[225,0,"任务切换","2 -> 3"]]
    assert rs[1]["最后嵌套"]==2 and "寄存器" not in rs[1]
    bad=bytearray((d/"fault_raw.bin").read_bytes()[4096:8192])
    bad[90]^=1
    try:
        decode(bad,"Flash",{})
        raise AssertionError("未拒绝损坏记录")
    except ValueError:
        pass
    for path in sys.argv[1:]:
        fw=Firmware(path)
        addresses=struct.unpack_from("<4I",fw.image,12)
        assert len(set(addresses))==1 and addresses[0]&1
        assert "fault_entry.s" in fw.locate(addresses[0])
        pc=next(a for a,n,name in fw.functions if name=="Fault_Capture")
        assert "fault_log.c" in fw.locate(pc+4)
        vector=bytearray((d/"fault_raw.bin").read_bytes()[4096:8192])
        struct.pack_into("<I",vector,5*4,fw.key[1])
        struct.pack_into("<I",vector,8*4,fw.key[0])
        struct.pack_into("<I",vector,78*4,pc+4)
        struct.pack_into("<I",vector,4,zlib.crc32(vector[12:]))
        assert "Fault_Capture" in decode(vector,"Flash",{fw.key:fw})["PC位置"]
        assert "PC位置" not in decode(vector,"Flash",{})
        print(path,fw.key,fw.locate(pc+4))
    def fake_probe(command, cwd, **kwargs):
        assert "STM32F401RE" in command and "SWD" in command
        assert (cwd/"read.jlink").read_text().splitlines()==[
            "SaveBin fault_raw.bin 0x08060000 0x20000",
            "SaveBin fault_ram.bin 0x20016000 0x2000",
            "SaveBin uid.bin 0x1FFF7A10 0xC","SaveBin chip.bin 0xE0042000 0x4",
            "SaveBin size.bin 0x1FFF7A22 0x2","Exit"]
        (cwd/"fault_raw.bin").write_bytes((d/"fault_raw.bin").read_bytes())
        (cwd/"fault_ram.bin").write_bytes(bytes(8192))
        (cwd/"uid.bin").write_bytes(bytes(range(12)))
        (cwd/"chip.bin").write_bytes(struct.pack("<I",0x433))
        (cwd/"size.bin").write_bytes(struct.pack("<H",512))
        return subprocess.CompletedProcess(command,0)
    with patch("fault_log.STORE",d), patch("fault_log.subprocess.run",fake_probe):
        out=read_jlink(d/"JLink.exe")
        assert [r["历史分类"] for r in report(out,capture=True)]==["首次发现"]*2
        assert [r["历史分类"] for r in report(out)]==["首次发现"]*2
        assert [r["历史分类"] for r in report(read_jlink(d/"JLink.exe"),capture=True)]==["历史"]*2
        for name in ("fault_report.txt","fault_report.json","fault_events.csv","firmware_info.json"):
            assert (out/name).stat().st_size>0
print("PASS")
