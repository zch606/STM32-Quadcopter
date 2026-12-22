"""J-Link 只读导出、离线解析和固件归档。仅使用 Python 3 标准库。"""
import argparse
import csv
import datetime
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import zlib
from fault_axf import Firmware
import fault_history as history

ROOT = Path(__file__).resolve().parents[1]
STORE = ROOT / "故障日志"
SEALED, LIVE = 0x464C5431, 0x4C495645
TASKS = {1:"Start",2:"PPM",3:"Motor",4:"Sensor",5:"Bluetooth",61:"Timer",62:"Stat",63:"Idle",255:"MSP"}
KINDS = {0:"看门狗运行快照",3:"HardFault",4:"MemManage",5:"BusFault",6:"UsageFault"}
CAUSES = ["BOR","PIN","POR","软件复位","IWDG","WWDG","低功耗"]
BITS = {0:"指令访问违规",1:"数据访问违规",3:"内存出栈错误",4:"内存压栈错误",5:"浮点延迟保存错误",
        8:"取指总线错误",9:"精确总线错误",10:"非精确总线错误",11:"总线出栈错误",12:"总线压栈错误",
        13:"浮点延迟保存总线错误",16:"未定义指令",17:"非法状态",18:"非法异常返回",19:"协处理器不可用",
        24:"未对齐访问",25:"除零"}


def hx(x):
    return f"0x{x:08X}"


def archive(axf, mapping=None):
    fw = Firmware(axf)
    target = STORE / "固件" / ("%d-%08X" % fw.key)
    target.mkdir(parents=True, exist_ok=True)
    dest = target / "firmware.axf"
    if dest.exists() and Firmware(dest).image != fw.image:
        raise ValueError("固件标识冲突")
    if not dest.exists():
        shutil.copy2(axf, dest)
    if mapping:
        shutil.copy2(mapping, target / "firmware.map")
    print(target)


def decode(data, source, firmware):
    w = struct.unpack("<1024I", data)
    live = w[0] == LIVE and source == "RAM"
    if w[0] != SEALED and not live:
        raise ValueError("未提交或非本格式")
    if w[3]!=1 or w[4]^w[7]!=0xffffffff:
        raise ValueError("版本或序号错误")
    if not live and zlib.crc32(data[12:])!=w[1]:
        raise ValueError("CRC32 错误")
    key = (w[8], w[5])
    fw = firmware.get(key)
    reset = w[2] & 65535
    item = dict(来源=source,序号=w[4],类型="实时快照（非原子）" if live else KINDS.get(w[6],"未知"),
                完整性="未封存" if live else "CRC32 通过",固件="%d-%08X"%key,
                符号文件=str(fw.path) if fw else "未匹配，禁止推测源码位置",
                复位=[v for i,v in enumerate(CAUSES) if reset>>i&1] if w[2]>>16==65535-reset else ["未记录或损坏"],
                目标="MotorTest" if w[10] else "Target 1",SystemView=w[9],中断详细记录=w[12],最小记录=w[13],
                最近切换节拍=w[15],最近切换=list(w[16:18]),最近中断号=w[18],最后嵌套=w[19],最大嵌套=w[20],
                TIM2次数=w[21],USART1次数=w[22],SysTick次数=w[23],哨兵破坏已锁存=w[24],
                入口观察到CC1OF次数=w[31],串口接收故障计数=w[70],最近空闲采样节拍=w[71],
                最近调入节拍={TASKS[i]:w[25+i] for i in range(1,6)},栈=[],事件=[])
    if not live and w[6]:
        fields = "R4 R5 R6 R7 R8 R9 R10 R11 EXC_RETURN MSP PSP PRIMASK BASEPRI FAULTMASK CONTROL IPSR CFSR HFSR BFAR MMFAR ICSR SHCSR DFSR AFSR FPCCR"
        regs = dict(zip(fields.split(),map(hx,w[32:57])))
        if not w[48]&0x8000:
            regs["BFAR"]="无效"
        if not w[48]&0x80:
            regs["MMFAR"]="无效"
        item.update(寄存器=regs,NVIC活动位=list(map(hx,w[125:128])),错误位=[v for b,v in BITS.items() if w[48]>>b&1],
                    节拍=w[57],当前任务=TASKS.get(w[58],w[58]),最高就绪优先级=w[59],
                    嵌套=w[60],调度锁=w[61],运行=w[62],当前TCB=hx(w[63]),就绪TCB=hx(w[64]),
                    切换次数=w[65],就绪组=w[66],MSP哨兵=hx(w[67]),微秒=w[68],
                    栈帧范围={1:"只核对 SRAM",2:"已核对所属栈"}.get(w[69],"不可读"))
        if w[69] in (1,2):
            regs.update(zip("R0 R1 R2 R3 R12 LR PC xPSR".split(),map(hx,w[72:80])))
            item["异常前IPSR"]=w[79]&511
            if fw:
                item["PC位置"]=fw.locate(w[78])
                item["LR返回地址"]=fw.locate(w[77])
            if w[48]&0x400 or not w[79]&0x1000000:
                item["提示"]="非精确错误或 xPSR 异常，PC 不能直接归因为故障指令"
    for i in range(80,125,5):
        p,base,size,free,tick=w[i:i+5]
        if tick:
            item["栈"].append(dict(任务=TASKS.get(p,p),栈底=hx(base),字节=size,最小剩余估计=free,采样节拍=tick))
    for n in range(max(0,w[14]-224),w[14]):
        i=128+n%224*4
        seq,time,code,value=w[i:i+4]
        if seq!=n+1:
            continue
        detail=(f"{value>>8} -> {value&255}" if code==1 else f"IPSR={value&65535} depth={value>>16}")
        item["事件"].append([seq,time,{1:"任务切换",2:"中断进入",3:"中断退出"}.get(code,code),detail])
    return item


def report(folder, extra=(), *, capture=False, maintenance=False):
    flash = (folder/"fault_raw.bin").read_bytes()
    files = {k:(folder/k).read_bytes() for k in history.REGIONS if (folder/k).exists()}
    if files.get("fault_raw.bin") != flash:
        raise ValueError("报告生成期间原始数据改变")
    uid = history.identity(files)
    if capture and len(files.get("fault_ram.bin", b"")) != 8192:
        raise ValueError("RAM 采集不完整，未更新历史")
    index = history.History(STORE, uid) if uid and (capture or maintenance) else None
    if capture and index:
        index.recover_verified()
    summary, current, safe = history.classify(flash, index)
    manifest = folder/"capture.json"
    hashes = {k:dict(长度=len(v), SHA256=history.digest(v)) for k,v in files.items()}
    if capture or maintenance:
        if manifest.exists():
            raise ValueError("导出目录已使用，拒绝覆盖原始清单")
    elif manifest.exists():
        try:
            saved = history.unpack(manifest)
            if saved["文件"] != hashes or saved["摘要"]["UID"] != uid:
                raise ValueError()
            summary = saved["摘要"]
        except (OSError, KeyError, TypeError, ValueError):
            summary["提示"] = "清单损坏或原始文件变化，分类不可判定"
    summary["RAM"] = history.ram_state(files.get("fault_ram.bin", b""), flash)
    fw={}
    for path in [*(ROOT/"Objects").glob("**/*.axf"),*(STORE/"固件").glob("*/firmware.axf"),*extra]:
        try:
            image=Firmware(path)
        except (OSError, ValueError, IndexError, struct.error) as error:
            print(f"跳过无法解析的 AXF {path}，{error}")
            continue
        fw[image.key]=image
    records, warnings=[],[]
    for i in range(32):
        data=flash[i*4096:(i+1)*4096]
        if data==b"\xff"*4096:
            continue
        try:
            record = decode(data,f"Flash {i}",fw)
            record["历史分类"] = summary["分类"][str(i)]
            records.append(record)
        except ValueError as error:
            warnings.append(f"槽 {i} 跳过，{error}")
    ram=folder/"fault_ram.bin"
    if ram.exists():
        data=files["fault_ram.bin"]
        if len(data)==8192:
            status=struct.unpack_from("<I",data,4160)[0]
            warnings.append("归档状态："+{0:"无待写",1:"成功",2:"已满，保留 RAM 证据",3:"写入失败",4:"记录校验失败",5:"芯片不匹配"}.get(status,"未知"))
            try:
                records.append(decode(data[:4096],"RAM",fw))
            except ValueError as error:
                warnings.append(f"RAM {error}")
        else:
            warnings.append("RAM 文件长度不符")
    def pretty(data):
        return json.dumps(data,ensure_ascii=False,indent=2)
    (folder/"fault_report.json").write_text(pretty(dict(摘要=summary,说明=warnings,记录=records)),encoding="utf-8")
    (folder/"firmware_info.json").write_text(pretty({r["固件"]:r["符号文件"] for r in records}),encoding="utf-8")
    cap = summary["容量"]
    text=[f"UID {uid or '未知'}  周期 {summary['周期']}  RAM {summary['RAM']}",
          "Flash 128 KiB  已用 {已用}/{总槽} ({使用率})  有效 {有效}  无效占用 {无效占用}  剩余 {剩余} 槽 ({剩余KiB} KiB)".format(**cap),
          "  ".join(f"{k} {summary['数量'][k]}" for k in history.LABELS)]
    if not cap["剩余"]:
        text.append("警告：日志已满，下一次归档将失败。请先完整备份。")
    if summary["提示"]:
        text.append(summary["提示"])
    text.extend(warnings)
    text.extend(f"[{r['历史分类']}] {r['来源']}  #{r['序号']}  {r['类型']}  {r['固件']}"
                for r in records if "历史分类" in r)
    print(*text, folder, sep="\n")
    with (folder/"fault_events.csv").open("w",newline="",encoding="utf-8") as out:
        writer=csv.writer(out)
        writer.writerow(["来源","记录","事件序号","TIM5微秒","类别","内容"])
        for r in records:
            text.append(pretty({k:v for k,v in r.items() if k!="事件"}))
            for row in r["事件"]:
                writer.writerow([r["来源"],r["序号"],*row])
    (folder/"fault_report.txt").write_text("\n".join(text),encoding="utf-8")
    if capture or maintenance:
        history.atomic(manifest, history.envelope(dict(文件=hashes, 摘要=summary,
            读取时间=datetime.datetime.now().astimezone().isoformat(), 维护备份=maintenance)))
        if capture and safe:
            index.commit(current, folder.name)
    return records

def commander(exe=None):
    if not exe:
        base=Path(os.environ.get("ProgramFiles",r"C:\Program Files"))/"SEGGER"
        paths=sorted(base.glob("JLink*/JLink.exe"))
        if not paths:
            raise FileNotFoundError("找不到 SEGGER JLink.exe，请用 --jlink 指定")
        exe=paths[-1]
    exe=Path(exe).resolve()
    if exe.name.lower()!="jlink.exe" or "java" in str(exe).lower():
        raise ValueError("需要 SEGGER J-Link Commander")
    return exe.resolve()


def read_jlink(exe):
    exe = commander(exe)
    folder=STORE/datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    folder.mkdir(parents=True)
    (folder/"read.jlink").write_text(
        "".join(f"SaveBin {name} 0x{addr:08X} 0x{length:X}\n"
                for name,(addr,length) in history.REGIONS.items())+"Exit\n",
        encoding="ascii")
    with (folder/"jlink.txt").open("wb") as out:
        result=subprocess.run([str(exe),"-NoGui","1","-Device","STM32F401RE","-If","SWD",
            "-Speed","1000","-AutoConnect","1","-ExitOnError","1","-CommandFile","read.jlink"],
            cwd=folder,stdout=out,stderr=subprocess.STDOUT,timeout=45)
    if result.returncode or not (folder/"fault_raw.bin").exists():
        raise RuntimeError(f"读取失败，检查 {folder/'jlink.txt'}，禁止解锁或擦除")
    return folder


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    commands=parser.add_subparsers(dest="action",required=True)
    save=commands.add_parser("archive",help="归档已构建 AXF 和 MAP")
    save.add_argument("axf",type=Path)
    save.add_argument("--map",type=Path)
    read=commands.add_parser("read",help="仅限已断开动力与执行器的板卡")
    read.add_argument("--jlink",type=Path)
    parse=commands.add_parser("parse",help="重新解析已有的导出目录")
    parse.add_argument("folder",type=Path)
    parse.add_argument("--axf",type=Path,action="append",default=[])
    args=parser.parse_args()
    if args.action=="archive":
        archive(args.axf,args.map)
    elif args.action=="parse":
        report(args.folder,args.axf)
    else:
        with history.exclusive(STORE):
            report(read_jlink(args.jlink), capture=True)
