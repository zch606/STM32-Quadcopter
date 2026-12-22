"""单独的日志维护入口。禁止批量、静默、任意地址及全片擦除。"""
import datetime
from pathlib import Path
import os
import queue
import re
import struct
import subprocess
import sys
import threading
import time

import fault_history as hist
import fault_log as log

APP = "application.bin"
REGIONS = {**hist.REGIONS, APP: (0x08000000, 0x60000)}
ERASE = "Erase 0x08060000 0x0807FFFF noreset"


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


class Commander:
    """在一个进程内逐条等待 Commander 提示符。意外提示、超时和断线一律中止。"""
    def __init__(self, directory):
        self.directory = directory
        self.proc = None
        self.serial = None
        self.counter = 0
        self.output = queue.Queue()
        self.halted = False
        self.sent = False

    def start(self):
        exe = log.commander()
        self.proc = subprocess.Popen([str(exe), "-NoGui", "1", "-Device", "STM32F401RE",
            "-If", "SWD", "-Speed", "1000", "-AutoConnect", "1", "-ExitOnError", "1"],
            cwd=self.directory, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, bufsize=0)
        threading.Thread(target=self._pump, daemon=True).start()
        banner = self._exchange(None)
        serial = re.findall(r"S/N:\s*(\d+)", banner)
        require(len(serial) == 1 and int(serial[0]), "无法确认唯一探针序列号")
        self.serial = serial[0]
        self.check_probe()
        # V9.38 的简短帮助省略 noreset，另核对程序内置的完整语法。
        self.version_ok = (bool(re.search(r"Commander V9\.38(?:\s|$)", banner))
                           and b"Syntax: erase [<SAddr>, <EAddr>] [, <noreset | reset>]"
                           in exe.read_bytes())
        print("探针序列号", self.serial)

    def _pump(self):
        try:
            while True:
                data = self.proc.stdout.read(4096)
                if not data:
                    break
                self.output.put(data)
        finally:
            self.output.put(None)

    def _exchange(self, command):
        require(self.proc.poll() is None, "探针进程已退出")
        if command:
            line = (command + "\n").encode("ascii")
            require(self.proc.stdin.write(line) == len(line), "命令写入不完整")
        result = bytearray()
        deadline = time.monotonic() + 45
        with (self.directory/"jlink.txt").open("ab") as stream:
            if command:
                stream.write(b"\n>> " + line)
            while not result.rstrip().endswith(b"J-Link>"):
                try:
                    chunk = self.output.get(timeout=max(0, deadline-time.monotonic()))
                except queue.Empty as exc:
                    raise RuntimeError("等待探针响应超时") from exc
                require(chunk, "会话中断，检查 jlink.txt")
                stream.write(chunk)
                result.extend(chunk)
                require(len(result) < 2**20 and time.monotonic() <= deadline, "异常探针响应")
        reply = result.decode("utf-8", "replace")
        require(not re.search(r"error|fail|unlock|unsecure|protected|disconnect|cannot|"
                              r"could not|unknown command|warning|timed out|reconnect|"
                              r"resetting|reset detected|mass erase|erase all", reply, re.I),
                "探针报告异常，请检查 jlink.txt，禁止解锁")
        return reply

    def check_probe(self):
        response = self._exchange("ShowEmuList USB")
        require(re.findall(r"Connection:\s*USB,\s*Serial number:\s*(\d+)", response)
                == [self.serial], "仅允许一支与当前会话一致的 USB 探针")

    def read(self, address, length):
        self.counter += 1
        path = self.directory / f"sample_{self.counter:04d}.bin"
        require(not path.exists(), "读取目标文件已存在")
        self._exchange(f"SaveBin {path.name} 0x{address:08X} 0x{length:X}")
        data = path.read_bytes()
        require(len(data) == length, "探针返回数据不完整")
        return data

    def ready(self):
        require(self.version_ok, "仅允许已核对语法的 Commander V9.38，已完成备份")
        self.check_probe()
        # 只观察寄存器，不写调试冻结位。当前工程启用 IWDG 调试暂停。
        require(int.from_bytes(self.read(0xE0042008, 4), "little") & (1 << 12),
                "IWDG 未配置调试暂停，禁止维护")

    def halt(self):
        self.halted = True
        self._exchange("Halt")
        self.check_halt(initial=True)

    def check_halt(self, initial=False):
        status = int.from_bytes(self.read(0xE000EDF0, 4), "little")
        require(status & (1 << 17) and (initial or not status & (1 << 25)),
                "CPU 未暂停或发生复位")

    def erase_log(self):
        require(self.halted and not self.sent, "擦除状态异常")
        self.check_probe()
        self.check_halt()
        self.sent = True
        result = self._exchange(ERASE)
        require("Erasing selected range" in result and "Erasing done" in result
                and "Erasing device" not in result, "未确认范围擦除响应")

    def close(self):
        if self.proc:
            if self.proc.poll() is None:
                try:
                    self.proc.stdin.write(b"Exit\n")
                    self.proc.wait(timeout=3)
                except (OSError, subprocess.TimeoutExpired):
                    self.proc.kill()
                    self.proc.wait()
            self.proc.stdin.close()
            self.proc.stdout.close()
        if self.halted:
            print("已请求暂停 CPU，未发送运行或复位指令。断开探针后请在无动力条件下核实板卡状态。")


def snapshot(probe):
    result = {name:probe.read(addr, length) for name,(addr,length) in REGIONS.items()}
    require(all(len(result[name]) == size for name,(_,size) in REGIONS.items()), "读取长度异常")
    return result


def check_layout(image):
    """仅接受项目 AXF 加载段完全匹配、MAP 边界和入口一致的组合。"""
    pairs = [(log.ROOT/"Objects/project8.axf", log.ROOT/"Listings/project8.map")]
    pairs.extend((p,p.with_suffix(".map")) for p in (log.STORE/"固件").glob("*/firmware.axf"))
    for axf, mapping in pairs:
        if not axf.is_file() or not mapping.is_file():
            continue
        try:
            fw = log.Firmware(axf)
            text = mapping.read_text(encoding="utf-8", errors="replace")
            vectors = struct.unpack_from("<4I", fw.image, 12)
        except (ValueError, OSError, IndexError, struct.error):
            continue
        if (not image.startswith(fw.image) or len(set(vectors)) != 1 or not vectors[0] & 1
                or "fault_entry.s" not in fw.locate(vectors[0])):
            continue
        patterns = [
            r"Load Region LR_IROM1 \(Base: 0x08000000, Size: 0x\w+, Max: 0x00060000,",
            r"Execution Region FAULT_RAM \(Exec base: 0x20016000, .*Size: 0x00002000, Max: 0x00002000, ABSOLUTE, UNINIT\)",
            rf"Load\$\$LR\$\$LR_IROM1\$\$Length\s+0x{len(fw.image):08x}\s",
            rf"HardFault_Handler\s+0x{vectors[0]:08x}\s",
        ]
        if all(re.search(pattern, text, re.I) for pattern in patterns):
            return fw.key
    raise RuntimeError("找不到与板上程序及日志布局匹配的项目 AXF/MAP，禁止清除")


def guard(files, uid, key):
    require(hist.identity(files) == uid, "设备变化或身份无效")
    ram, raw = files["fault_ram.bin"], files["fault_raw.bin"]
    require(hist.ram_state(ram, raw) == "实时快照", "RAM 有待处理现场或尚未恢复运行，禁止清除")
    require(struct.unpack_from("<I", ram, 4160)[0] in (0, 1), "归档状态异常，禁止清除")
    w = struct.unpack_from("<9I", ram)
    require((w[8], w[5]) == key and w[6] == 0 and w[1] == 0, "RAM 与固件不一致或正在封存")
    for off in range(0, len(raw), hist.SIZE):
        block = raw[off:off+hist.SIZE]
        if block != hist.EMPTY:
            tag, _, _, version, seq, _, kind, inv = struct.unpack_from("<8I", block)
            require(tag == hist.SEALED and version == 1 and seq ^ inv == 0xffffffff
                    and kind in log.KINDS, f"槽 {off//hist.SIZE} 无法确认用途，停止清除")


def verify_backup(folder, expected, manifest):
    require((folder/"backup.json").read_bytes() == manifest, "备份清单已更改")
    for name, data in expected.items():
        require((folder/name).read_bytes() == data, "备份复核失败 " + name)


def confirm(phrase):
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        return False
    import msvcrt
    print("确认已核对备份后输入", phrase, "并回车。其他输入或 60 秒超时取消。")
    deadline = time.monotonic() + 60
    answer = ""
    while time.monotonic() < deadline:
        if not msvcrt.kbhit():
            time.sleep(0.05)
            continue
        char = msvcrt.getwch()
        if char == "\r":
            print()
            return answer == phrase
        if char in ("\x03", "\x1b", "\x00", "\xe0"):
            return False
        if char == "\b":
            if answer:
                answer = answer[:-1]
                print("\b \b", end="", flush=True)
        else:
            answer += char
            print(char, end="", flush=True)
    return False


def maintain(probe, folder, ask):
    files = snapshot(probe)
    for name, data in files.items():
        hist.atomic(folder/name, data)
    uid = hist.identity(files)
    log.report(folder, maintenance=True)
    backup = dict(files)
    for name in ("capture.json", "fault_report.json", "fault_report.txt",
                 "fault_events.csv", "firmware_info.json"):
        backup[name] = (folder/name).read_bytes()
    manifest = hist.envelope(dict(UID=uid, 探针=probe.serial, 备份={
        k:dict(长度=len(v), SHA256=hist.digest(v)) for k,v in backup.items()}))
    hist.atomic(folder/"backup.json", manifest)
    verify_backup(folder, backup, manifest)
    require(uid, "设备身份无效，已备份，禁止清除")
    index = hist.History(log.STORE, uid)
    require(not index.blocked, index.warning)
    raw = files["fault_raw.bin"]
    if raw == hist.EMPTY * hist.COUNT:
        print("日志区已空，未发送擦除命令。")
        return
    key = check_layout(files[APP])
    guard(files, uid, key)
    for name in (APP, "fault_raw.bin", "uid.bin"):
        require(probe.read(*REGIONS[name]) == files[name], "复读不同，请重新备份")
    probe.ready()
    print("清除前备份已核验", folder.resolve())
    print("仅清除 Sector 7（0x08060000～0x0807FFFF），不可撤销。设备", uid)
    if not ask("CLEAR " + uid[-8:]):
        print("已取消，保留备份。")
        return
    verify_backup(folder, backup, manifest)
    probe.ready()
    probe.halt()
    final = snapshot(probe)
    guard(final, uid, key)
    verify_backup(folder, backup, manifest)
    require(all(final[k] == v for k,v in files.items() if k != "fault_ram.bin"),
            "确认期间目标或 Flash 已改变，必须重新备份")
    intent = dict(UID=uid, 备份=folder.name, 清单摘要=hist.digest(manifest),
                  周期=(index.state or {}).get("周期", 0))
    probe.check_halt()
    hist.atomic(index.pending, hist.envelope(intent))
    try:
        probe.erase_log()
        after = snapshot(probe)
        probe.check_halt()
        require(hist.identity(after) == uid and after[APP] == files[APP], "设备或应用区校验失败")
        require(after["fault_raw.bin"] == hist.EMPTY * hist.COUNT, "日志区非全空")
        require(after["fault_ram.bin"] == final["fault_ram.bin"], "保留 RAM 发生变化")
        hist.atomic(folder/"verified.json", hist.envelope(dict(intent, 已验证=True)))
        index.commit([None]*hist.COUNT, folder.name, clear=True)
        index.pending.unlink()
    except BaseException:
        print("维护未完成，结果待核实。请保留备份并只读复查，禁止直接重擦。")
        raise
    print("已验证日志区全空，剩余 32 槽（128 KiB），应用区与保留 RAM 未变。")


def main():
    require(len(sys.argv) == 1 and os.name == "nt" and sys.stdin.isatty()
            and sys.stdout.isatty(), "仅允许 Windows 交互终端无参数运行")
    with hist.exclusive(log.STORE):
        folder = log.STORE/"清除前备份"/datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        folder.mkdir(parents=True)
        print("维护目录", folder)
        probe = Commander(folder)
        try:
            probe.start()
            maintain(probe, folder, confirm)
        finally:
            probe.close()


if __name__ == "__main__":
    try:
        main()
    except (Exception, KeyboardInterrupt) as exc:
        print("维护停止", exc)
        sys.exit(1)
