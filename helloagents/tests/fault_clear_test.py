"""离线端到端测试。禁止启动任何真实探针进程。"""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch, Mock
import zlib

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"tools"))
import fault_clear as clear
import fault_history as h
import fault_log as log

FW = log.Firmware(ROOT/"Objects/project8.axf")
UID = bytes(range(12))
BLANK = h.EMPTY*32


def frame(seq=1, live=False):
    block = bytearray(4096)
    struct.pack_into("<9I", block, 0, h.LIVE if live else h.SEALED, 0, 0, 1,
                     seq, FW.key[1], 0 if live else 3, seq ^ 0xffffffff, FW.key[0])
    if not live:
        struct.pack_into("<I", block, 4, zlib.crc32(block[12:]))
    return bytes(block)


class VirtualBoard(clear.Commander):
    def __init__(self, folder):
        super().__init__(folder)
        self.version_ok = True
        self.serial = "123"
        self.files = {"uid.bin":UID, "size.bin":b"\x00\x02", "chip.bin":struct.pack("<I",0x433),
                      clear.APP:FW.image.ljust(0x60000,b"\xff"), "fault_raw.bin":frame()+h.EMPTY*31,
                      "fault_ram.bin":frame(2,True)+bytes(4096)}
        self.commands = []
        self.fault = ""

    def _exchange(self, command):
        self.commands.append(command)
        if command == "ShowEmuList USB":
            return "Connection: USB, Serial number: 123" * (2 if self.fault=="多探针" else 1)
        if command == "Halt":
            return "halted"
        if command.startswith("SaveBin "):
            _, name, addr, size = command.split()
            key = (int(addr,16), int(size,16))
            if key == (0xE0042008,4):
                data = struct.pack("<I", 0 if self.fault=="看门狗" else 1<<12)
            elif key == (0xE000EDF0,4):
                data = struct.pack("<I", 1<<17 | (1<<25 if self.fault=="复位" else 0))
            else:
                data = self.files[next(k for k,r in clear.REGIONS.items() if key==r)]
            (self.directory/name).write_bytes(data)
            return "OK"
        if command != "Erase 0x08060000 0x0807FFFF noreset":
            raise AssertionError(command)
        if self.fault == "断连":
            raise RuntimeError("断连")
        if self.fault != "残留":
            self.files["fault_raw.bin"] = BLANK
        if self.fault == "程序变化":
            self.files[clear.APP] = bytes(0x60000)
        return "Erasing selected range... Erasing done."

    def count(self):
        return sum(x.startswith("Erase") for x in self.commands)


class Suite(unittest.TestCase):
    def setUp(self):
        t = tempfile.TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.store = Path(t.name)/"中文目录"
        self.store.mkdir()
        for context in (patch.object(log, "STORE", self.store),
                        patch("subprocess.Popen", side_effect=AssertionError("禁止实物")),
                        redirect_stdout(io.StringIO())):
            context.__enter__()
            self.addCleanup(context.__exit__,None,None,None)
        self.board = VirtualBoard(self.store)
        self.n = 0

    def capture(self):
        self.n += 1
        folder = self.store/str(self.n)
        folder.mkdir()
        for key, value in self.board.files.items():
            if key in h.REGIONS:
                (folder/key).write_bytes(value)
        log.report(folder, capture=True)
        return h.unpack(folder/"capture.json")["摘要"]

    def maintain(self, ask=lambda _:True):
        folder = self.store/"清除前备份"/"测试"
        folder.mkdir(parents=True, exist_ok=True)
        self.board.directory = folder
        clear.maintain(self.board, folder, ask)

    def test_round_trip(self):
        self.assertEqual(self.capture()["分类"]["0"],"首次发现")
        self.assertEqual(self.capture()["分类"]["0"],"历史")
        self.board.files["fault_raw.bin"] = frame()+frame(2)+h.EMPTY*30
        self.assertEqual(self.capture()["分类"],{"0":"历史","1":"新增"})
        self.maintain(lambda phrase:phrase=="CLEAR 08090A0B")
        self.assertEqual(self.board.count(),1)
        self.assertEqual(self.capture()["容量"]["剩余"],32)
        self.board.files["fault_raw.bin"] = frame()+h.EMPTY*31
        summary = self.capture()
        self.assertEqual((summary["周期"],summary["分类"]["0"]),(1,"新增"))
        self.assertTrue((self.board.directory/"verified.json").exists())
        log.report(self.store/"1")
        self.assertEqual(self.capture()["分类"]["0"],"历史")

    def test_capacity_uid_and_damage(self):
        bad = bytearray(frame())
        bad[25] ^= 1
        self.board.files["fault_raw.bin"] = frame()+bad+bytes(4096)+h.EMPTY*29
        cap = self.capture()["容量"]
        self.assertEqual((cap["已用"],cap["无效占用"],cap["剩余KiB"]),(3,2,116))
        self.board.files["uid.bin"] = bytes(range(1,13))
        self.assertEqual(self.capture()["分类"]["0"],"首次发现")
        del self.board.files["uid.bin"]
        self.assertEqual(self.capture()["分类"]["0"],"不可判定")

    def test_index_and_external_change(self):
        self.capture()
        index = h.History(self.store,UID.hex().upper())
        index.path.write_bytes(b"bad")
        self.assertEqual(self.capture()["分类"]["0"],"历史")
        self.board.files["fault_raw.bin"] = frame(3)+h.EMPTY*31
        self.assertEqual(self.capture()["分类"]["0"],"不可判定")
        self.board.files["fault_ram.bin"] = b""
        with self.assertRaises(ValueError):
            self.capture()
        self.board.files["fault_ram.bin"] = frame()+bytes(4096)
        self.board.files["fault_raw.bin"] = frame()+h.EMPTY*31
        self.assertEqual(self.capture()["RAM"],"已归档至 Flash 0")

    def test_no_commands_on_cancel(self):
        self.maintain(lambda _:False)
        self.assertFalse(self.board.halted)
        self.assertEqual(self.board.count(),0)
        self.assertTrue((self.board.directory/"backup.json").exists())

    def test_no_commands_on_empty(self):
        self.board.files["fault_raw.bin"] = BLANK
        self.maintain(lambda _:self.fail("空白无需确认"))
        self.assertEqual(self.board.count(),0)

    def test_preconditions(self):
        for fault in ("看门狗","多探针","复位","未知版本","满且未归档","芯片","布局","未知槽","归档失败"):
            with self.subTest(fault=fault):
                self.board = VirtualBoard(self.store)
                self.board.fault = fault
                files = self.board.files
                if fault=="未知版本":
                    self.board.version_ok = False
                elif fault=="满且未归档":
                    files["fault_raw.bin"] = frame()*32
                    files["fault_ram.bin"] = frame(33)+bytes(4096)
                elif fault=="芯片":
                    files["size.bin"] = bytes(2)
                elif fault=="布局":
                    files[clear.APP] = bytes(0x60000)
                elif fault=="未知槽":
                    files["fault_raw.bin"] = bytes(4096)+h.EMPTY*31
                elif fault=="归档失败":
                    ram = bytearray(files["fault_ram.bin"])
                    ram[4160] = 3
                    files["fault_ram.bin"] = bytes(ram)
                self.n += 1
                folder = self.store/str(self.n)
                folder.mkdir()
                self.board.directory = folder
                with self.assertRaises(RuntimeError) as failure:
                    clear.maintain(self.board,folder,lambda _:True)
                self.assertNotIn("已存在",str(failure.exception))
                self.assertEqual(self.board.count(),0)

    def test_change_during_confirmation(self):
        for key in ("uid.bin", "fault_raw.bin", "backup.json", "fault_ram.bin"):
            with self.subTest(key=key):
                self.n += 1
                folder = self.store/str(self.n)
                folder.mkdir()
                self.board = VirtualBoard(folder)
                def change(_):
                    if key == "backup.json":
                        (folder/key).write_bytes(b"x")
                    elif key == "uid.bin":
                        self.board.files[key] = bytes(range(1,13))
                    elif key == "fault_ram.bin":
                        self.board.files[key] = frame(2)+bytes(4096)
                    else:
                        self.board.files[key] = BLANK
                    return True
                with self.assertRaises(RuntimeError):
                    clear.maintain(self.board,folder,change)
                self.assertEqual(self.board.count(),0)

    def test_postconditions(self):
        for i,fault in enumerate(("断连","残留","程序变化","索引失败")):
            with self.subTest(fault=fault):
                folder = self.store/str(i)
                folder.mkdir()
                board = VirtualBoard(folder)
                board.files["uid.bin"] = bytes([i+1])*12
                board.fault = fault
                with patch.object(h.History,"commit",side_effect=OSError("索引失败")) as commit:
                    with self.assertRaises((RuntimeError,OSError)):
                        clear.maintain(board,folder,lambda _:True)
                    self.assertEqual(commit.called, fault=="索引失败")
                self.assertEqual(board.count(),1)
                self.assertTrue(h.History(self.store,h.identity(board.files)).blocked)

    def test_recover_after_index_failure(self):
        self.capture()
        with patch.object(h.History,"commit",side_effect=OSError("磁盘已满")):
            with self.assertRaises(OSError):
                self.maintain()
        self.board.files["fault_raw.bin"] = frame()+h.EMPTY*31
        summary = self.capture()
        self.assertEqual(summary["周期"],1)
        self.assertEqual(summary["分类"]["0"],"新增")
        self.assertEqual(self.board.count(),1)

    def test_no_recovery_without_verified_readback(self):
        self.board.fault = "断连"
        with self.assertRaises(RuntimeError):
            self.maintain()
        self.assertEqual(self.capture()["分类"]["0"],"不可判定")
        self.assertEqual(self.board.count(),1)

    def test_lock(self):
        with h.exclusive(self.store):
            with self.assertRaises(RuntimeError):
                with h.exclusive(self.store):
                    self.fail("锁冲突")

    def test_transport(self):
        # 模拟 Commander 的管道分片、错误回执和断线，验证真实命令字符串。
        probe = clear.Commander(self.store)
        probe.proc = Mock()
        probe.proc.poll.return_value = None
        probe.proc.stdin = io.BytesIO()
        probe.halted = True
        probe.output.put(b"Erasing selected range...\r\nErasing done.\r\nJ-Li")
        probe.output.put(b"nk>")
        with patch.object(probe,"check_probe"), patch.object(probe,"check_halt"):
            probe.erase_log()
            with self.assertRaises(RuntimeError):
                probe.erase_log()
        self.assertEqual(probe.proc.stdin.getvalue(),b"Erase 0x08060000 0x0807FFFF noreset\n")
        for reply in (b"ERROR: failed\nJ-Link>", b"Unlock?\nJ-Link>", None):
            probe.output.put(reply)
            with self.assertRaises(RuntimeError):
                probe._exchange("ShowEmuList USB")

    def test_console_confirmation(self):
        with patch.object(sys.stdin,"isatty",return_value=True), patch.object(sys.stdout,"isatty",return_value=True), \
                patch.dict(sys.modules, {"msvcrt":Mock()}):
            console = sys.modules["msvcrt"]
            console.kbhit.return_value = True
            for value in ("", "CLEAR", "CLEAR 00000000", "CLEAR 08090A0B"):
                console.getwch.side_effect = iter(value+"\r")
                self.assertEqual(clear.confirm("CLEAR 08090A0B"),value=="CLEAR 08090A0B")
            with patch.object(clear.time,"monotonic",side_effect=[0,61]):
                self.assertFalse(clear.confirm("CLEAR 08090A0B"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
