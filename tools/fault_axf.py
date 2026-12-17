"""读取本工程 Keil ARMCC5 的 ELF32/小端 AXF 和 DWARF 3 行号表。"""
import io
import struct
import zlib
from pathlib import Path


def cstring(buf):
    data = bytearray()
    while True:
        b = buf.read(1)
        if not b:
            raise ValueError("字符串截断")
        if b == b"\0":
            return data.decode("utf-8", "replace")
        data.extend(b)


def leb(buf, signed=False):
    result = 0
    for shift in range(0, 35, 7):
        byte = buf.read(1)[0]
        result |= (byte & 127) << shift
        if byte < 128:
            return result - ((1 << (shift + 7)) if signed and byte & 64 else 0)
    raise ValueError("非法 LEB128")


def lines(raw):
    """按序列判断地址区间，结束行不向下一段代码延伸。"""
    b = io.BytesIO(raw)
    while b.tell() < len(raw):
        size, version, header = struct.unpack("<IHI", b.read(10))
        end = b.tell() + size - 6
        start = b.tell() + header
        if version not in (2, 3) or not start <= end <= len(raw):
            raise ValueError("不支持的行号表")
        step, _, base, span, first = struct.unpack("<BBBbB", b.read(5))
        argc = [0] + list(b.read(first - 1))
        dirs, names = [""], [""]
        while (d := cstring(b)):
            dirs.append(d)
        while (name := cstring(b)):
            names.append(str(Path(dirs[leb(b)]) / name))
            leb(b)
            leb(b)
        b.seek(start)
        prev = None
        pc, line, file = 0, 1, 1
        while b.tell() < end:
            op = b.read(1)[0]
            if not op:
                length = leb(b)
                finish = b.tell() + length
                sub = b.read(1)[0]
                if sub == 1:
                    if prev and pc > prev[0]:
                        yield (*prev, pc)
                    prev = None
                    pc, line, file = 0, 1, 1
                elif sub == 2:
                    pc = struct.unpack("<I", b.read(4))[0]
                b.seek(finish)
            elif op == 1 or op >= first:
                if op != 1:
                    pc += (op - first) // span * step
                    line += base + (op - first) % span
                if prev and pc > prev[0]:
                    yield (*prev, pc)
                prev = pc, names[file], line
            elif op == 2:
                pc += leb(b) * step
            elif op == 3:
                line += leb(b, True)
            elif op == 4:
                file = leb(b)
            elif op == 8:
                pc += (255 - first) // span * step
            elif op == 9:
                pc += struct.unpack("<H", b.read(2))[0]
            else:
                for _ in range(argc[op]):
                    leb(b)


class Firmware:
    def __init__(self, path):
        self.path = Path(path)
        data = self.path.read_bytes()
        if data[:6] != b"\x7fELF\x01\x01" or struct.unpack_from("<H", data, 18)[0] != 40:
            raise ValueError("需要 ARM ELF32 小端固件")
        ph, sh = struct.unpack_from("<II", data, 28)
        _, offset, _, addr, size = struct.unpack_from("<5I", data, ph)
        if addr != 0x08000000 or not 0 < size <= 0x60000 or offset+size > len(data):
            raise ValueError("固件加载范围错误")
        self.image = data[offset:offset+size]
        self.key = size, zlib.crc32(self.image)
        count, strings = struct.unpack_from("<HH", data, 48)
        sections = [struct.unpack_from("<10I", data, sh+40*i) for i in range(count)]

        def contents(i):
            s = sections[i]
            return data[s[4]:s[4]+s[5]]

        names = contents(strings)
        self.functions = []
        self.rows = []
        for i, section in enumerate(sections):
            if names[section[0]:].startswith(b".debug_line\0"):
                self.rows = list(lines(contents(i)))
            if section[1] == 2:
                table = contents(section[6])
                for n, val, length, typ, _, _ in struct.iter_unpack("<IIIBBH", contents(i)):
                    if typ & 15 == 2 and length:
                        name = table[n:table.index(0, n)].decode("utf-8", "replace")
                        self.functions.append((val & ~1, length, name))

    def locate(self, pc):
        pc &= ~1
        fun = next((n for a, size, n in self.functions if a <= pc < a+size), "?")
        src = next((f"{p}:{line}" for a, p, line, end in self.rows if a <= pc < end), "?")
        return f"{fun}  {src}"
