"""Flash 槽分类、本机设备历史和维护凭据。无探针写入功能。"""
import contextlib
import hashlib
import json
import os
from pathlib import Path
import struct
import tempfile
import zlib

SIZE = 4096
COUNT = 32
EMPTY = b"\xff" * SIZE
SEALED, LIVE = 0x464C5431, 0x4C495645
REGIONS = {
    "fault_raw.bin": (0x08060000, SIZE * COUNT),
    "fault_ram.bin": (0x20016000, 8192),
    "uid.bin": (0x1FFF7A10, 12),
    "chip.bin": (0xE0042000, 4),
    "size.bin": (0x1FFF7A22, 2),
}
LABELS = ("首次发现", "新增", "历史", "不可判定")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def identity(files):
    uid = files.get("uid.bin", b"")
    if (len(uid) != 12 or uid in (bytes(12), b"\xff"*12)
            or len(files.get("chip.bin", b"")) != 4
            or int.from_bytes(files["chip.bin"], "little") & 4095 != 0x433
            or files.get("size.bin") != b"\x00\x02"):
        return None
    return uid.hex().upper()


def valid(data):
    tag, crc, _, version, seq, _, _, inverse = struct.unpack_from("<8I", data)
    return (tag == SEALED and version == 1 and seq ^ inverse == 0xffffffff
            and zlib.crc32(data[12:]) == crc)


def slots(raw):
    if len(raw) != SIZE * COUNT:
        raise ValueError("Flash 文件长度应为 131072 字节")
    result = []
    for i in range(0, len(raw), SIZE):
        data = raw[i:i+SIZE]
        if data == EMPTY:
            result.append(None)
        elif valid(data):
            w = struct.unpack_from("<9I", data)
            result.append(dict(摘要=digest(data), 序号=w[4], 固件="%d-%08X" % (w[8], w[5])))
        else:
            result.append(dict(摘要=digest(data), 无效=True))
    return result


def ram_state(ram, raw):
    if len(ram) != 8192:
        return "缺失或长度异常"
    block = ram[:SIZE]
    tag, _, _, version, seq, _, _, inverse = struct.unpack_from("<8I", block)
    if version != 1 or seq ^ inverse != 0xffffffff:
        return "格式异常"
    if tag == LIVE:
        return "实时快照"
    if not valid(block):
        return "封存损坏或未完成"
    for i in range(0, len(raw), SIZE):
        # 与固件一致，复位原因在封存之后才补写。
        if raw[i:i+8] == block[:8] and raw[i+12:i+SIZE] == block[12:]:
            return f"已归档至 Flash {i//SIZE}"
    return "待归档"


def encode(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2).encode("utf-8")


def atomic(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        name = Path(tmp.name)
        try:
            tmp.write(data)
            tmp.flush()
            os.fsync(tmp.fileno())
        except BaseException:
            tmp.close()
            name.unlink(missing_ok=True)
            raise
    try:
        os.replace(name, path)
    finally:
        name.unlink(missing_ok=True)


@contextlib.contextmanager
def exclusive(store):
    """全局锁覆盖设备发现、采集及提交，进程退出后由系统释放。"""
    store.mkdir(parents=True, exist_ok=True)
    with (store / ".fault.lock").open("a+b") as lock:
        lock.seek(0)
        try:
            if os.name == "nt":
                import msvcrt
                msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            raise RuntimeError("另一个读取或维护进程正在运行") from exc
        yield


def envelope(value):
    return encode(dict(内容=value, SHA256=digest(encode(value))))


def unpack(path):
    doc = json.loads(path.read_text(encoding="utf-8"))
    if digest(encode(doc["内容"])) != doc["SHA256"]:
        raise ValueError("清单校验失败")
    return doc["内容"]


class History:
    def __init__(self, store, uid):
        self.uid = uid
        self.root = store / "历史记录索引"
        self.path = self.root / (uid + ".json")
        self.journal = self.root / uid
        self.pending = self.journal / "pending.json"
        self.state = None
        self.warning = ""
        # 每个已提交版本各留一份只读凭据，避免从失败的导出重建基线。
        latest = max(self.journal.glob("[0-9]*.json"), default=None)
        if latest or self.path.exists():
            for p in (latest, self.path):
                if not p:
                    continue
                try:
                    value = unpack(p)
                    if (value["UID"] != uid or value["版本"] != 1 or len(value["槽"]) != COUNT
                            or (latest and int(latest.stem) != value["提交"])):
                        raise ValueError()
                    self.state = value
                    if not self.path.exists() or self.path.read_bytes() != envelope(value):
                        self.warning = "已从提交凭据恢复历史索引"
                    break
                except (OSError, ValueError, TypeError, KeyError):
                    self.state = None
            if self.state is None:
                self.warning = "索引和最近凭据不可用，保留现状"
        self.corrupt = self.state is None and bool(self.warning)
        self.blocked = self.pending.exists() or self.corrupt
        if self.pending.exists():
            self.warning = "上次清除结果待核实，禁止重擦或更新基线"

    def recover_verified(self):
        """只有成功回读的凭据才允许修复索引。断连后看到空白也不能推断擦除成功。"""
        if not self.pending.exists() or self.corrupt:
            return
        try:
            intent = unpack(self.pending)
            name = intent["备份"]
            if intent["UID"] != self.uid or not name or Path(name).name != name or name == "..":
                return
            folder = self.root.parent / "清除前备份" / name
            if unpack(folder/"verified.json") != dict(intent, 已验证=True):
                return
            path = folder/"backup.json"
            if digest(path.read_bytes()) != intent["清单摘要"]:
                return
            backup = unpack(path)
            if backup["UID"] != self.uid:
                return
            for filename, expected in backup["备份"].items():
                if Path(filename).name != filename or digest((folder/filename).read_bytes()) != expected["SHA256"]:
                    return
            previous = self.state or {}
            if previous.get("周期", 0) == intent["周期"]:
                self.commit([None]*COUNT, name, clear=True)
            elif previous["周期"] != intent["周期"]+1 or previous["来源"] != name:
                return
            self.pending.unlink()
            self.blocked = False
            self.warning = "已核实清除成功凭据并恢复索引，未再次擦除"
        except (OSError, ValueError, TypeError, KeyError):
            self.warning = "未能核实上次清除结果，保留维护锁。请检查备份和回读凭据"

    def commit(self, current, source, clear=False):
        prev = self.state or {}
        number = prev.get("提交", 0) + 1
        value = dict(版本=1, UID=self.uid, 提交=number, 周期=prev.get("周期", 0)+int(clear),
                     来源=source, 槽=current)
        data = envelope(value)
        atomic(self.journal / f"{number:012d}.json", data)
        atomic(self.path, data)
        self.state = value


def classify(raw, history):
    current = slots(raw)
    prev = history.state if history else None
    changed = bool(prev and any(old and old != new for old, new in zip(prev["槽"], current)))
    safe = bool(history and not history.blocked and not changed)
    labels = {}
    for i, slot in enumerate(current):
        if slot and "序号" in slot:
            labels[str(i)] = ("不可判定" if not safe else "首次发现" if not prev
                              else "历史" if prev["槽"][i] else "新增")
    free = current.count(None)
    capacity = dict(总槽=COUNT, 有效=len(labels), 无效占用=COUNT-free-len(labels),
                    已用=COUNT-free, 剩余=free, 剩余KiB=free*4, 使用率=f"{(COUNT-free)/COUNT:.2%}")
    summary = dict(容量=capacity, 分类=labels, 数量={k:list(labels.values()).count(k) for k in LABELS},
                   UID=history.uid if history else None, 周期=prev["周期"] if prev else 0,
                   提示=history.warning if history else "无可信设备身份或历史清单")
    if changed:
        summary["提示"] += " 检测到外部清除或槽替换，未更新基线"
    return summary, current, safe
