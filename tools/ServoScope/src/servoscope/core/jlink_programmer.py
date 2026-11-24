"""通过本机 J-Link Commander 烧录通用程序，单独分配并校验 Flash 身份。"""
from __future__ import annotations

import csv
from dataclasses import dataclass
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import sqlite3
import struct
import subprocess
import sys
import threading
import time
import uuid

IDENTITY_ADDR = 0x0807F000
UID_ADDR = 0x1FFFF7E8
DEVICE = "GD32F503CEO7"
ACTIONS = {"full": "Boot+App+身份", "app": "仅更新App", "identity": "仅写身份", "read": "读取UID与身份"}


def identity_bytes(hand: int, slot: int) -> bytes:
    if hand not in (0, 1) or slot not in range(1, 6):
        raise ValueError("左右手或电机序号无效")
    return struct.pack("<IBBBB", 0x4F334943, hand, hand ^ 255, slot, slot ^ 255)


def decode_identity(data: bytes) -> dict:
    if len(data) != 8:
        raise ValueError("身份回读长度无效")
    magic, hand, check, slot, slot_check = struct.unpack("<IBBBB", data)
    if magic != 0x4F334943 or hand > 1 or check != hand ^ 255 or slot not in range(1, 6) or slot_check != slot ^ 255:
        return {"id": 99, "hand": None, "slot": 0}
    return {"id": 23 - 4 * slot if hand else 4 * slot - 1, "hand": hand, "slot": slot}


def parse_uid(output: str) -> str:
    match = re.search(r"(?:0x)?1FFFF7E8\s*[:=]\s*([0-9A-F]{8})\s+([0-9A-F]{8})\s+([0-9A-F]{8})", output, re.I)
    if not match:
        raise ValueError("未读到完整的 96 位芯片 UID，未执行烧录")
    uid = "".join(match.groups()).upper()
    if uid in ("0" * 24, "F" * 24):
        raise ValueError("芯片 UID 无效，未执行烧录")
    return uid


def detect_jlink() -> str:
    for root in (os.environ.get("ProgramFiles", "C:/Program Files"), os.environ.get("ProgramFiles(x86)", "C:/Program Files (x86)")):
        files = sorted((Path(root) / "SEGGER").glob("JLink*/JLink.exe"), reverse=True)
        if files:
            return str(files[0])
    return shutil.which("JLinkExe") or shutil.which("JLink.exe") or ""


def default_firmware() -> Path:
    if getattr(sys, "frozen", False):
        candidates = [Path(sys.executable).parent / "固件/通用程序_ID99"]
    else:
        project = Path(__file__).resolve().parents[3]
        candidates = [project / "固件/通用程序_ID99", project / "dist/固件/通用程序_ID99",
                      project.parent.parent / "固件输出/Debug/通用程序_ID99"]
    return next((p for p in candidates if p.is_dir()), candidates[0])


@dataclass(frozen=True)
class Job:
    executable: str
    firmware: Path
    records: Path
    action: str = "full"
    hand: int = 0
    slot: int = 1
    board: str = ""
    probe: str = ""
    speed: int = 4000
    rework: bool = False


class History:
    def __init__(self, folder: Path):
        folder.mkdir(parents=True, exist_ok=True)
        self.path = folder / "烧录记录.sqlite3"
        with self.connect() as db:
            db.execute("CREATE TABLE IF NOT EXISTS jobs (time TEXT, uid TEXT, board TEXT, hand INTEGER, slot INTEGER, action TEXT, result TEXT, details TEXT)")

    def connect(self):
        return sqlite3.connect(self.path, timeout=10)

    def check(self, uid: str, job: Job):
        if job.rework or job.action in ("read", "app"):
            return
        with self.connect() as db:
            previous = db.execute("SELECT board,hand,slot FROM jobs WHERE result='成功' AND action IN ('full','identity') AND uid=? ORDER BY rowid DESC LIMIT 1", (uid,)).fetchone()
            occupied = db.execute("SELECT uid FROM jobs WHERE result='成功' AND action IN ('full','identity') AND board=? AND slot=? ORDER BY rowid DESC LIMIT 1", (job.board, job.slot)).fetchone()
            mixed_hand = db.execute("SELECT hand FROM jobs WHERE result='成功' AND action IN ('full','identity') AND board=? AND hand<>? LIMIT 1", (job.board, job.hand)).fetchone()
        if mixed_hand:
            raise ValueError("同一板号已有另一手别的成功记录，请更换板号或按返修处理")
        if previous:
            raise ValueError(f"该 UID 已烧录到板号 {previous[0]}、电机{previous[2]}；返修时勾选允许重烧")
        if occupied:
            raise ValueError(f"板号 {job.board} 的电机{job.slot} 已有成功记录；换新板号或按返修处理")

    def append(self, report: dict):
        with self.connect() as db:
            db.execute("INSERT INTO jobs VALUES (?,?,?,?,?,?,?,?)", tuple(report[k] for k in ("time", "uid", "board", "hand", "slot", "action", "result", "details")))

    def export(self, destination: Path):
        with self.connect() as db, destination.open("w", newline="", encoding="utf-8-sig") as out:
            writer = csv.writer(out)
            writer.writerow(["时间", "芯片UID", "板号", "左右手(0右1左)", "电机序号", "动作", "结果", "详细记录"])
            for row in db.execute("SELECT * FROM jobs ORDER BY rowid DESC"):
                # 防止扫码文本被 Excel 当作公式执行。
                writer.writerow(["'" + str(v) if str(v).startswith(("=", "+", "-", "@")) else v for v in row])


def load_firmware(folder: Path) -> dict[str, bytes]:
    info = json.loads((folder / "固件清单.json").read_text(encoding="utf-8"))
    if info.get("电机序号") != 0 or info.get("基础ID") != 99:
        raise ValueError("请选择本次生成的通用 ID99 固件目录，不能用旧的专用身份固件")
    result = {}
    for key, relative, address, size in (("boot", "Boot单固件/O30i_GD32F503_Boot.bin", 0x08000000, 0x8000), ("app", "App单固件/O30i_GD32F503.bin", 0x08008000, 0x3AFF0)):
        data = (folder / relative).read_bytes()
        if not 8 <= len(data) <= size:
            raise ValueError(f"{key} 文件长度越界")
        sp, reset = struct.unpack_from("<II", data)
        if not (0x20000000 <= sp <= 0x2000FC00 and sp % 8 == 0 and reset & 1 and address <= (reset & ~1) < address + len(data)):
            raise ValueError(f"{key} 向量表或链接地址不正确")
        if hashlib.sha256(data).hexdigest() != info.get("SHA256", {}).get(relative):
            raise ValueError(f"{key} 摘要与固件清单不一致")
        result[key] = data
    return result


class Programmer:
    def __init__(self, emit=lambda message: None, runner=None):
        self.emit = emit
        self.cancelled = threading.Event()
        self.runner = runner or self._run_process

    def cancel(self):
        self.cancelled.set()

    def _check_cancel(self):
        if self.cancelled.is_set():
            raise RuntimeError("已中止；本片状态未确认，请重新完整烧录")

    def _run_process(self, argv: list[str], cwd: Path) -> str:
        flags = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0
        with subprocess.Popen(argv, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, creationflags=flags) as process:
            deadline = time.monotonic() + 120
            try:
                while True:
                    self._check_cancel()
                    if time.monotonic() > deadline:
                        raise TimeoutError("J-Link 操作超过120秒，请检查供电、连线或 Ozone 占用")
                    try:
                        output, _ = process.communicate(timeout=0.2)
                        break
                    except subprocess.TimeoutExpired:
                        continue
            except BaseException:
                process.kill()
                output, _ = process.communicate()
                (cwd / "interrupted.log").write_bytes(output or b"")
                raise
        output = output.decode("utf-8", errors="replace")
        if process.returncode:
            (cwd / "process_failure.log").write_text(output, encoding="utf-8")
            raise RuntimeError(f"J-Link 返回错误码 {process.returncode}；详见记录目录")
        return output

    def _session(self, job: Job, folder: Path, name: str, commands: list[str]) -> str:
        self._check_cancel()
        script = name + ".jlink"
        (folder / script).write_text("\n".join(["ExitOnError 1", *commands, "exit"]) + "\n", encoding="ascii")
        argv = [job.executable, "-Device", DEVICE, "-If", "SWD", "-Speed", str(job.speed), "-AutoConnect", "1", "-NoGui", "1", "-ExitOnError", "1", "-CommandFile", script]
        if job.probe:
            argv.extend(["-USB", job.probe])
        (folder / (name + "_argv.json")).write_text(json.dumps(argv, ensure_ascii=False), encoding="utf-8")
        output = self.runner(argv, folder)
        (folder / (name + ".log")).write_text(output, encoding="utf-8")
        self._check_cancel()
        return output

    def execute(self, job: Job) -> dict:
        history = History(job.records)
        folder = job.records / (datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid.uuid4().hex[:8])
        folder.mkdir()
        report = dict(time=datetime.now().astimezone().isoformat(timespec="seconds"), uid="", board=job.board.strip(), hand=job.hand, slot=job.slot, action=job.action, result="失败", details=str(folder), device=DEVICE, probe=job.probe, speed=job.speed)
        try:
            if job.action not in ACTIONS or not Path(job.executable).is_file() or not 100 <= job.speed <= 15000 or (job.probe and not re.fullmatch(r"[0-9]{1,16}", job.probe)):
                raise ValueError("检查 J-Link 路径、序列号及 SWD 速度")
            if job.action in ("full", "identity") and not report["board"]:
                raise ValueError("请填写板号/扫码编号；每组五颗使用同一个板号")
            target = identity_bytes(job.hand, job.slot)
            firmware = load_firmware(job.firmware) if job.action in ("full", "app") else {}
            report["firmware_sha256"] = {key: hashlib.sha256(data).hexdigest() for key, data in firmware.items()}
            self.emit("读取芯片 UID、原身份和外环参数……目标将复位并暂停")
            output = self._session(job, folder, "read", ["r", "h", "mem32 0x1FFFF7E8, 3", "savebin before_identity.bin 0x0807F000 0x8", "savebin before_gains.bin 0x0807E000 0x800"])
            report["uid"] = parse_uid(output)
            before = (folder / "before_identity.bin").read_bytes()
            gains = (folder / "before_gains.bin").read_bytes()
            if len(gains) != 2048:
                raise ValueError("外环参数页回读不完整，禁止烧录")
            report["before_identity"] = decode_identity(before)
            self.emit(f"UID {report['uid']}，原 ID {report['before_identity']['id']}")
            if job.action == "read":
                report["identity"] = report["before_identity"]
                report["result"] = "读取完成"
            else:
                history.check(report["uid"], job)
                expected = {}
                if job.action == "full":
                    expected["boot"] = (0x08000000, firmware["boot"])
                if job.action in ("full", "app"):
                    expected["app"] = (0x08008000, firmware["app"])
                    expected["upgrade_metadata"] = (0x0807DFF0, bytes(16))
                if job.action in ("full", "identity"):
                    expected["identity"] = (IDENTITY_ADDR, target)
                commands = ["r", "h"]
                for key, (address, data) in expected.items():
                    (folder / (key + ".bin")).write_bytes(data)
                    if key == "identity":
                        commands.append("erase 0x0807F000 0x0807F7FF noreset")
                    commands.extend([f'loadfile "{key}.bin" 0x{address:08X} noreset', f'verifybin "{key}.bin" 0x{address:08X}'])
                commands.append("mem32 0x1FFFF7E8, 3")
                # Commander 的数字默认按十六进制解释，字节数必须显式带 0x。
                for key, (address, data) in expected.items():
                    commands.append(f'savebin "after_{key}.bin" 0x{address:08X} 0x{len(data):X}')
                if "identity" not in expected:
                    commands.append("savebin after_identity.bin 0x0807F000 0x8")
                commands.append("savebin after_gains.bin 0x0807E000 0x800")
                self.emit("正在写入并校验；请保持供电和 SWD 连接……")
                output = self._session(job, folder, "program", commands)
                if parse_uid(output) != report["uid"]:
                    raise ValueError("目标芯片 UID 发生变化，烧录结果无效")
                for key, (_, data) in expected.items():
                    if (folder / f"after_{key}.bin").read_bytes() != data:
                        raise ValueError(f"{key} 回读与写入文件不一致")
                after = (folder / "after_identity.bin").read_bytes()
                if job.action == "app" and after != before:
                    raise ValueError("更新 App 后身份改变，校验失败")
                if (folder / "after_gains.bin").read_bytes() != gains:
                    raise ValueError("外环参数页改变，校验失败")
                report["identity"] = decode_identity(after)
                report["result"] = "成功"
                self.emit(f"回读校验成功，ID {report['identity']['id']}；目标保持暂停，断电换片或手动复位运行")
        except Exception as exc:
            report["error"] = str(exc)
            self.emit("失败：" + str(exc))
        (folder / "结果.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        history.append(report)
        return report
