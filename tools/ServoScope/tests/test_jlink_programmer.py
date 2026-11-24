"""使用模拟 Commander 验证生产流程，不连接实际硬件。"""
import hashlib
import json
from pathlib import Path
import struct
import shlex

import pytest
from servoscope.core.jlink_programmer import Job, Programmer, History, decode_identity, identity_bytes, parse_uid, load_firmware


def package(folder):
    hashes = {}
    for name, relative, address in (("boot", "Boot单固件/O30i_GD32F503_Boot.bin", 0x08000000), ("app", "App单固件/O30i_GD32F503.bin", 0x08008000)):
        data = struct.pack("<II", 0x2000F800, address + 9) + bytes(range(32))
        file = folder / relative
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_bytes(data)
        hashes[relative] = hashlib.sha256(data).hexdigest()
    (folder / "固件清单.json").write_text(json.dumps({"电机序号": 0, "基础ID": 99, "SHA256": hashes}), encoding="utf-8")


class FakeCommander:
    def __init__(self):
        self.identity = bytes([255]) * 8
        self.gains = bytes([0xA5]) * 2048
        self.calls = []
        self.corrupt = False
        self.uid = "1FFFF7E8 = 12345678 AABBCCDD 11223344"

    def __call__(self, argv, folder):
        script = (folder / argv[argv.index("-CommandFile") + 1]).read_text()
        self.calls.append(script)
        # 按真实 Commander 的十六进制规则解析，不能让模拟器忽略长度参数。
        for line in script.splitlines():
            parts = shlex.split(line)
            if parts and parts[0] == "savebin":
                assert parts[3].startswith("0x"), "回读长度必须显式使用十六进制"
                name = parts[1]
                expected = (2048 if "gains" in name else 8 if "identity" in name
                            else len((folder / name.removeprefix("after_")).read_bytes()))
                assert int(parts[3], 16) == expected, "Commander 回读长度必须与目标文件一致"
        if "before_identity.bin" in script:
            (folder / "before_identity.bin").write_bytes(self.identity)
            (folder / "before_gains.bin").write_bytes(self.gains)
        else:
            for key in ("boot", "app", "upgrade_metadata", "identity"):
                if (folder / (key + ".bin")).exists():
                    data = (folder / (key + ".bin")).read_bytes()
                    (folder / ("after_" + key + ".bin")).write_bytes(data if not self.corrupt else b"bad")
                    if key == "identity":
                        self.identity = data
            if not (folder / "after_identity.bin").exists():
                (folder / "after_identity.bin").write_bytes(self.identity)
            (folder / "after_gains.bin").write_bytes(self.gains)
        return self.uid


@pytest.fixture
def setup_job(tmp_path):
    executable = tmp_path / "JLink.exe"
    executable.touch()
    firmware = tmp_path / "固件"
    package(firmware)
    return Job(str(executable), firmware, tmp_path / "日志", board="RH-001"), FakeCommander()


def test_identity_mapping():
    assert decode_identity(bytes([255]) * 8)["id"] == 99
    for hand in (0, 1):
        for slot in range(1, 6):
            identity = decode_identity(identity_bytes(hand, slot))
            assert identity["id"] == (23 - 4 * slot if hand else 4 * slot - 1)
    with pytest.raises(ValueError):
        identity_bytes(0, 0)


def test_full_readback_and_duplicate_block(setup_job):
    job, fake = setup_job
    report = Programmer(runner=fake).execute(job)
    assert report["result"] == "成功"
    assert report["identity"]["id"] == 3
    assert "erase 0x0807F000 0x0807F7FF noreset" in fake.calls[1]
    assert "erase\n" not in fake.calls[1]
    assert "\ng\n" not in fake.calls[1]
    failed = Programmer(runner=fake).execute(job)
    assert failed["result"] == "失败" and "已烧录" in failed["error"]
    assert len(fake.calls) == 3  # 重复 UID 只读，不开始第二次写入。
    csv = job.records / "记录.csv"
    History(job.records).export(csv)
    assert report["uid"] in csv.read_text(encoding="utf-8-sig")


def test_failed_verify_not_counted(setup_job):
    job, fake = setup_job
    fake.corrupt = True
    report = Programmer(runner=fake).execute(job)
    assert report["result"] == "失败"
    assert "不一致" in report["error"]
    fake.corrupt = False
    assert Programmer(runner=fake).execute(job)["result"] == "成功"


def test_app_only_preserves_identity_and_gains(setup_job):
    from dataclasses import replace
    job, fake = setup_job
    fake.identity = identity_bytes(1, 2)
    report = Programmer(runner=fake).execute(replace(job, action="app"))
    assert report["result"] == "成功" and report["identity"]["id"] == 15
    assert "loadfile \"boot.bin\"" not in fake.calls[1]
    assert "erase " not in fake.calls[1]
    assert "upgrade_metadata.bin" in fake.calls[1]


def test_cancel_and_invalid_input_no_hardware(setup_job):
    from dataclasses import replace
    job, fake = setup_job
    programmer = Programmer(runner=fake)
    programmer.cancel()
    assert programmer.execute(job)["result"] == "失败"
    assert not fake.calls
    assert Programmer(runner=fake).execute(replace(job, probe="123\nr\ng"))["result"] == "失败"
    assert not fake.calls


def test_bad_uid_prevents_program(setup_job):
    job, fake = setup_job
    fake.uid = "Cannot connect to target"
    assert Programmer(runner=fake).execute(job)["result"] == "失败"
    assert len(fake.calls) == 1
    with pytest.raises(ValueError):
        parse_uid("1FFFF7E8 = FFFFFFFF FFFFFFFF FFFFFFFF")


def test_manifest_tampering_no_connection(setup_job):
    job, fake = setup_job
    (job.firmware / "App单固件/O30i_GD32F503.bin").write_bytes(bytes(20))
    assert Programmer(runner=fake).execute(job)["result"] == "失败"
    assert not fake.calls


def test_read_is_not_production_success(setup_job):
    from dataclasses import replace
    job, fake = setup_job
    report = Programmer(runner=fake).execute(replace(job, action="read"))
    assert report["result"] == "读取完成" and len(fake.calls) == 1
    assert report["identity"]["id"] == 99


def test_occupied_slot_before_program(setup_job):
    job, fake = setup_job
    assert Programmer(runner=fake).execute(job)["result"] == "成功"
    fake.uid = "1FFFF7E8 = 22345678 AABBCCDD 11223344"
    report = Programmer(runner=fake).execute(job)
    assert report["result"] == "失败" and "已占用" in report.get("error", "") or "已有成功记录" in report.get("error", "")
    assert len(fake.calls) == 3


def test_read_lengths_match_real_failed_log(setup_job):
    job, fake = setup_job
    assert int("2048", 16) == 8264
    assert Programmer(runner=fake).execute(job)["result"] == "成功"
    assert "before_gains.bin 0x0807E000 0x800" in fake.calls[0]
    assert "after_gains.bin 0x0807E000 0x800" in fake.calls[1]
    assert 'after_app.bin" 0x08008000 0x28' in fake.calls[1]
