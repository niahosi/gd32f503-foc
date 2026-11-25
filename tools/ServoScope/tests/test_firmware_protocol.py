from pathlib import Path
import shutil
import subprocess

import pytest

from servoscope.protocol import ControlMode, ParamResponse, TelemetryFrame
from servoscope.protocol.g491 import G491Protocol


def test_current_firmware_packets(tmp_path):
    root = Path(__file__).resolve().parents[3]
    fw = root / "firmware"
    if not shutil.which("g++") or not (fw / "app/motor/axis.cpp").exists():
        pytest.skip("当前环境不具备固件主机编译条件")
    includes = [fw / "common", fw / "app/main", fw / "app/config", fw / "app/motor", fw / "app/comm", fw / "app/debug"]
    sources = [
        fw / "app/motor/axis.cpp",
        fw / "app/motor/controller.cpp",
        fw / "app/motor/trapezoid_trajectory.cpp",
        fw / "app/motor/encoder.cpp",
        fw / "app/motor/current_sense.cpp",
        fw / "app/motor/foc.cpp",
        fw / "app/motor/rotor_calibration.cpp",
        fw / "app/comm/legacy_protocol.cpp",
        fw / "app/main/device_config.cpp",
    ]
    binary = tmp_path / "协议桥接"
    subprocess.run(["g++", "-std=c++17", "-O1", *[f"-I{inc}" for inc in includes],
                    str(Path(__file__).with_name("协议固件桥接.cpp")),
                    *[str(src) for src in sources],
                    str(root / "tests/支持/Flash模拟.cpp"),
                    str(fw / "bsp/gd32f503/identity.c"), "-o", str(binary)], check=True)
    p = G491Protocol()
    requests = [p.encode_control_target(ControlMode.POSITION, -5), p.encode_status(),
                p.encode_param_write(0x41, .004), p.encode_param_read(0x41),
                p.encode_param_write(0x42, .5), p.encode_param_read(0x42),
                p.encode_param_write(0x20, .2), p.encode_param_read(0x20),
                p.encode_param_write(0x1A, 1), p.encode_param_read(0x1A),
                p.encode_hand(0, True), p.encode_param_read(0x1A)]
    result = subprocess.run([str(binary)], input="".join(r.hex() + "\n" for r in requests),
                            text=True, capture_output=True, check=True)
    responses = result.stdout.splitlines()
    assert len(responses) == len(requests) and responses[-2] == ""
    assert all(r for i, r in enumerate(responses) if i != len(responses) - 2)
    decoded = [p.feed(bytes.fromhex(response)) for response in responses]
    frame = next(e for e in decoded[1] if isinstance(e, TelemetryFrame))
    assert frame.channels[5:7] == (-5, -6)
    assert frame.channels[1] == .123
    for index, pid, expected in ((3, 0x41, .004), (5, 0x42, .5), (7, 0x20, .2), (9, 0x1A, 1), (11, 0x1A, 0)):
        assert any(isinstance(e, ParamResponse) and e.param_id == pid and e.value == expected
                   for e in decoded[index])
