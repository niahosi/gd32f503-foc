# 如何替换为你的实机 MCU 通信协议

ServoScope 的核心层 (`core/`) 与界面层 (`ui/`) **完全不感知字节帧格式**，只依赖 `src/servoscope/protocol/base.py` 中定义的标准领域对象：
- `TelemetryFrame`（实时遥测波形 + 状态机 + 故障码 + Vbus + 温度）
- `ParamResponse`（参数读/写回包）
- `TriggerCaptureFrame`（单次高速触发录波）
- `AckFrame`（指令应答）

因此，替换为你自己的下位机协议只需 **3 步**：

---

## 第 1 步：新建自定义协议文件

在 `src/servoscope/protocol/` 下新建 `my_mcu_protocol.py`，继承 `BaseProtocol` 并实现 `feed()` 和 `encode_*()`：

```python
from __future__ import annotations
import struct
from .base import (
    BaseProtocol, ControlMode, MotorState, ParamResponse,
    ProtocolEvent, SystemCommand, TelemetryFrame, TriggerEdge,
)

class MyMcuProtocol(BaseProtocol):
    name = "My Custom MCU Protocol"

    def __init__(self) -> None:
        super().__init__()
        self._buf = bytearray()

    def reset(self) -> None:
        super().reset()
        self._buf.clear()

    def feed(self, data: bytes) -> list[ProtocolEvent]:
        self._buf.extend(data)
        events: list[ProtocolEvent] = []
        # TODO: 按你自己的帧头 / 长度 / 校验拆包，构造 TelemetryFrame 或 ParamResponse
        # 示例：解析完成后 events.append(TelemetryFrame(...))
        return events

    def encode_control_target(self, mode: ControlMode, target: float) -> bytes:
        # TODO: 按你的下位机指令打包
        return struct.pack("<BBf", 0xA5, int(mode), float(target))

    def encode_system_command(self, cmd: SystemCommand, arg: int = 0) -> bytes:
        return b""

    def encode_param_read(self, param_id: int) -> bytes:
        return b""

    def encode_param_write(self, param_id: int, value: float) -> bytes:
        return b""

    def encode_trigger_arm(
        self, channel_index: int, edge: TriggerEdge, threshold: float, sample_count: int = 512
    ) -> bytes:
        return b""
```

---

## 第 2 步：注册到协议下拉列表

打开 `src/servoscope/protocol/__init__.py`，将你的协议加入 `PROTOCOL_REGISTRY`：

```python
from .my_mcu_protocol import MyMcuProtocol

PROTOCOL_REGISTRY = {
    "my_mcu": MyMcuProtocol,
    "default_binary": DefaultBinaryProtocol,
    "justfloat": JustFloatProtocol,
}
```

重启软件后，顶部工具栏的 **协议下拉框** 就会出现 `My Custom MCU Protocol`。

---

## 第 3 步：对齐参数表与波形通道名称

打开 `config/params.yaml`：
1. 修改 `telemetry_channels` 的 `index`、`name`、`unit`、`color`，与你下位机 `TelemetryFrame.channels` 的顺序对齐。
2. 修改 `parameters` 中每一项的 `id`、`name`、`type`、`min`、`max`，使其与固件里的参数表 ID 一致。无需修改任何 Python UI 代码，界面会自动渲染新的分组与参数。

---

## 附录：默认协议对应的 C11 结构体参考（供参考或直接复用）

如果你想先用默认协议快速跑通，下面是 MCU 端对应的小端打包结构（`__attribute__((packed))`）：

```c
#include <stdint.h>

#define SERVO_HDR_0 0xAAu
#define SERVO_HDR_1 0x55u

typedef struct __attribute__((packed)) {
    uint32_t timestamp_ms;
    uint8_t  state;        // 0:IDLE, 1:CALIBRATING, 2:CLOSED_LOOP, 3:FAULT
    uint16_t fault;        // Fault bitmask
    float    temp_c;
    float    ch[8];        // Iq_ref, Iq_fb, Id_fb, Vel_ref, Vel_fb, Pos_ref, Pos_fb, Vbus
} servo_telemetry_payload_t; // 43 bytes

typedef struct __attribute__((packed)) {
    uint8_t mode;          // 0:DISABLED, 1:OPENLOOP, 2:TORQUE_IQ, 3:VEL, 4:POS
    float   target;
} servo_set_target_payload_t; // 5 bytes
```

完整帧格式：`[0xAA, 0x55] + msg_id(1B) + len(1B) + payload(len B) + crc16_modbus(2B, LE)`，CRC 覆盖 `msg_id` 到 `payload` 末尾。
