请在当前 `ServoScope` 仓库基础上，新增**「上位机直连 SEGGER RTT」**高速通信通道，并严格遵守 `docs/UI_HANDOVER.md` 中的全部线程安全约定、原有 59 项 `pytest` 测试以及 `main.py --smoke-test` 契约。

> **分工边界**：本次只实现 RTT 传输层、控制器集成、协议时间戳适配、单元测试与最小可用 UI 控件，**不要手写复杂 QSS 美化样式**（视觉将在下一步统一精修）。

---

## 1. 新增依赖与可选降级
- 在 `requirements.txt` 与 `pyproject.toml` 中将 `pylink-square>=1.2.0` 加为依赖（或在无该包时优雅降级提示安装，确保 `TcpRttTransport` 与全部非 RTT 测试在不装 `pylink-square` 的环境下也能正常运行）。

## 2. 传输层实现：`src/servoscope/transport/rtt_transport.py`
继承现有 `BaseTransport`，实现两种 RTT 模式，均采用独立守护线程高速读取、带锁发送、断线自动清理资源并回调 `on_error`：

### 2.1 `JLinkRttTransport(BaseTransport)`（上位机直连 J-Link 探针）
- 构造参数：
  - `chip_name: str = "GD32F503CE"`（常用可选预设含 `GD32F503CE`、`STM32G491KC`、`Cortex-M4` 等）
  - `interface: str = "SWD"`
  - `speed_khz: int = 4000`
  - `serial_no: str = ""`（空表示自动连单探针，多探针按序列号打开）
  - `up_channel: int = 1`、`down_channel: int = 1`
  - `rtt_address: int | None = None`（None 时自动搜索 `_SEGGER_RTT` 控制块；支持手填如 `0x20000000` 加速定位）
  - `reset_on_connect: bool = False`（默认**不复位**热挂载，避免运行中的电机突然失控重启！）
  - `poll_interval_s: float = 0.001`、`read_chunk_size: int = 4096`
- `connect()` 流程：
  1. 支持注入 `jlink_factory`（用于单元测试 Mock，不依赖真实 J-Link DLL）。
  2. 打开探针 -> 设 SWD 与速率 -> `connect(chip_name, reset=reset_on_connect)` -> `rtt_start(block_address=rtt_address)` -> 等待 RTT 控制块就绪（超时如 2.0s 报清晰中文错误并确保 `close()` 释放探针）。
  3. 启动后台 RX 线程循环 `rtt_read(up_channel, read_chunk_size)`，有数据直接调用 `on_rx(bytes(raw))`；无数据时短休眠 `poll_interval_s`。
- `send(data)`：加锁分块调用 `rtt_write(down_channel, list(data))`；异常时关闭连接并触发 `on_error`。
- `disconnect()`：停止线程 -> 尝试 `rtt_stop()` -> 确保 `close()` 彻底释放物理 J-Link（供 `ProgrammerPanel` 或 Ozone 立即复用）。

### 2.2 `TcpRttTransport(BaseTransport)`（挂载 Ozone / J-Link RTT Server）
- 构造参数：`host: str = "127.0.0.1"`、`port: int = 19021`、`timeout: float = 0.05`。
- 用标准库 `socket` 建立 TCP 连接（开启 `TCP_NODELAY`），后台线程持续 `recv(4096)` 喂给 `on_rx`，`send()` 走 `sendall()`；服务端断开（`recv` 返回 `b""`）时干净断开并通知 `on_error`。

## 3. 高速采样时间基准与协议适配
- **解决 RTT 批量读出时间戳塌缩**：
  - 在 `JustFloatProtocol` 增加可选参数 `sample_rate_hz: float | None = None`（默认 `None` 保持原行为兼容旧测试）。当 `sample_rate_hz > 0` 时，采用合成单调时间轴 `frame_index / sample_rate_hz`，避免一次 `rtt_read` 读出几十帧挤在同一个 `perf_counter()` 时刻导致波形叠压和 FFT 失真。
  - 在 `DefaultBinaryProtocol` 兼容现有 `0x20` 帧不变的前提下，允许通过可选微秒级高速帧（如新增 `MsgId.TELEMETRY_HS = 0x23`，载荷为 `timestamp_us: uint32` + `state: uint8` + `fault: uint16` + `temp_c: float32` + `8 x float32`，总计 43B 与 `0x20` 等长但时间分辨率达 1μs）解析出 `TelemetryFrame`。
- 在 `TelemetryRingBuffer` 或 `ServoController.connect_rtt()` 中，RTT 连接时将当前焦点轴环形缓冲容量提升至 `200_000`（足以在 20kHz 下连续缓存 10 秒）。

## 4. `ServoController` 集成（`src/servoscope/core/controller.py`）
- 新增公开属性：`@property def is_rtt(self) -> bool` 和 `transport_mode: str`（`"disconnected" / "serial" / "rtt_jlink" / "rtt_tcp" / "mock"`）。
- 新增方法（生命周期操作，遵循 `docs/UI_HANDOVER.md` 线程约定，不破坏 `connect_serial` / `connect_mock`）：
  ```python
  def connect_rtt(
      self,
      mode: str = "jlink",  # "jlink" 或 "tcp"
      *,
      chip_name: str = "GD32F503CE",
      speed_khz: int = 4000,
      serial_no: str = "",
      up_channel: int = 1,
      down_channel: int = 1,
      rtt_address: int | None = None,
      host: str = "127.0.0.1",
      port: int = 19021,
      sample_rate_hz: float | None = None,
  ) -> None: ...