# 上位机功能与界面交接

## 本次实现与运行边界

本次交付为源码、自动化测试和功能界面骨架。`core/jlink_programmer.py`、`ui/programmer_panel.py` 与原有量产测试未修改；`identity_programmed` 信号仍连接顶栏 ID 选择。Windows 的 `dist/ServoScope-O30i.exe` 已于2026-11-24重新打包，包含导入的美化 UI 及多轴、伺服测试台、RTT 功能。

主窗口默认原生 G491/F503 协议、`config/o30i.yaml`、ID99。多路总控提供五路预设 `[3,7,11,15,19]`，允许在合法单播 ID 范围 1～254 内动态增删。群控在物理总线上逐轴发送，不能保证 MCU 同步执行。

多轴 Mock 使用真实原生帧格式和五个独立三环模型，具备单轴离线注入。单轴 DefaultBinary Mock 提供有符号电流和浮点位置，用于扫频、摩擦、惯量和齿槽算法验证。DefaultBinary 和 JustFloat 线上格式没有设备 ID，实际串口只允许单轴；选择多个轴再启动 Mock 会自动切到原生虚拟总线。

G491/F503 未提供的 `Id/Iq_ref/Vel_ref/Vbus/Temp` 均保留 NaN。原生协议仅支持整数 rad 位置控制，只有电流绝对值，不能进行需要有符号电流的摩擦/惯量/齿槽辨识。测试台会显示“请补充协议或切 Mock 模式”。没有提供 Kt 时只能报告 J/Kt、B/Kt；填写 Nm/A 单位的 Kt 后才转换物理惯量和阻尼。

## 线程与安全约定

- 单串口只有一个在途原生事务，使用 `(device_id, cmd, address)` 匹配应答。超时不重发写命令。默认应答超时 40ms，帧间节流 1.5ms；每轴连续三次超时后按 1s 探活，收到合法回包恢复。调度参数应在连接前配置。
- 位置命令覆盖每轴未发送目标槽，并用 0x32 回复中的状态数据完成采样，不额外插入同轴查询。所有轴独立持有波形、参数、快照与超时状态。
- `estop()` 清除全部未发送命令和目标槽，先逐轴发送 0x20=0，再逐轴读取限流。覆盖全部激活 ID，包括未参与轮询的轴。已发送事务最多等待当前超时后处理停机。软件停机依赖串口与固件响应。
- 0xFF 只能保存左右手 0x1A，广播不等待应答并暂停自动轮询。修改手别后位置、恢复限流和其他写入受复位重连保护。每轴限流恢复只使用当前连接中读取过的合法非零值，复位协议清除记忆。
- `ServoController` 状态受 `state_lock`（RLock）保护。通过 `get_snapshot/get_snapshots/get_active_ids/get_axis_buffers/get_comparison_data` 读取界面数据；快照和统计为副本。直接遍历/修改 `axes`、`AxisContext`、`ParamManager` 时应持有 `state_lock`。不要直接修改 `focused_id`，应调用 `set_focused_axis()`。
- 波形缓冲内部加锁，`get_all/get_window` 返回 NumPy 副本，允许绘图线程或分析线程读取。ParamManager 本身不提供并发事务，参数编辑/导出应在控制器状态锁内完成。
- `connect/disconnect/set_protocol` 属于生命周期操作，应由同一 UI/管理线程调用；不要在串口回调中调用。持有 `state_lock` 时不得等待线程退出或调用扫描，以避免锁顺序倒置。
- `scan_bus()` 是阻塞接口，在后台线程调用；扫描独占总线，期间暂停常规轮询，停机队列可以抢在下一个扫描候选前执行；结束或异常后恢复监听集合。并发扫描会报错。
- 每个 ServoTestRunner 同时只运行一个测试。`start()` 启动后台线程，`run*()` 为阻塞接口；不要在 GUI 线程调用后者。`on_progress` 在工作线程执行，UI 使用 Qt Signal 转发。
- 测试持续检查故障、遥测新鲜度、峰值电流及位置跟随误差，并检查两次护栏检查间新增的所有采样点。取消、全局停机、掉线、越限或运行异常中止测试。开始测试前应连接并确认轴在线；测试不会自行恢复限流。
- 自动测试完成也会请求停机；开始下一项实机测试前需显式恢复限流。原生轴按现有安全语义恢复旧目标，操作时需确认机械空间。
- UI 只能配置参数、绑定接口、轮询结果和渲染。不得向 ui/ 移入协议编码、总线调度、数学分析或测试状态机。

## 公开 API 清单

下列签名依据本次源码生成，默认值以代码为准。公开属性中对象引用均不可替换，除特别说明外应通过方法操作。

### ServoController

公开运行属性：`axes: dict[int, AxisContext]`、`focused_id: int`、`signal_gen: ExcitationGenerator`、`protocol: BaseProtocol`、`transport: BaseTransport | None`、`request_timeout_s: float=0.04`、`min_frame_interval_s: float=0.0015`、`offline_probe_interval_s: float=1.0`、`estop_epoch: int`（只读停机代数）。

`device_id` 可写，为焦点轴的兼容代理；断开且只有一轴时赋新 ID 会替换单轴集合。`ring_buffer/param_manager` 只读代理到焦点轴。`state_lock` 为锁对象；`is_connected/is_mock` 为布尔属性。

```python
__init__(param_manager: ParamManager | None=None) -> None
@property state_lock()
@property device_id() -> int
@setter device_id(value: int) -> None
@property ring_buffer() -> TelemetryRingBuffer
@property param_manager() -> ParamManager
add_axis(device_id: int) -> None
remove_axis(device_id: int) -> None
set_active_ids(ids: list[int]) -> None
set_axis_enabled(device_id: int, enabled: bool) -> None
set_focused_axis(device_id: int) -> None
get_active_ids() -> list[int]
get_axis_buffers() -> dict[int, TelemetryRingBuffer]
@property is_connected() -> bool
@property is_mock() -> bool
set_protocol(key: str) -> None
connect_serial(port: str, baudrate: int) -> None
connect_mock(telemetry_hz: float=1000.0, add_noise: bool=True, active_ids: list[int] | None=None, native: bool=False) -> None
disconnect() -> None
send_raw(data: bytes) -> None
scan_bus(candidate_ids: list[int], timeout_s: float=0.05) -> list[int]
estop() -> None
enable_motor(device_id: int | None=None) -> None
calibrate_motor() -> None
clear_fault() -> None
save_flash() -> None
set_control_target(mode: ControlMode, target: float, device_id: int | None=None) -> bool
read_param(param_id: int, device_id: int | None=None) -> None
read_all_params() -> None
set_hand(hand: int, broadcast: bool=False) -> None
write_param(param_id: int, value: float) -> None
write_modified_params() -> int
arm_trigger_scope(channel_index: int, edge: TriggerEdge, threshold: float, sample_count: int=512) -> None
start_excitation(mode: ControlMode, config: SignalConfig, device_ids: list[int] | None=None) -> None
stop_excitation() -> None
get_snapshot(device_id: int | None=None) -> DeviceSnapshot
set_multi_targets(targets: dict[int, float], mode: ControlMode=ControlMode.POSITION) -> None
enable_all_axes() -> None
zero_all_targets() -> None
stop_axis(device_id: int) -> None
zero_position() -> None
start_param_identification() -> None
start_cogging_calibration() -> None
trajectory_move(target_pos: float, max_vel: float, max_accel: float) -> None
drain_logs() -> list[tuple[str, str]]
drain_param_updates() -> list[ParamResponse]
drain_trigger_captures() -> list[TriggerCaptureFrame]
get_snapshots() -> dict[int, DeviceSnapshot]
get_comparison_data(dimension: str, device_ids: list[int], window_s: float=5.0) -> dict
```

### AxisContext

| 属性 | 类型 | 初始值 |
| --- | --- | --- |
| `device_id` | `int` | `构造时必填` |
| `param_manager` | `ParamManager` | `构造时必填` |
| `ring_buffer` | `TelemetryRingBuffer` | `field(default_factory=TelemetryRingBuffer)` |
| `enabled` | `bool` | `True` |
| `online` | `bool` | `False` |
| `snapshot` | `DeviceSnapshot` | `field(default_factory=DeviceSnapshot)` |
| `latest_channels` | `tuple[float, ...]` | `(float('nan'),) * 8` |
| `timeout_streak` | `int` | `0` |
| `next_probe_time` | `float` | `0.0` |
| `latest_target` | `bytes | None` | `None` |
| `last_reply` | `float` | `0.0` |
| `rx_hz` | `float` | `0.0` |

`enabled` 只决定自动轮询；不阻止明确的单轴命令，也不排除全局停机。`snapshot` 是内部遥测基础快照，连接、统计、时效与手别锁等动态字段应通过 `get_snapshot(id)` 获取。`latest_target` 为尚未发送的位置请求 bytes，最多一条。`last_reply/next_probe_time` 使用 perf_counter 单调时钟；ring_buffer 时间为协议时间基准。

数据类构造参数为上表各字段；未给默认值的字段必填。

### DeviceSnapshot

| 属性 | 类型 | 初始值 |
| --- | --- | --- |
| `connected` | `bool` | `False` |
| `is_mock` | `bool` | `False` |
| `state` | `MotorState` | `MotorState.IDLE` |
| `fault` | `int` | `0` |
| `vbus` | `float` | `float('nan')` |
| `temperature_c` | `float` | `float('nan')` |
| `rx_hz` | `float` | `0.0` |
| `stats` | `ProtocolStats | None` | `None` |
| `reply_age_s` | `float` | `float('inf')` |
| `hand_restart_required` | `bool` | `False` |
| `hand_broadcast` | `bool` | `False` |
| `device_id` | `int` | `0` |
| `online` | `bool` | `False` |
| `latest_channels` | `tuple[float, ...]` | `(float('nan'),) * 8` |

数据类构造参数为上表各字段；未给默认值的字段必填。

### ServoTestRunner

公开属性：`controller`（控制器引用）、`on_progress(progress_0_to_1, status_text)`（回调）、`result: TestResult | None`（最近结果）、`results: list[TestResult]`（报告历史）、`running: bool`（运行状态）。UI 读取完成状态后再导出结果；同一控制器避免同时启动多个 Runner。

```python
__init__(controller, on_progress=None) -> None
cancel() -> None
join(timeout: float | None=None) -> bool
start(test: str, config) -> threading.Thread
run(test: str, config) -> TestResult
run_step(config: StepTestConfig) -> TestResult
run_endurance(config: EnduranceConfig) -> TestResult
run_bode(config: BodeTestConfig) -> TestResult
run_identification(config: IdentificationConfig) -> TestResult
analyze_recent(kind: str, device_ids: list[int] | None=None, window_s: float=10.0, torque_constant: float | None=None, datasets=None) -> TestResult
export_markdown_report(path) -> None
```

## 算法与结果约定

- `StepTestConfig/EnduranceConfig/BodeTestConfig/IdentificationConfig` 与 `SafetyLimits` 是纯 dataclass。测试失败和取消以 `TestResult(passed=False, status=原因)` 返回；能力校验在运动命令前完成。`axes` 字典以设备 ID 为键，保存指标、每轮数据和判定。
- 阶跃测试使用指令幅值计算超调、10%～90% 上升时间和 ±2% 调节带，同时输出端点误差、Peak/RMS 电流。往复重复定位分别统计 A/B 端点，避免把两个端点的差异混成重复精度。
- FFT 先过滤 NaN、按时间排序去重，再插值到均匀时间网格；只有主机轮询采样，不能验证电流环高频纹波。全 NaN、采样不足、无阶跃等输入抛中文 ValueError。
- 锁相正弦拟合同时去除直流与线性漂移；Bode 输出相对首个低频点的 -3.0103dB 带宽，在未扫到交点时为 None。主机激励更新率 50Hz，测试频点限制在 20Hz 以下，并检查实际采样间隔。相位为各点主值，没有虚构未测带宽。
- 摩擦模型为 Iq = B/Kt·速度 + Ic·sign(速度) + 偏置；惯量模型另包含 J/Kt·角加速度，提供 R² 并拒绝秩不足。实时摩擦使用四档正反速度稳态段；离线摩擦取低加速度样本，需审查其准稳态假设。
- 齿槽按机械角度分箱，输出去均值脉动的峰峰值、RMS、完整空间阶次谱及主阶次。需覆盖约一机械周且至少 75% 分箱有效；整数 rad 原生角度不能可靠辨识齿槽阶次。1x、2x 或极槽阶次只表示谱线，不能单凭谱线认定机械故障。
- `export_multi_axis_csv` 使用各轴时间戳并集对齐，未在该时刻采样的单元格为 NaN，不制造同步采样。C11 参数头文件导出当前编辑值、合法宏名和数值后缀，不替用户把物理量换算为 MCU 寄存器原始值。

## 冒烟测试控件契约

命令：`QT_QPA_PLATFORM=offscreen python -m servoscope --smoke-test /绝对路径/冒烟.json`。无需串口和 J-Link，生成同名 PNG 与 JSON，随后退出。Windows 可不设 QT_QPA_PLATFORM。

| 窗口属性 / 接口 | JSON 字段 / 约束 |
| --- | --- |
| `controller.protocol.name` | `protocol` |
| `controller.param_manager.params/channels` | `parameters/channels`（默认 15/8） |
| `controller.is_connected` | `connected`（默认 false） |
| `control_panel.current_mode()` | `mode`（默认位置 4） |
| `control_panel.combo_mode.count()` | `position_only`（默认两个选项） |
| `control_panel.chk_live_send.isChecked()` | `live_send`（默认 false） |
| `main_tabs.count()/widget()/tabText()` | `main_tabs` 共四页，顺序固定 |
| `programmer_panel` | `jlink_panel` 要求是第四页 widget(3) |
| `multi_axis_panel` | `multi_axis_panel` 要求是第二页 widget(1) |
| `servo_test_panel` | `servo_test_panel` 要求是第三页 widget(2) |
| `spin_device_id.value()` | `default_device_id`（默认 99） |
| `programmer_panel.exe.text()` | `jlink_path` |
| `programmer_panel.firmware.text()` | `firmware_folder` |
| `control_panel.chk_hand_broadcast.isChecked()` | `broadcast_hand_default`（默认 true） |

保留 `programmer_panel.identity_programmed -> spin_device_id.setValue` 绑定。新增 `combo_focus` 切换精调焦点；`multi_axis_panel.focus_requested(int)` 用于跳转精调；`scope_widget.active_dataset()` 提供当前暂停/导入数据，`scope_widget.set_track("position"/"velocity"/"current"/"all")` 预留分轨接口。

## 界面文件职责

| 文件 | 职责 |
| --- | --- |
| `__init__.py` | 导出窗口与既有主题。 |
| `control_panel.py` | 单轴模式/目标/驱动命令及激励配置，按协议能力显示可用控件。 |
| `main_window.py` | 四主分页、连接入口、焦点轴、全局空格停机、40Hz UI 刷新、量产信号绑定。 |
| `multi_axis_panel.py` | 节点表、预设、后台扫描按钮、群控绑定、选轴与比较曲线；不执行数学分析。 |
| `param_panel.py` | 参数树编辑与导入导出入口，包括 C11 头文件。 |
| `programmer_panel.py` | 既有量产烧录操作和独立 QThread 生命周期；完整保留，不迁移进测试引擎。 |
| `scope_widget.py` | 波形渲染、游标、分轨入口、FFT/阶跃结果展示、CSV 文件对话框；算法调用 core。 |
| `servo_test_panel.py` | 四个测试子页、能力按钮、配置 dataclass、进度信号、离线数据绑定及报告导出。 |
| `terminal_panel.py` | 日志与原始终端输入入口，原生安全验证仍在控制器。 |
| `theme.py` | 既有统一视觉主题；本次未新增复杂样式。 |

## 验证与复现

在 ServoScope 目录执行：

```bash
QT_QPA_PLATFORM=offscreen .venv/bin/python -m pytest -v
QT_QPA_PLATFORM=offscreen .venv/bin/python -m servoscope --smoke-test /tmp/ServoScope冒烟.json
```

测试覆盖原有协议/烧录/串口生命周期、五轴全在线、写目标捎带状态、逐轴限流记忆、离线退避恢复、全轴停机、扫描、NaN 分析、已知模型拟合、空间阶次、测试引擎端到端、取消/护栏和四分页冒烟。没有连接真实电机或 J-Link 执行本次联调，没有验证 Windows 新版 EXE。

本次 Linux / Python 3.12.3 验证结果：`pytest -v` 共 **59 项全部通过**，包括原有 32 项与新增 27 项；独立进程从工程外目录启动冒烟测试成功，保留原 JSON 字段并验证四主分页、默认 ID99 和 15 项原生参数。

## RTT 高速通道交接

本次新增 `transport/rtt_transport.py`，提供 `JLinkRttTransport` 和 `TcpRttTransport`，均继承 BaseTransport 并从 `servoscope.transport` 导出。该模块不在导入时加载 pylink：TCP、串口、Mock 和其他功能无需该包；J-Link 直连时缺包会提示安装 `pylink-square>=1.2.0`。requirements.txt 与 pyproject.toml 已声明此依赖。真实直连还需安装 SEGGER J-Link 软件提供的 DLL / 共享库。

### 控制器新增接口

```python
@property
is_rtt() -> bool

@property
transport_mode() -> str

connect_rtt(
    mode: str = "jlink", *,
    chip_name: str = "GD32F503CE", speed_khz: int = 4000,
    serial_no: str = "", up_channel: int = 1, down_channel: int = 1,
    rtt_address: int | None = None,
    host: str = "127.0.0.1", port: int = 19021,
    sample_rate_hz: float | None = None,
) -> None
```

`transport_mode` 为只读动态属性，返回 `disconnected / serial / rtt_jlink / rtt_tcp / mock`；异常掉线后即时返回 disconnected，不依赖 UI 定时刷新修正状态。`is_rtt` 只在有效 RTT 连接期间为 True。

`connect_rtt/disconnect` 仍属于生命周期操作，由同一个 UI/管理线程调用；不得持有 state_lock 等待接收线程退出。RTT 连接不会切换当前协议：G491 复用原有 TDMA 调度、读参数与广播/限流保护；DefaultBinary/JustFloat 不自动发送查询或读取参数，只被动接收固件推流。后两种格式没有设备 ID，连接前需仅保留一个轴。

连接前清空旧的会话状态和波形，焦点轴缓冲替换为 200000 点；UI 不应缓存 ring_buffer 引用，每次通过 controller.ring_buffer 或 get_axis_buffers() 获取。按 20kHz 采样可保留约 10 秒。收到回包的在线新鲜度仍按主机单调时钟计算，与波形采样时间轴分开。

`sample_rate_hz=None` 不覆盖 JustFloat 现有采样率；传入正数应用该采样率，传入 0 明确选择主机收包时间。协议 reset 清除帧索引。采样率必须与固件实际输出一致；固定采样率合成时间轴无法检测无序号的固件丢样，不代表实测 MCU 时间。

### 传输层 API 与线程约定

```python
JLinkRttTransport(
    chip_name="GD32F503CE", interface="SWD", speed_khz=4000,
    serial_no="", up_channel=1, down_channel=1, rtt_address=None,
    reset_on_connect=False, poll_interval_s=0.001, read_chunk_size=4096,
    *, jlink_factory=None, ready_timeout_s=2.0, write_timeout_s=1.0,
)
TcpRttTransport(host="127.0.0.1", port=19021, timeout=0.05)
```

两个传输类均实现 `connect()/send(data: bytes)/disconnect()` 及只读 `is_connected`，并沿用 BaseTransport.set_callbacks(on_rx, on_error)。构造参数在连接前验证；配置在连接期间不得直接修改。

- 每条连接只有一个守护 RX 线程。有数据立即交给协议解析，不经 Qt 信号逐帧推送；UI 保持 40Hz 轮询。
- J-Link 的读、写、停止和关闭共用 I/O 锁；完整 send 另有发送锁，防止多线程分块发送时交错帧。回调不持有这些锁。RTT Down 部分写入时仅继续未写尾部，不重发已成功写入的字节；持续无进展达到 write_timeout_s 时关闭连接并提示错误。
- disconnect 设置停止事件后释放探针或 shutdown/close socket，再 join 接收线程；不在接收线程中 join 自己。J-Link 非阻塞读与关闭通过 I/O 锁串行；TCP shutdown 唤醒 recv。函数返回时外部调用的接收线程已退出。错误路径同样先释放资源，再通知 on_error；没有自动重连或整条命令重发。
- `jlink_factory` 接收无参工厂，可注入 SDK 替身进行单元测试，不需要安装 pylink 或连接硬件。
- 直连默认不显式调用 reset/halt/go。已核对 [PyLink 官方接口](https://pylink.readthedocs.io/en/latest/pylink.html)：实际 connect 不提供 reset 关键字，因此使用 `connect(chip_name, speed=...)`；只有传输构造显式设置 reset_on_connect=True 时才调用 `reset(halt=False)`。若注入适配器支持 reset 关键字，则直接传该标志。UI 和控制器不开放自动复位，始终使用 False。
- RTT 控制块最多等待默认 2 秒，并检查配置的 Up/Down 通道存在；失败时尝试 rtt_stop，且无论 stop 是否异常都尝试 close。连接失败通过异常返回，运行中读写/对端关闭通过 on_error 通知。
- 直连独占物理探针；多探针填写序列号。Ozone 已占用探针时改用它提供的 RTT TCP 服务，不能让两个程序同时直连同一探针。TCP 服务的实际 RTT 通道由服务端选择，UI 中 Up/Down 和控制块地址仅适用于直连。

### 高速数据格式

`JustFloatProtocol(expected_channels=8, sample_rate_hz=None)` 兼容原构造。正采样率下，第 k 个有效帧的时间为 k/Fs，第一帧为 0；同一批接收的 1000 帧也保持 50μs 间隔（Fs=20000）。默认 None 保留 perf_counter 主机时间。

DefaultBinary 保持原 `MsgId.TELEMETRY=0x20` 和毫秒编码不变。新增 `MsgId.TELEMETRY_HS=0x23` 与 `encode_telemetry_hs(timestamp_us, state, fault, temperature_c, channels)`；解码使用微秒单位，连接内展开 uint32 回绕，reset 清除回绕状态。

载荷仍为小端 `<IBHf8f`，43 字节：uint32 时间戳、uint8 状态、uint16 故障、float32 温度和 8 个 float32 通道。含头、消息号、长度和 CRC16 的完整帧为 49 字节。不要将 0x20 的毫秒和 0x23 的微秒计数混作同一物理时间基准；连续波形应由固件选择一种统一时基。

本次只实现上位机，未修改 MCU 固件。实际固件需初始化 RTT 控制块、对应通道，并输出所选择的协议字节流；原生串口固件不会因切换连接入口自动获得 RTT 功能。

### 新增 UI 控件契约

仍默认串口入口、g491 协议、ID99、四主分页和原有 smoke-test JSON 字段。RTT 配置条默认折叠，展开后操作；没有增加复杂 QSS。

| 控件属性 | 用途与默认值 |
| --- | --- |
| `rtt_group` / `rtt_options` | 可折叠配置条；默认不勾选、不连接 |
| `combo_rtt_mode` | jlink / tcp；默认 jlink |
| `combo_rtt_chip` | 可编辑；默认 GD32F503CE，预设 STM32G491KC、Cortex-M4 |
| `spin_rtt_speed` | 默认 4000 kHz |
| `edit_rtt_serial` | 留空自动选择单探针 |
| `spin_rtt_up` / `spin_rtt_down` | 默认均为 1 |
| `edit_rtt_address` | 默认空；支持 0x20000000 等整数字符串 |
| `edit_rtt_host` / `spin_rtt_port` | 127.0.0.1 / 19021 |
| `spin_rtt_sample_rate` | 默认 20000Hz；0 表示主机时间，只影响 JustFloat |
| `btn_rtt_connect` | 连接 RTT / 断开 RTT |

新增 `_toggle_rtt_connect` 只负责收集控件值和调用控制器；`_sync_rtt_controls` 处理连接状态与模式对应的控件可用性。RTT 连接前检查 programmer_panel.busy，烧录时提示并拒绝连接。ProgrammerPanel 原有的 controller.disconnect() 会同步释放 RTT，量产代码与 identity_programmed 信号保持原样。

### RTT 验证范围

`tests/test_rtt_transport.py` 通过模拟探针验证热挂载、实际 SDK 签名适配、搜块失败回滚、分块吞吐、部分写入、无进展超时、各阶段异常及探针释放；通过本机真实 TCP socket 验证双向收发、EOF 和接收线程退出。另覆盖批量 JustFloat/FFT、0x23 编解码与回绕、控制器被动流和原生多轴 RTT 生命周期、UI 默认值与烧录互斥。未连接真实探针或目标电机，未重新打包 Windows EXE。

RTT 关闭时控制器先发出停止信号并释放 RTT 资源，以唤醒等待 Down 缓冲空间的发送，再完整 join 原生轮询线程；避免仅等待固定超时后丢失仍活跃的线程引用。RX 吞吐显示按每批实际帧数与批间接收时间估算，不将同批多帧的零时间差误算为 MHz 级速率。

本次 RTT 验收结果：`QT_QPA_PLATFORM=offscreen .venv/bin/python -m pytest -v` 共 **87 项全部通过**（保留原有 59 项，新增 RTT 28 项）。指定 `--smoke-test /tmp/ServoScope冒烟.json` 命令退出码 0，JSON 和 PNG 均生成；原有字段、默认 g491、ID99、15 项参数、8 个通道和四分页顺序保持一致。J-Link 量产模块及其既有测试文件未修改。验收环境未安装 pylink-square，直接探针操作由 Mock 验证，TCP 由真实本机 socket 回环验证。

## 新版 UI Windows 打包验证

2026-11-24 已将 ServoScope_UI_Polished 的 UI 合入并完成 Windows x64 单文件打包。Linux 原有87项测试全部通过；Windows EXE 从工程外的临时目录启动冒烟测试，退出码0，默认 g491、ID99、15项参数、8个通道、四主分页与原有JSON契约均通过。dist/界面预览.png 来自实际 Windows EXE，dist/验证报告.json 为对应报告。构建环境新增 pylink-square 2.1.0，已核对产物包含 pylink、psutil、RTT 与 FOC 控件模块。没有连接实际电机、RTT探针或执行烧录。
