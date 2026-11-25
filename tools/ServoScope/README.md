> F503 实板单轴测试新增 RTT 双向调试与16通道诊断，请先看 [单轴RTT与测试台联调](单轴RTT与测试台联调.md)。默认只测焦点轴，多轴用于工况联调。

> 当前工程已适配 O30i G491 / F503 原生串口，Windows 启动入口为 `dist/ServoScope-O30i.exe`。
> 请先阅读 [串口适配与运行说明](串口适配与运行说明.md)。下文通用 CRC16 协议、Mock 和高速录波说明属于原始框架，不能直接用于当前固件。

# ServoScope

## 多轴与伺服测试功能（源码版）

新增单串口多 ID 的 TDMA 轮询、五路预设和动态节点管理、独立限流记忆、离线退避、总线扫描及全轴停机。
界面分为单轴精调、多路总控、伺服测试台和 J-Link 量产烧录四页。J-Link 量产模块保持原实现。
测试台提供阶跃、往复、扫频、实时/离线辨识及 Markdown 报告；支持多轴 CSV 与 C11 参数头文件导出。

使用源码启动 `python -m servoscope`。断开时可选择协议：原生多轴 Mock 用于验证群控和掉线；
需要有符号电流的辨识可切换 `default_binary`，保留一个节点后启动单轴 Mock。
原生协议只提供整数 rad 位置和电流绝对值，能力不足的测试会明确提示。
当前 `dist/ServoScope-O30i.exe` 已于2026-11-24重新打包，包含新版 UI、多轴总控、伺服测试台与 RTT 功能。

接口、线程约定、UI 职责及冒烟测试字段详见 [界面交接文档](docs/UI_HANDOVER.md)。


跨平台无刷伺服 / FOC 电机调试上位机（Python 3.10+ / PySide6 / PyQtGraph）。

## 核心特性

- **分层解耦架构**：通信层 (`transport/`)、协议层 (`protocol/`)、核心数据层 (`core/`)、界面层 (`ui/`) 严格分离，后续更换自定义 MCU 通信协议无需改 UI。
- **高频示波器不卡顿**：后台串口线程写入预分配 NumPy 环形缓冲，主界面以固定 40Hz 定时刷新 + 降采样渲染，1kHz~5kHz 实时多通道丝滑流畅。
- **内置真实闭环 Mock 仿真电机**：无需连接实体驱动板，点击顶部「启动 Mock 仿真电机」即可体验三环级联控制、修改 PID 实时改变超调与震荡、故障注入与清除、以及 10kHz 单次触发录波。
- **调试分析工具齐备**：
  - 全局红色急停按钮（支持键盘 `Space` 快捷键立即失能）
  - 阶跃 / 方波 / 正弦波激励发生器
  - 双十字游标测量（实时计算 `Δt`、频率 `1/Δt`、`Δy`）
  - 一键阶跃响应指标分析（10%~90% 上升时间、超调量 %、±2% 调节时间、稳态误差）
  - 一键 FFT 频谱分析（线性 / dB 切换、主频峰值自动标注）
  - 单次触发高速录波（Trigger Scope）
  - 波形 CSV 导出与离线回放
  - 元数据驱动参数表（`config/params.yaml`），支持未下发高亮、JSON 导入/导出、保存 Flash
  - 额外内置 VOFA+ `JustFloat` 协议接收模式

## 快速启动

```bash
# 1. 创建并激活虚拟环境（推荐）
python -m venv .venv
# Windows PowerShell:
.\.venv\Scripts\Activate.ps1
# Linux / macOS:
source .venv/bin/activate

# 2. 安装依赖与本项目（可编辑模式）
pip install -r requirements.txt
pip install -e .

# 3. 启动上位机
python -m servoscope
```

## 无硬件快速体验流程

1. 启动后点击顶部绿色按钮 **「启动 Mock 仿真电机」**（自动按 1kHz 推流并同步右侧参数表）。
2. 在左侧面板选择 **速度环 (Velocity)**，在下方激励发生器中点击 **「启动激励」**（默认 0.5Hz 方波）。
3. 观察中央示波器中 `Vel_ref` / `Vel_fb` 与 `Iq_ref` / `Iq_fb` 的跟随曲线。
4. 在右侧 **参数表** 中把 `VelocityLoop -> 速度环 Kp` 改大（例如 `0.45`）或 `Ki` 改大（例如 `12.0`），单元格变黄后点击 **「写入修改项」**，即可立刻看到速度环出现明显超调/震荡。
5. 点击示波器顶部 **「暂停」** -> **「阶跃指标」** 或 **「FFT 频谱」** 查看量化指标；随时按键盘 **空格键 (Space)** 触发急停。

## 运行单元测试

```bash
pytest -v
# 或不装 pytest 直接运行标准库测试：
PYTHONPATH=src python -m unittest discover -s tests -v
```

## 替换为自己的通信协议

详见 [`docs/PROTOCOL_ADAPTATION.md`](docs/PROTOCOL_ADAPTATION.md)。

## RTT 高速连接（源码版）

展开顶栏下方“RTT 参数与连接”，可选择 J-Link 直连或 RTT TCP；默认仍使用原生串口入口。
直连默认芯片 GD32F503CE、SWD 4000kHz、Up/Down 通道1，并且不复位目标；需要 `pylink-square>=1.2.0` 和 SEGGER J-Link 驱动库。
使用 Ozone 的 RTT 服务时选择 TCP，默认地址 127.0.0.1:19021，无需 pylink。

RTT 继续使用当前选定协议：G491 复用原生轮询；DefaultBinary/JustFloat 被动收流，需只保留一个节点。
JustFloat 可填写实际采样率（默认 20000Hz），或填0使用主机时间；DefaultBinary 支持新增0x23微秒遥测。
焦点轴波形缓冲扩大到200000点。固件需提供 RTT 控制块及对应协议输出，本次没有修改固件。
完整 API、线程规则和 UI 控件见 [界面交接文档](docs/UI_HANDOVER.md#rtt-高速通道交接)。
