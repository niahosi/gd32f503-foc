# ADC 观测调试

> 本页为历史调试记录。当前入口已统一到 Axis；旧数字命令和全局变量请勿照用，见[轴控制入口与数据整理](轴控制入口与数据整理.md)。

本文保留电气推导和上一阶段 TIMER4 采样说明。当前已切换 TIMER0 同步触发，
执行链路和上板变量以[PWM 同步采样调试](PWM同步采样调试.md)为准。

## 当前范围

编码器的计数和速度已由用户确认会随转动变化。本次增加三相电流检测引脚和母线电压的 ADC 观测。
PE0、PB14 继续保持低电平，TIMER0 停止且主输出关闭。不要为了看电流而在调试器中直接改使能位。

按 ODrive 的思路分开硬件采样、零偏状态和测量有效性；本次没有移植其驱动芯片参数或连续零偏滤波。
采样周期及建立/平均流程参考 G491，电气参数全部依据当前原理图和 MP6543H 手册重新推导。
参考 [ODrive 测量与零偏回调](https://github.com/odriverobotics/ODrive/blob/master/Firmware/MotorControl/motor.cpp)。

## 电气参数

原理图 `硬件资料/LH16U-RCB-V1.4.pdf` 第 4 页 MOTOR1：

| 项目 | 当前电路 |
| --- | --- |
| 驱动芯片 | U11，MP6543HGL-Z，EN/PWM 版本 |
| SOA | PA0，ADC0 通道 0；R39/R43 各 9.1 kΩ，C47 为 33 pF |
| SOB | PA4，ADC0 通道 4；R41/R45 各 9.1 kΩ，C37 为 33 pF |
| SOC | PA5，ADC0 通道 5；R47/R49 各 9.1 kΩ，C38 为 33 pF |
| 母线 | PB1，ADC0 通道 9；R62 为 15 kΩ，R63 为 1 kΩ，C58 为 100 nF |
| ADC 参考 | VDDA/VREFP 接 MT3.3V_1，标称 3.3 V |
| ADC 精度、时钟 | 12 位右对齐、42 MHz |

第 5～8 页对应电机板使用同样的采样电阻值。
参数集中在 `include/adc_config.hpp`，不套用 G491 的 1.83 A 满量程。

MP6543H 手册式 (1) 给出 SO 输出相对偏置电压的关系，电流镜比例典型为 1:4000。
上下电阻构成戴维南等效电路，不能将单只 9.1 kΩ 当作检测电阻：

```text
R等效 = 9.1 kΩ || 9.1 kΩ = 4.55 kΩ
V零点 = 3.3 × 9.1 / (9.1 + 9.1) = 1.65 V
V引脚 = raw × 3.3 / 4095
I检测 = (V引脚 - 1.65) × 4000 / 4550
每计数 = 0.708449 mA
理想 ADC 量程 ≈ ±1.45055 A

V母线 = raw_bus × 3.3 / 4095 × (15k + 1k) / 1k
      = raw_bus × 52.8 / 4095
12 V 对应 raw_bus ≈ 931
```

该电流方向遵循芯片的 LS 检测公式，尚未定义后续 FOC 的相电流方向。
芯片只检测低侧 MOSFET 中的电流；后续必须核对有效导通窗口、PWM 相序和电流符号。
量程是模拟链和 ADC 的理论范围，不是软件电流限制，也不是硬件过流保护阈值。
电流镜有比例误差，电阻和实际 VDDA 也有误差，当前值只是标称换算。
依据 [MP6543H 官方手册，第 7、15～16 页](https://www.monolithicpower.com/en/documentview/productdocument/index/version/2/document_type/Datasheet/lang/en/sku/MP6543HGL-Z)。

## 采样链路

```text
TIMER4 更新事件，50 kHz
  → TRIGSEL → ADC0 常规序列：PB1 母线
  → 自动插入序列：PA0、PA4、PA5 三相
  → 插入序列结束 EOIC 中断，优先级 0
  → 读取四路锁存结果 → current_sense.observe
```

TIMER4 无输出引脚，只产生内部触发。APB1 为 63 MHz、定时器时钟为 126 MHz，
预分频 125、重装值 19，产生 `126 MHz / 126 / 20 = 50 kHz`。
编码器仍由 TIMER3 以 5 kHz 更新，优先级为 1。

F503 的 `ADC_IDATA` 只保留注入转换数据，不是 G491 的三路 JDR。
当前将注入序列第 0/1/2 个转换分别锁存到 LDATA0/1/2，常规序列第 0 个转换锁存到 LDATA3。
一次 EOIC 后读出整组结果；三相依次采样，不是同时采样。

保留 GDC 生成的采样时间：三相每路 55.5 周期，母线 239.5 周期。
12 位转换额外需要 12.5 周期，因此整组转换约为：

```text
[(239.5 + 12.5) + 3 × (55.5 + 12.5)] / 42 MHz ≈ 10.86 μs
```

由硬件每 20 μs 触发一次，不使用连续转换模式，不在中断中等待 ADC。
数据表规定 ADC 启动至少等待 1 μs，板级代码在启用 ADC 后等待至少 1024 个 NOP 再启动时基。
调试暂停时冻结 TIMER4，已开始的一组转换可能仍会完成；恢复后继续周期采样。

当前只是关断状态下的独立采样时基。进入功率调试前需要将三相采样改为 TIMER0 同步触发，
重新安排母线采样，核对有效低侧导通窗口；不能直接将本观测链交给电流环。

## 休眠基线与有效性

状态为 `Settling(1) → Sampling(2) → Observing(3)`。
先等待 600 拍（12 ms），再平均 1024 拍（20.48 ms），约 32.48 ms 后得到三相休眠基线。
建立期样本不计入平均，基线得到后固定，不跟随输入漂移。

`nominal_current_a` 按 1.65 V 标称零点换算；`baseline_delta_a` 表示相对休眠基线的变化。
两者只作为观测数据。本阶段 `current_valid` 始终为 false。
MP6543H 手册说明 nSLEEP 为低时内部电路关闭，因此不能把休眠或未供电时的平均值认作运行电流零偏。
以后需要在驱动模拟电路正常供电、唤醒稳定且确定无电流的条件下重新标定，再发布控制有效性。

## Ozone 上板验证

重新下载 `build/Debug/O30i_GD32F503.elf`，继续运行。脚本已增加下列对象：

| 表达式 | 预期 |
| --- | --- |
| `app_adc_ticks` | 连续运行每秒约增加 50000；约为 `app_encoder_ticks` 的 10 倍 |
| `current_sense.state` | 启动后约 33 ms 进入 `Observing`，数值 3 |
| `current_sense.measurement.raw.phase[0..2]` | SOA/SOB/SOC 的原始计数，范围 0～4095 |
| `current_sense.measurement.pin_voltage_v[0..2]` | 对应三个 SO 引脚的标称电压 |
| `current_sense.measurement.raw.vbus` | 母线原始计数；未接功率时通常接近 0 |
| `current_sense.measurement.vbus_v` | 母线电压，单位 V |
| `current_sense.measurement.baseline_count[0..2]` | 休眠基线，平均结束后固定 |
| `current_sense.measurement.baseline_delta_a[0..2]` | 相对休眠基线的变化，单位 A |
| `current_sense.measurement.current_valid` | 本阶段必须为 false |
| `app_adc_max_cycles` | DWT 记录的最大观测处理周期数；除以 252 得到 μs |

`app_adc_last_cycles` 是最近一拍的处理周期。统计包含清 EOIC 标志、读取与换算，
不包含异常进入/退出及统计写回本身；不能当作完整中断耗时。
处理时间应明显小于 20 μs（5040 个内核周期），并结合采样频率和编码器/LED 心跳确认没有挤占其他任务。
如果 DWT 周期统计一直为 0，需要检查调试器对周期计数器的支持和配置。

SO 引脚上下电阻偏置的理论值是 1.65 V，约 2048 计数；休眠或未供电时芯片引脚可能改变这个电平，
不要强制要求三个通道都等于 2048。用万用表实测 SO 引脚，与 `pin_voltage_v` 对照判断 ADC 是否正确。
母线不上电时接近 0 是正常现象；本阶段不要求接入功率电源验证 12 V。

`rail_mask` 位 0/1/2 对应三相，位 3 对应母线，只提示原始计数达到 0 或 4095，不代表过流。
例如母线未供电时位 3 可能为 1，这是预期的端点提示。
继续手转电机确认编码器仍正常，LED 仍每 500 ms 翻转。

## 文件职责及再生成

- `include/adc_config.hpp`：原理图电气参数与采样频率。
- `src/current_sense.cpp`、`include/current_sense.hpp`：纯换算及休眠基线状态。
- `platform/gd32f503/board.cpp`：TIMER4、TRIGSEL、ADC 自动插入与四路锁存配置。
- `generated/src/gd32f50x_it.c`：ADC 用户区回调和耗时观测。
- `src/app.cpp`：组合参数、启动采样、消费完整观测。

GDC 继续生成 ADC 通道和采样时间；`board::startAdcObservation` 在其后覆盖触发模式、自动插入和锁存。
TIMER4/TRIGSEL 当前由板级代码负责，尚未加入 GDC。重新生成时保留 ADC 中断用户区。
若以后交给生成器，需要同时迁移这部分职责，避免两处初始化同一时基或触发路径。

## 验证结果

Debug、Release 均构建通过。主机测试覆盖电流电阻并联标度、三相通道独立换算、母线换算与端点、
600 拍建立、1024 拍平均、四舍五入、基线固定和休眠电流无效性；编码器回归测试同时通过。
硬件触发、锁存通道映射、实际频率和 ISR 耗时仍需按上述步骤上板确认。

```bash
cmake -S tests -B build/HostTests -G Ninja
cmake --build build/HostTests
ctest --test-dir build/HostTests --output-on-failure
```
