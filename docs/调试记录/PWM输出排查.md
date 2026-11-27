# PWM 输出门控与故障 256 排查

> 本页为历史调试记录。当前入口已统一到 Axis；旧数字命令和全局变量请勿照用，见[轴控制入口与数据整理](轴控制入口与数据整理.md)。

## 查到的 F503 特殊操作

本机官方 GD32EB 例程中，以下文件均显式设置逐通道主输出门控：

- `D:\02_DevTools\GD32EB_v1.5.12_Rel\examples\GD32F50x\TIMER\TIMER0_6-steps\src\gd32f50x_init.c`，约 313～316 行。
- 同目录 `TIMER0_composite_PWM_mode_and_output_match_pulse` 例程。
- `examples\GD32F50x\TRIGSEL\timer0_pwm_trigger_adc\src\gd32f50x_init.c`，约 378～380 行。

它们在打开总主输出前，调用：

```c
timer_channel_primary_output_config(TIMER0, TIMER_CH_0, ENABLE);
timer_channel_primary_output_config(TIMER0, TIMER_CH_1, ENABLE);
timer_channel_primary_output_config(TIMER0, TIMER_CH_2, ENABLE);
timer_primary_output_config(TIMER0, ENABLE);
```

原先移植只开启了 POEN，漏掉 CHPOEN0/1/2。这是 PWM 输出路径的实际遗漏，已在板级修复。
《GD32F50x 用户手册 Rev1.4》纸面第 341～342 页，`TIMERx_CHBRKCTL` 描述了这些门控位；
它们复位为 0，通道使能 CHxEN 和总主输出 POEN 不能代替逐通道主输出使能。

当前 PA8/PA9/PA10 使用 AF1，对应 TIMER0_CH0/1/2，与本地数据表的复用表一致。
官方 PWM 例程中的 PA8 也使用 AF1。驱动使用三路 PWM+公共 EN，不配置 MCU 互补输出。

本版启动实际输出时，先设置 CHPOEN0/1/2，再开 POEN 和 PE0；关断同时清 POEN、三路 CHPOEN、PE0 和 nSLEEP。
`powerActive()` 也检查逐通道门控和 CHxEN，不再仅凭 POEN 和 PE0 判断输出已经打开。
三路全局中止控制显式开启，硬件超时中止仍生效。
默认上电仍为 Idle，只有手动测试命令才输出；修复门控后会真正打开 PWM，首次保持小电压和短时测试。

## Ozone 中检查 PWM 是否到达 MCU 引脚

重新下载新 ELF，先确认采样和硬件关断自测通过，执行命令 2 等 Ready，再使用原来的命令 6 小电压测试。
Ozone 已加入 `pwm_hardware`：

| 字段 | 活动输出期间的预期 |
| --- | --- |
| `main_output` | 1，总主输出 POEN 已打开 |
| `channel_gates` | 7，CHPOEN0/1/2 全部打开 |
| `channel_enables` | 7，CH0EN/1EN/2EN 全部打开 |
| `driver_enable` | 1，PE0 为高 |
| `driver_awake` | 1，PB14 为高 |
| `compare[0..2]` | 三相比较值，当前小电压下在 1260 附近变化 |
| `compare[3]` | ADC 采样比较值，随最大相比较值和偏移更新 |
| `toggle_mask` | 7 表示最近一次有效观测中 PA8/PA9/PA10 均读到过高、低电平 |
| `pin_sample_ms` | 引脚观测时间戳，活动输出期间约每 10 ms 更新 |

后台每 10 ms 用约 40 μs 跨两个 PWM 周期读取 GPIOA 输入状态；不关闭 ADC 中断，也不改输出。
`high_seen`、`low_seen` 的位 0/1/2 分别对应 PA8/PA9/PA10，`toggle_mask` 为两者的交集。
这提供 MCU 引脚数字电平变化的证据，不证明 MP6543H 功率相输出或电流标度正确，也不能代替示波器测量 30 kHz 频率和边沿。
故障关断后实时门控会变为 0，但引脚翻转结果保留最近一次有效观测，需结合时间戳判断。

如果门控均为 1/7 而 `toggle_mask` 不是 7，进一步检查 GPIO 模式、AF 和实测 PA8/9/10。
`gpio_mode` 中这三个引脚应为复用模式，`gpio_af_high` 低 12 位应为 `0x111`。
原始定时器寄存器 `ctl0/cchp0/chctl2/chbrkctl/ctl2` 同时保留，便于对应手册逐位核对。

## 截图中的 256

截图中 `motor_control.error=256` 是 Deadline 类错误，而非软件过流位。
故障关断后主动撤销 `current_valid`，所以看到它为 0 不能单独推断此前 ADC 采样无效。

截图的 `phase_updates_=3840` 恰好是 256 的整数倍，对应旧代码周期性调用 sin/cos 重锚的那一拍。
这是实时计算超过提交期限的强线索，尚不能仅凭截图证明唯一原因。
本版取消这条周期性库三角函数路径，直接由 Q0.32 相位执行固定阶数多项式计算。
象限折叠后只在 0～π/4 区间运算，不随累计角度增加计算复杂度；仍保留全部提交期限和窗口保护。
反汇编已核对实时 `Foc::setPhase` 不调用外部函数。

## 如果再次出现 256

本版新增锁存的 `pwm_fault`，ADC 在关断后继续运行不会覆盖它：

| 字段 | 含义 |
| --- | --- |
| `cause=1` | 计算结束时距离周期底部不足 3 μs |
| `cause=2` | 候选触发窗口不能容纳三相转换 |
| `cause=3` | 占空比非有限数或超出允许范围 |
| `processing_cycles` | 从本次采样回调开始到故障判断的周期数，除以 252 得到 μs |
| `timer_count/counting_down/ticks_to_bottom` | 故障判断时的计数位置、方向及剩余计数 |
| `adc_entry_count/adc_entry_down` | 该次 ADC 中断进入时的计数位置 |
| `phase_updates/angle_rad` | 出错时虚拟相位更新次数及角度 |
| `trigger_ticks/offset_ticks/candidate_ticks/available_ticks` | 当时实际触发寄存器及最近窗口计算数据 |
| `commit_error` | 最近提交计算错误，0 成功、1 占空比、2 窗口 |
| `cchp0/chbrkctl/chctl2` | 执行软件关断前的三层门控寄存器 |

若再次故障，记录这份对象，再清故障；不要仅查看仍在变化的 `app_adc_timer_count`。
`cause` 默认为 0，表示当前固件尚未记录 Deadline 现场；它不用于重新使能输出。

截图里的 `duration_ms=100`、`continuous=false` 表示当次本来就是 100 ms 脉冲。
确认本版输出和电流正常后，需要长时间观察时将命令 6 的 `duration_ms` 设为 0，重新发起测试。

## 验证范围

Debug、Release 构建及原有主机测试通过，新增全圆相位数值对照包含 4096 个相位、象限边界和截图附近相位。
这些是软件和资料核对，三路 CHPOEN 的实机输出、GPIO 翻转观测及故障是否消失仍需重新下载后确认。
