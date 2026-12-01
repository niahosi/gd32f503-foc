#include "app.hpp"
#include "comm.hpp"
#include "device_config.h"
#include "flash_storage.h"
#include <climits>
#include <cmath>
#include <cstring>

#ifdef GD32F50X
#include "SEGGER_RTT.h"
#include "board.h"
#include <algorithm>
#endif

namespace
{
constexpr uint32_t loop_magic = 0x4F334C50U;

/* 前一双字保存三个定点增益和校验，后一双字最后写入有效标记。 */
struct LoopRecord
{
    uint16_t pos_p;
    uint16_t vel_p;
    uint16_t vel_i;
    uint16_t check;    /// < 检查三个增益是否发生了数据变化
    uint32_t magic;    /// < 判断程序是否是本程序定义的参数记录
    uint32_t reserved; /// < 预留参数位置
};

bool encodeGain(float gain, float scale, uint16_t& value)
{
    const float scaled = __builtin_roundf(gain * scale);
    if (!__builtin_isfinite(gain) || gain < 0.0f || !__builtin_isfinite(scaled) ||
        scaled > INT16_MAX)
    {
        return false;
    }
    value = static_cast<uint16_t>(scaled);
    return true;
}
} // namespace

/* 左右手保存；读取和 ID 映射位于 C/C++ 共用头文件中。 */
extern "C" bool dev_cfg_write(uint8_t hand)
{
    /* 修改左右手时保留本机电机序号，下一次复位后统一切换 App 与 Boot 地址。 */
    return dev_cfg_write_identity(hand, motor_slot_read());
}

/* 外环参数：检查完整记录后才覆盖 RAM 中的三个增益。 */
bool loop_cfg::read(Controller::Config& cfg)
{
    LoopRecord record;

    std::memcpy(&record, reinterpret_cast<const void *>(FLASH_LOOP_ADDR), sizeof(record));

    // 保存和读取时，结果用异或check校验
    const uint16_t check = record.pos_p ^ record.vel_p ^ record.vel_i ^ 0xA55AU;
    if (record.magic != loop_magic  //
        || record.check != check    //
        || record.pos_p > INT16_MAX //
        || record.vel_p > INT16_MAX //
        || record.vel_i > INT16_MAX //
    )
    {
        return false;
    }
    cfg.pos_gain = static_cast<float>(record.pos_p) / 100.0f;
    cfg.vel_gain = static_cast<float>(record.vel_p) / 1000000.0f;
    cfg.vel_i_gain = static_cast<float>(record.vel_i) / 10000.0f;
    return true;
}

bool loop_cfg::write(const Controller::Config& cfg, uint8_t first, uint8_t count)
{
    /* 先恢复旧记录，只覆盖本次修改的字段；擦页后仍写回一条完整记录。 */
    Controller::Config saved = cfg;
    (void)read(saved);
    if (first == 0U)
    {
        saved.pos_gain = cfg.pos_gain;
    }
    if (first <= 1U && first + count > 1U)
    {
        saved.vel_gain = cfg.vel_gain;
    }
    if (first + count > 2U)
    {
        saved.vel_i_gain = cfg.vel_i_gain;
    }

    LoopRecord record{};
    if (!encodeGain(saved.pos_gain, 100.0f, record.pos_p) ||
        !encodeGain(saved.vel_gain, 1000000.0f, record.vel_p) ||
        !encodeGain(saved.vel_i_gain, 10000.0f, record.vel_i))
    {
        return false;
    }
    record.check = record.pos_p ^ record.vel_p ^ record.vel_i ^ 0xA55AU;
    record.magic = loop_magic;
    if (std::memcmp(reinterpret_cast<const void *>(FLASH_LOOP_ADDR), &record, sizeof(record)) == 0)
    {
        return true;
    }
    return flash_storage_erase(FLASH_LOOP_ADDR, FLASH_PAGE_BYTES) &&
           flash_storage_program(FLASH_LOOP_ADDR, &record, sizeof(record));
}

namespace
{
uint16_t crc16(const uint8_t *bytes, unsigned size)
{
    uint16_t crc = 0xFFFFU;
    for (unsigned i = 0; i < size; ++i)
    {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit)
        {
            crc = (crc >> 1U) ^ ((crc & 1U) ? 0xA001U : 0U);
        }
    }
    return crc;
}
uint16_t read16(const uint8_t *p)
{
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8U);
}
} // namespace
void DebugLink::frame(uint8_t id, const void *payload, unsigned length)
{
    uint8_t bytes[246]{0xAAU, 0x55U, id, static_cast<uint8_t>(length)};
    std::memcpy(bytes + 4, payload, length);
    const auto crc = crc16(bytes + 2, length + 2U);
    bytes[length + 4] = static_cast<uint8_t>(crc);
    bytes[length + 5] = static_cast<uint8_t>(crc >> 8U);
    if (!send_(bytes, length + 6U))
    {
        ++dropped;
    }
    else
    {
        ++sent;
    }
}
void DebugLink::ack(uint8_t command, bool ok)
{
    const uint8_t payload[]{command, static_cast<uint8_t>(ok ? 0U : 1U)};
    if (!ok)
    {
        ++rejected;
    }
    frame(3U, payload, sizeof(payload));
}
void DebugLink::receive(uint8_t byte, uint32_t now_ms)
{
    if (rx_size_ != 0U && now_ms - rx_ms_ > 100U)
    {
        rx_size_ = 0;
    }
    rx_ms_ = now_ms;
    if (rx_size_ == 0U && byte != 0xAAU)
    {
        return;
    }
    if (rx_size_ == 1U && byte != 0x55U)
    {
        rx_size_ = byte == 0xAAU ? 1U : 0U;
        return;
    }
    rx_[rx_size_++] = byte;
    if (rx_size_ == 4U && rx_[3] > 240U)
    {
        rx_size_ = 0;
        ++rejected;
        return;
    }
    if (rx_size_ >= 6U && rx_size_ == unsigned(rx_[3]) + 6U)
    {
        if (read16(rx_ + rx_size_ - 2U) == crc16(rx_ + 2, rx_size_ - 4U))
        {
            process(now_ms);
        }
        else
        {
            ++rejected;
        }
        rx_size_ = 0;
    }
}
bool DebugLink::parameter(uint16_t id, float &value, bool write)
{
    if (write && (!std::isfinite(value) || axis_.command.mode != Axis::State::Off))
    {
        return false;
    }
    switch (id)
    {
    case 0x01:
        if (write)
        {
            return false;
        }
        value = 3;
        return true;
    case 0x16:
        if (write)
        {
            return false;
        }
        value = device_id_read();
        return true;
    case 0x60:
        if (write)
        {
            if (value < 100 || value > 5000 || value != std::floor(value) || 30000U % static_cast<uint32_t>(value))
            {
                return false;
            }
            const auto mask = __get_PRIMASK();
            __disable_irq();
            sample_hz = static_cast<uint32_t>(value);
            divider_ = 0;
            __set_PRIMASK(mask);
        }
        value = static_cast<float>(sample_hz);
        return true;
    case 0x63:
        if (write)
        {
            if (value < 0 || value > 4200 || value != std::floor(value) ||
                pwm_config::maximumDuty(static_cast<uint32_t>(value)) <= 0)
            {
                return false;
            }
            axis_.config.adc_offset_ticks = static_cast<uint32_t>(value);
        }
        value = static_cast<float>(axis_.config.adc_offset_ticks);
        return true;
    case 0x61:
        if (write)
        {
            return false;
        }
        value = static_cast<float>(dropped + queue_dropped);
        return true;
    case 0x62:
        if (write)
        {
            return false;
        }
        value = static_cast<float>(lease_timeouts);
        return true;
    default:
        return param_table::access(axis_, id, value, write);
    }
}
void DebugLink::process(uint32_t now_ms)
{
    const unsigned id = rx_[2], length = rx_[3];
    const uint8_t *payload = rx_ + 4;
    if (id == 4U && length == 0U)
    {
        heartbeat_ms_ = now_ms;
        heartbeat_sample_ = sample_count_;
        return;
    }
    if (id == 1U && length == 5U)
    {
        float target;
        std::memcpy(&target, payload + 1, sizeof(target));
        const auto mode = payload[0];
        bool ok = std::isfinite(target) && (mode == 0U || mode == 2U || mode == 3U || mode == 4U);
        if (mode == 2U)
        {
            ok = ok && std::abs(target) <= axis_.config.curr_lim_a;
        }
        if (mode == 3U)
        {
            ok = ok && std::abs(target) <= axis_.config.vel_lim_rad_s;
        }
        if (mode == 4U)
        {
            ok = ok && std::abs(target) <= 1000000.0f;
        }
        if (mode != 0U)
        {
            ok = ok && axis_.runtime.power_state != Axis::PowerState::Fault;
        }
        if (ok)
        {
            if (mode == 0U)
            {
                axis_.stopControl();
            }
            else
            {
                if (!owned)
                {
                    axis_.stopControl();
                }
                if (mode == 2U)
                {
                    axis_.command.iq_tgt_a = target;
                }
                if (mode == 3U)
                {
                    axis_.command.vel_tgt_rad_s = target;
                }
                if (mode == 4U)
                {
                    axis_.command.pos_tgt_rad = target;
                }
                heartbeat_ms_ = now_ms;
                heartbeat_sample_ = sample_count_;
                owned = true;
                __DMB();
                axis_.command.mode = static_cast<Axis::State>(mode);
            }
        }
        ack(1U, ok);
        return;
    }
    if (id == 2U && length == 3U)
    {
        bool ok = true;
        switch (payload[0])
        {
        case 0:
            axis_.stopControl();
            break;
        case 1:
            axis_.stopControl();
            break; // 仅准备，绝不恢复旧运动目标。
        case 2:
            if (axis_.runtime.power_state == Axis::PowerState::Fault)
            {
                ok = false;
                break;
            }
            axis_.stopControl();
            axis_.encoder.calibration.cancel();
            axis_.encoder.calibration.status = {};
            heartbeat_ms_ = now_ms;
            heartbeat_sample_ = sample_count_;
            owned = true;
            axis_.command.mode = Axis::State::Calibrating;
            break;
        case 3:
            axis_.stopControl();
            axis_.command.clear_errors = true;
            break;
        case 4:
            axis_.stopControl();
            ok = loop_cfg::write(axis_.controller.cfg);
            break;
        case 6:
            axis_.stopControl();
            axis_.estimate.pos_offset_rad = axis_.estimate.pos_est_rad;
            axis_.command.pos_tgt_rad = axis_.estimate.pos_est_rad;
            break;
        default:
            ok = false;
            break;
        }
        ack(2U, ok);
        return;
    }
    if ((id == 0x10U && length == 2U) || (id == 0x12U && length == 6U))
    {
        const auto parameter_id = read16(payload);
        float value = 0;
        if (length == 6U)
        {
            std::memcpy(&value, payload + 2, sizeof(value));
        }
        const bool ok = parameter(parameter_id, value, length == 6U);
        uint8_t response[7];
        std::memcpy(response, payload, 2);
        std::memcpy(response + 2, &value, 4);
        response[6] = ok ? 1U : 0U;
        frame(id == 0x10U ? 0x11U : 0x13U, response, sizeof(response));
        if (!ok)
        {
            ++rejected;
        }
        return;
    }
    ack(static_cast<uint8_t>(id), false);
}
void DebugLink::sample()
{
    ++sample_count_;
    // 即使主循环卡住，ADC 路径也会撤销过期的调试运动请求。
    if (owned && sample_count_ - heartbeat_sample_ > 15000U)
    {
        axis_.stopControl();
        owned = false;
        ++lease_timeouts;
    }
    timestamp_us_ += 33U;
    if (++fraction_ == 3U)
    {
        ++timestamp_us_;
        fraction_ = 0;
    }
    if (++divider_ < 30000U / sample_hz)
    {
        return;
    }
    divider_ = 0;
    const unsigned next = (head_ + 1U) % queue_size;
    if (next == tail_)
    {
        ++queue_dropped;
        return;
    }
    auto &s = queue_[head_];
    s.timestamp = timestamp_us_;
    s.state = axis_.runtime.state == Axis::State::Fault         ? 3U
              : axis_.runtime.state == Axis::State::Calibrating ? 1U
              : axis_.runtime.state == Axis::State::Off         ? 0U
                                                                : 2U;
    // 与上位机标准故障位保持一致，详细原始故障仍可通过 Ozone 查看。
    const auto error = axis_.runtime.error;
    s.fault = (error & Axis::Bus ? 1U : 0U) | (error & Axis::Overcurrent ? 4U : 0U) |
              (error & Axis::EncoderFault ? 16U : 0U) |
              (error & (Axis::Deadline | Axis::AdcTimeout | Axis::HardwareStop) ? 32U : 0U) |
              (error & (Axis::Driver | Axis::Calibration | Axis::Sample | Axis::Exception | Axis::Modulation |
                        Axis::ControllerFault)
                   ? 64U
                   : 0U);
    s.channels[0] = axis_.foc.iq_ref_a;
    s.channels[1] = axis_.foc.iq_a;
    s.channels[2] = axis_.foc.id_a;
    s.channels[3] = axis_.controller.output.vel_ref_rad_s;
    s.channels[4] = axis_.estimate.vel_est_rad_s;
    s.channels[5] = axis_.command.pos_tgt_rad - axis_.estimate.pos_offset_rad;
    s.channels[6] = axis_.estimate.pos_est_rad - axis_.estimate.pos_offset_rad;
    s.channels[7] = axis_.current_sense.measurement.vbus_v;
    s.channels[8] = axis_.current_sense.measurement.current_a[0];
    s.channels[9] = axis_.current_sense.measurement.current_a[1];
    s.channels[10] = axis_.current_sense.measurement.current_a[2];
    s.channels[11] = -s.channels[8] - s.channels[9];
    s.channels[12] = axis_.foc.ud_v;
    s.channels[13] = axis_.foc.uq_v;
    s.channels[14] = axis_.foc.limited ? 1.0f : 0.0f;
    s.channels[15] = static_cast<float>(error);
    __DMB();
    head_ = next;
}
void DebugLink::poll(uint32_t now_ms)
{
    if (owned && now_ms - heartbeat_ms_ > 500U)
    {
        axis_.stopControl();
        owned = false;
        ++lease_timeouts;
    }
    // 限制每轮发送量，不让调试推流占满主循环。
    for (unsigned count = 0; tail_ != head_ && count < 4U; ++count)
    {
        __DMB();
        const auto &s = queue_[tail_];
        uint8_t payload[75];
        const float unavailable = NAN;
        std::memcpy(payload, &s.timestamp, 4);
        payload[4] = s.state;
        std::memcpy(payload + 5, &s.fault, 2);
        std::memcpy(payload + 7, &unavailable, 4);
        std::memcpy(payload + 11, s.channels, 64);
        frame(0x24U, payload, sizeof(payload));
        __DMB();
        tail_ = (tail_ + 1U) % queue_size;
    }
}

#ifdef GD32F50X
namespace
{
volatile bool encoder_ready = false; // 门闩
volatile bool axis_ready = false;
bool driver_awake = false; // 记录驱动的nSLEEP
volatile uint32_t app_adc_ticks = 0;
volatile bool sampling_ready = false;
volatile bool hardware_stop_ready = false;
volatile uint32_t app_axis_emergency = 0; // REVIEW - 跨中断紧急故障信箱
} // namespace

volatile uint32_t app_uptime_ms = 0;
volatile uint32_t app_vbus_ticks = 0;
volatile uint32_t app_vbus_last_ms = 0;
volatile uint32_t app_adc_last_cycles = 0;
volatile uint32_t app_adc_max_cycles = 0;

/* 需离线抓 30 kHz 满速电流波形时改为 #if 1（占约 8 KB RAM）；生产 Debug/Release 默认关闭。 */
#if 0
/** @brief 30 kHz 满速 RAM 快照录波器；在 Ozone 中将 trigger 写 1 触发，done 变 1 后可直接画数组。 */
struct RamScope30k
{
    static constexpr uint32_t depth = 512U;
    volatile uint32_t trigger{};      ///< 写 1 开始新一次 512 拍连续录波，自动清零。
    volatile uint32_t active{};       ///< 1 表示录制进行中。
    volatile uint32_t done{};         ///< 1 表示 512 拍录制完成。
    volatile uint32_t count{};        ///< 已录制拍数（0～512）。
    volatile float uq_mod_snapshot{}; ///< 录制完成时的归一化调制比快照。
    float ia[depth]{};                ///< A 相实测电流，单位 A（ADC0 同步首拍）。
    float ib[depth]{};                ///< B 相实测电流，单位 A（ADC1 同步首拍）。
    float ic[depth]{};                ///< C 相实测电流，单位 A（ADC0 第二拍观测）。
    float ic_recon[depth]{};          ///< C 相重构电流 (-ia - ib)，单位 A。
};
RamScope30k app_scope{};

namespace
{
inline void recordRamScope()
{
    if (app_scope.trigger != 0U)
    {
        app_scope.trigger = 0U;
        app_scope.done = 0U;
        app_scope.count = 0U;
        app_scope.active = 1U;
    }
    if (app_scope.active == 0U)
    {
        return;
    }
    const uint32_t index = app_scope.count;
    const auto& meas = axis.current_sense.measurement;
    const float ia = meas.current_a[0];
    const float ib = meas.current_a[1];
    app_scope.ia[index] = ia;
    app_scope.ib[index] = ib;
    app_scope.ic[index] = meas.current_a[2];
    app_scope.ic_recon[index] = -ia - ib;
    if (++app_scope.count >= RamScope30k::depth)
    {
        app_scope.uq_mod_snapshot = axis.foc.uq_mod;
        app_scope.active = 0U;
        app_scope.done = 1U;
    }
}
} // namespace
#else
namespace
{
inline void recordRamScope()
{
}
} // namespace
#endif

void app_init(void)
{
    axis.initialize(board::encoderCount());
    (void)loop_cfg::read(axis.controller.cfg);
    board::init(); // NOTE - 关闭功率级
    const bool identity_ready = dev_cfg_initialize();
    serial_init();
    rtt_debug_init();
    board::setRunLed(true);
    encoder_ready = true;
    board::startEncoderObservation(5000U);
    sampling_ready = board::startSynchronizedSampling();
    if (sampling_ready)
    {
        hardware_stop_ready = board::testHardwareStop();
    }
    /* 与 G491 一致：上电校准一次；无运动命令时完成后停机。
     * 后台尚未处理串口，后续位置请求可覆盖模式并在标定后自动运行。 */
    if (identity_ready && motor_slot_read() != 0U)
    {
        axis.command.mode = Axis::State::Calibrating;
    }
    else if (!identity_ready)
    {
        axis.trip(Axis::ControllerFault);
    }
    axis_ready = true;
    board::startWatchdog();
}

void app_adc_sample(void)
{
    const uint16_t count = board::encoderCount();
    axis.current_sense.observe(board::readAdcSample());
    recordRamScope();
    ++app_adc_ticks;
    if (!axis_ready)
    {
        return;
    }
    if (app_axis_emergency != 0U)
    {
        axis.trip(app_axis_emergency);
        app_axis_emergency = 0U;
    }
    const Axis::CurrentInput input{app_uptime_ms,
                                   count,
                                   app_vbus_ticks != 0U && app_uptime_ms - app_vbus_last_ms <= 3U,
                                   board::driverFault(),
                                   board::powerActive(),
                                   hardware_stop_ready};
    const auto output = axis.currentTick(input);
    if (!output.wake)
    {
        board::stopPower();
        axis.current_sense.invalidateCalibration();
        driver_awake = false;
        return;
    }
    if (!driver_awake)
    {
        if (board::wakeDriver(axis.config.adc_offset_ticks, axis.runtime.pwm_error))
        {
            driver_awake = true;
        }
        else
        {
            axis.trip(Axis::Deadline);
        }
    }
    if (axis.runtime.power_state != Axis::PowerState::Fault)
    {
        if (output.start_calibration)
        {
            axis.current_sense.startCalibration();
        }
        if (output.enable)
        {
            if (output.guard_ms != 0U)
            {
                /// 首拍使用预装的中性占空比，下一拍再提交控制结果。
                if (!board::enablePower(output.guard_ms))
                {
                    axis.trip(Axis::HardwareStop);
                }
            }
            else if (!board::commitPwm(output.duty, axis.config.adc_offset_ticks, axis.runtime.pwm_error))
            {
                axis.trip(Axis::Deadline);
            }
        }
        else if (board::powerActive())
        {
            board::disablePowerOutputs();
            /// 三相关断后预装中性占空比，供下一次使能首拍使用。
            if (!board::commitPwm(output.duty, axis.config.adc_offset_ticks, axis.runtime.pwm_error))
            {
                axis.trip(Axis::Deadline);
            }
        }
        if (axis.runtime.power_state != Axis::PowerState::Fault && output.feed_guard)
        {
            if (!board::feedPowerGuard())
            {
                axis.trip(Axis::HardwareStop);
            }
        }
    }
    if (axis.runtime.power_state == Axis::PowerState::Fault)
    {
        board::stopPower();
        axis.current_sense.invalidateCalibration();
        driver_awake = false;
    }
}

void app_tick_1ms(void)
{
    ++app_uptime_ms;
    static uint32_t last_adc_ticks = 0U, stale_ms = 0U;
    if (axis_ready && axis.runtime.power_state != Axis::PowerState::Off &&
        axis.runtime.power_state != Axis::PowerState::Fault)
    {
        stale_ms = app_adc_ticks == last_adc_ticks ? stale_ms + 1U : 0U;
        if (stale_ms >= 3U)
        {
            const uint32_t mask = __get_PRIMASK();
            __disable_irq();
            board::stopPower();
            app_axis_emergency |= Axis::AdcTimeout;
            __set_PRIMASK(mask);
        }
    }
    else
    {
        stale_ms = 0U;
    }
    last_adc_ticks = app_adc_ticks;
}

void app_fault_stop(void)
{
    board::stopPower();
    app_axis_emergency |= Axis::Exception;
}
void app_encoder_tick(void)
{
    axis.encoder.updateEstimate(board::encoderCount());
    if (axis_ready)
    {
        axis.controlTick();
    }
    if (sampling_ready)
    {
        board::requestVbusSample();
    }
}
void app_encoder_index(void)
{
    if (encoder_ready)
    {
        axis.encoder.recordIndex(board::encoderCount());
    }
}
void app_process(void)
{
    board::feedWatchdog();
    rtt_debug_process();
    serial_process();
    static bool led_on = true;
    static uint32_t last_led_ms = 0U;
    const uint32_t now = app_uptime_ms;
    if (now - last_led_ms >= 500U)
    {
        last_led_ms = now;
        led_on = !led_on;
        board::setRunLed(led_on);
    }
}
extern "C" void app_prepare_flash()
{
    board::feedWatchdog();
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    axis_ready = false;
    axis.disarm();
    board::stopPower();
    driver_awake = false;
    __set_PRIMASK(mask);
}
extern "C" void app_finish_flash()
{
    axis_ready = true;
    board::feedWatchdog();
}

namespace
{
char up_buffer[16384];
char down_buffer[1024];
volatile bool rtt_initialized = false;
bool rtt_transmit(const uint8_t *bytes, size_t size)
{
    // 非阻塞整帧写入，探针未连接或缓冲满时丢帧，不等待探针。
    return SEGGER_RTT_WriteNoLock(1U, bytes, static_cast<unsigned>(size)) == size;
}
} // namespace
DebugLink rtt_debug(axis, rtt_transmit);
extern "C" void rtt_debug_init()
{
    SEGGER_RTT_Init();
    SEGGER_RTT_ConfigUpBuffer(1U, "F503_Debug", up_buffer, sizeof(up_buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    SEGGER_RTT_ConfigDownBuffer(1U, "F503_Command", down_buffer, sizeof(down_buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    rtt_initialized = true;
}
extern "C" void rtt_debug_sample()
{
    if (rtt_initialized)
    {
        rtt_debug.sample();
    }
}
extern "C" bool rtt_debug_owns_control()
{
    return rtt_initialized && rtt_debug.owned;
}
extern "C" void rtt_debug_process()
{
    if (!rtt_initialized)
    {
        return;
    }
    uint8_t bytes[256];
    const unsigned size = SEGGER_RTT_ReadNoLock(1U, bytes, sizeof(bytes));
    for (unsigned i = 0; i < size; ++i)
    {
        rtt_debug.receive(bytes[i], app_uptime_ms);
    }
    rtt_debug.poll(app_uptime_ms);
}
#endif
