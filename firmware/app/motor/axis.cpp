#include "axis.hpp"
#include "motor_core.hpp"
#include "app.hpp"
#include <algorithm>
#include <cmath>

Axis axis;
void Axis::initialize(uint16_t initial_count)
{
    config = {};
    command = {};
    estimate = {};
    runtime = {};
    pos_hold = {};
    pos_filter = {};
    foc = {};
    /* PLL 带宽 500 rad/s：抑制低速 5 kHz 编码器脉冲量化毛刺，同时保持足够速度环相位裕量。 */
    encoder.initialize({0.0002f, 500.0f, 4096U, 3U}, initial_count);
    current_sense.initialize(adc_config::hardware);
    controller.initialize({0.0002f, 15.0f, 0.0025f, 0.05f, 20.0f});
    trajectory_.initialize({0.0002f, 20000.0f, 250000.0f});
    velocity_ramp_ref_ = 0.0f;
    epoch_ = 0U;
    pending_command_ = PowerCommand::None;
    reference_enabled_ = false;
    published_iq_ = 0.0f;
    last_mode_ = State::Off;
    power_started_ms_ = guard_feed_count_ = calibration_divider_ = 0U;
    hard_oc_trip_ms_ = hard_oc_window_start_ms_ = 0U;
    phase_oc_ticks_ = hard_oc_strikes_ = 0U;
    hard_oc_latched_ = false;
}

void Axis::stopControl()
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    ++epoch_;
    command.mode = State::Off;
    runtime.target_state = State::Off;
    pending_command_ = PowerCommand::None;
    reference_enabled_ = false;
    published_iq_ = 0.0f;
    __set_PRIMASK(mask);
}

void Axis::disarm()
{
    stopControl();
    encoder.calibration.cancel();
    current_sense.invalidateCalibration();
    foc.reset(0.0f);
    controller.reset();
    controller.output = {};
    trajectory_.invalidate();
    pos_hold = {};
    pos_filter = {};
    runtime.drive = DriveMode::Off;
    if (runtime.power_state != PowerState::Fault)
    {
        runtime.power_state = PowerState::Off;
        runtime.state = State::Off;
    }
}

void Axis::trip(uint32_t reason)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    ++epoch_;
    runtime.error |= reason;
    runtime.power_state = PowerState::Fault;
    runtime.state = State::Fault;
    runtime.drive = DriveMode::Off;
    encoder.calibration.cancel();
    current_sense.invalidateCalibration();
    pending_command_ = PowerCommand::None;
    reference_enabled_ = false;
    published_iq_ = 0.0f;
    foc.id_ref_a = foc.iq_ref_a = 0.0f;
    __set_PRIMASK(mask);
}

void Axis::publish(PowerCommand cmd, float iq, bool enabled, uint32_t epoch)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (epoch == epoch_)
    {
        published_iq_ = iq;
        reference_enabled_ = enabled;
        if (cmd != PowerCommand::None && pending_command_ == PowerCommand::None)
        {
            pending_command_ = cmd;
        }
        __DMB();
    }
    __set_PRIMASK(mask);
}

void Axis::controlTick()
{
    const uint32_t epoch = epoch_;
    const auto mode = command.mode;
    const auto power_state = runtime.power_state;
    const int direction = encoder.calibration.status.direction < 0 ? -1 : 1;
    estimate.pos_est_rad = direction * encoder.estimate.pos_rad;
    estimate.vel_est_rad_s = direction * encoder.estimate.vel_rad_s;
    runtime.target_state = mode;
    if (mode != last_mode_)
    {
        controller.reset();
        trajectory_.invalidate();
        pos_hold = {};
        pos_filter = {};
        velocity_ramp_ref_ = estimate.vel_est_rad_s;
        last_mode_ = mode;
    }
    if (power_state == PowerState::Fault)
    {
        publish(PowerCommand::None, 0, false, epoch);
        return;
    }
    if (mode == State::Off)
    {
        controller.output = {};
        publish(PowerCommand::Stop, 0, false, epoch);
        return;
    }
    const bool valid = std::isfinite(config.curr_lim_a) && config.curr_lim_a >= 0 &&
                       config.curr_lim_a <= 1 && std::isfinite(config.vel_lim_rad_s) &&
                       config.vel_lim_rad_s >= 0 && config.vel_lim_rad_s <= 1800 &&
                       std::isfinite(command.pos_tgt_rad) && std::isfinite(command.vel_tgt_rad_s) &&
                       std::isfinite(command.iq_tgt_a) && std::isfinite(command.iq_ff_a) &&
                       std::isfinite(config.hold_enter_deg) && config.hold_enter_deg > 0 &&
                       std::isfinite(config.hold_exit_deg) &&
                       config.hold_exit_deg > config.hold_enter_deg &&
                       std::isfinite(config.pos_filter_bw_hz) &&
                       config.pos_filter_bw_hz >= 0.0f && config.pos_filter_bw_hz <= 200.0f &&
                       (mode == State::Current || mode == State::Velocity ||
                        mode == State::Position || mode == State::Calibrating);
    const bool gains_valid =
        std::isfinite(controller.cfg.pos_gain) && controller.cfg.pos_gain >= 0 &&
        std::isfinite(controller.cfg.vel_gain) && controller.cfg.vel_gain >= 0 &&
        std::isfinite(controller.cfg.vel_i_gain) && controller.cfg.vel_i_gain >= 0;
    const bool ramp_valid =
        mode != State::Velocity ||
        (std::isfinite(config.vel_ramp_rate_rad_s2) && config.vel_ramp_rate_rad_s2 >= 0);
    if (!valid || !gains_valid || !ramp_valid)
    {
        trip(ControllerFault);
        stopControl();
        publish(PowerCommand::Stop, 0, false, epoch);
        return;
    }
    if (config.curr_lim_a == 0 || (mode != State::Current && config.vel_lim_rad_s == 0))
    {
        publish(PowerCommand::Stop, 0, false, epoch);
        return;
    }
    if (runtime.oc_recovering)
    {
        if (++runtime.oc_ticks < 500U)
        {
            publish(PowerCommand::Stop, 0, false, epoch);
            return;
        }
        runtime.oc_recovering = false;
        runtime.oc_ticks = 0;
        controller.reset();
    }
    if (mode == State::Calibrating &&
        encoder.calibration.status.state == RotorCalibration::State::Ready)
    {
        stopControl();
        publish(PowerCommand::Stop, 0, false, epoch);
        return;
    }
    if (power_state == PowerState::Off)
    {
        publish(PowerCommand::CalibrateCurrent, 0, false, epoch);
        return;
    }
    if (power_state == PowerState::Waking || power_state == PowerState::CurrentCalibration ||
        power_state == PowerState::EncoderCalibration)
    {
        return;
    }
    if (encoder.calibration.status.state != RotorCalibration::State::Ready)
    {
        if (power_state == PowerState::Ready)
        {
            publish(PowerCommand::CalibrateEncoder, 0, false, epoch);
        }
        return;
    }
    if (mode == State::Calibrating)
    {
        stopControl();
        publish(PowerCommand::Stop, 0, false, epoch);
        return;
    }
    if (power_state != PowerState::Ready && power_state != PowerState::Running)
    {
        publish(PowerCommand::Stop, 0, false, epoch);
        return;
    }
    /* 兼容 G491 的连续 Iq 超限计时，F503 的瞬时硬故障仍由轴的电流路径锁存。 */
    if (power_state == PowerState::Running && std::abs(foc.iq_a) > config.curr_lim_a)
    {
        if (++runtime.oc_ticks >= static_cast<uint32_t>(config.oc_time_ms) * 5U)
        {
            runtime.oc_recovering = true;
            runtime.oc_ticks = 0;
            controller.reset();
            trajectory_.invalidate();
            pos_hold = {};
            pos_filter = {};
            publish(PowerCommand::Stop, 0, false, epoch);
            return;
        }
    }
    else
    {
        runtime.oc_ticks = 0;
    }
    Controller::Input input{Controller::Mode::Current, 0,
                            command.vel_tgt_rad_s,     0,
                            command.iq_tgt_a,          command.iq_ff_a,
                            config.vel_lim_rad_s,      config.curr_lim_a};
    if (mode == State::Velocity)
    {
        input.mode = Controller::Mode::Velocity;
        if (power_state == PowerState::Ready)
        {
            velocity_ramp_ref_ = estimate.vel_est_rad_s;
        }
        const float target =
            std::clamp(float(command.vel_tgt_rad_s), -input.vel_lim_rad_s, input.vel_lim_rad_s);
        if (config.vel_ramp_rate_rad_s2 > 0)
        {
            const float step = config.vel_ramp_rate_rad_s2 * controller.cfg.dt;
            velocity_ramp_ref_ += std::clamp(target - velocity_ramp_ref_, -step, step);
        }
        else
        {
            velocity_ramp_ref_ = target;
        }
        input.vel_tgt_rad_s = velocity_ramp_ref_;
    }
    if (mode == State::Position)
    {
        input.mode = Controller::Mode::Position;
        const float target = command.pos_tgt_rad;
        const float bw_hz = config.pos_filter_bw_hz;
        bool ref_settled = false;
        if (bw_hz > 0.0f)
        {
            /* 二阶临界阻尼位置滤波（ODrive POS_FILTER 思路）：平滑低频阶梯位置流，不强制在中间点刹停。 */
            if (trajectory_.state().initialized)
            {
                trajectory_.invalidate();
            }
            if (!pos_filter.initialized)
            {
                pos_filter = {estimate.pos_est_rad, 0.0f, 0.0f, target, true, false};
            }
            if (target != pos_filter.last_tgt_rad)
            {
                const float follow_err = pos_filter.pos_ref_rad - estimate.pos_est_rad;
                const bool stalled_reverse =
                    std::abs(follow_err) > 20.0f &&
                    follow_err * (estimate.pos_est_rad - target) > 0.0f;
                if (pos_hold.phase == PositionHold::Phase::Holding)
                {
                    controller.vel_integ_a = pos_hold.run_integ_a;
                    pos_filter.pos_ref_rad = estimate.pos_est_rad;
                    pos_filter.vel_ref_rad_s = 0.0f;
                }
                else if (stalled_reverse)
                {
                    /* 顶限位或抓握受阻时反向新目标立即从实际位置起步并清堵转积分。 */
                    pos_filter.pos_ref_rad = estimate.pos_est_rad;
                    pos_filter.vel_ref_rad_s = 0.0f;
                    controller.reset();
                }
                pos_hold = {};
                pos_filter.last_tgt_rad = target;
            }
            constexpr float two_pi = 6.28318530717958647692f;
            const float wn = two_pi * bw_hz;
            const float kp = wn * wn;
            const float kd = 2.0f * wn;
            const float dt = controller.cfg.dt;
            const float acc_lim = trajectory_.config().acc_lim_rad_s2;
            const float acc_raw = kp * (target - pos_filter.pos_ref_rad) - kd * pos_filter.vel_ref_rad_s;
            pos_filter.acc_ref_rad_s2 = std::clamp(acc_raw, -acc_lim, acc_lim);
            pos_filter.vel_ref_rad_s = std::clamp(
                pos_filter.vel_ref_rad_s + pos_filter.acc_ref_rad_s2 * dt,
                -input.vel_lim_rad_s, input.vel_lim_rad_s);
            pos_filter.pos_ref_rad += pos_filter.vel_ref_rad_s * dt;
            /* 钳位最大跟随超前量，防止顶限位或抓握受阻时滤波参考继续跑飞。
             * 碰钳位时将速度前馈限制到实际速度而非硬清零，避免高速巡航时误触发急刹深坑。 */
            constexpr float max_follow_lead_rad = 25.0f;
            const float min_ref = estimate.pos_est_rad - max_follow_lead_rad;
            const float max_ref = estimate.pos_est_rad + max_follow_lead_rad;
            if (pos_filter.pos_ref_rad > max_ref)
            {
                pos_filter.pos_ref_rad = max_ref;
                const float max_vel = std::max(0.0f, estimate.vel_est_rad_s);
                if (pos_filter.vel_ref_rad_s > max_vel)
                {
                    pos_filter.vel_ref_rad_s = max_vel;
                }
            }
            else if (pos_filter.pos_ref_rad < min_ref)
            {
                pos_filter.pos_ref_rad = min_ref;
                const float min_vel = std::min(0.0f, estimate.vel_est_rad_s);
                if (pos_filter.vel_ref_rad_s < min_vel)
                {
                    pos_filter.vel_ref_rad_s = min_vel;
                }
            }
            pos_filter.settled =
                std::abs(target - pos_filter.pos_ref_rad) <= 0.5f &&
                std::abs(pos_filter.vel_ref_rad_s) <= 5.0f;
            input.pos_ref_rad = pos_filter.pos_ref_rad;
            input.vel_ff_rad_s = pos_filter.vel_ref_rad_s;
            ref_settled = pos_filter.settled;
        }
        else
        {
            if (pos_filter.initialized)
            {
                pos_filter = {};
            }
            if (!trajectory_.state().initialized)
            {
                trajectory_.reset(estimate.pos_est_rad);
            }
            if (target != trajectory_.state().pos_tgt_rad)
            {
                const float follow_err = trajectory_.state().pos_ref_rad - estimate.pos_est_rad;
                const bool stalled_reverse =
                    std::abs(follow_err) > 20.0f &&
                    follow_err * (estimate.pos_est_rad - target) > 0.0f;
                if (pos_hold.phase == PositionHold::Phase::Holding)
                {
                    controller.vel_integ_a = pos_hold.run_integ_a;
                    trajectory_.reset(estimate.pos_est_rad);
                }
                else if (stalled_reverse)
                {
                    /* 顶限位或抓握受阻导致轨迹参考跑飞时，反向新目标从当前位置立即重规划并清堵转积分。 */
                    trajectory_.reset(estimate.pos_est_rad);
                    controller.reset();
                }
                pos_hold = {};
            }
            SCurveTrajectory::Reference ref{};
            if (!trajectory_.update(target, input.vel_lim_rad_s, ref))
            {
                trip(ControllerFault);
                stopControl();
                publish(PowerCommand::Stop, 0, false, epoch);
                return;
            }
            input.pos_ref_rad = ref.pos_ref_rad;
            input.vel_ff_rad_s = ref.vel_ref_rad_s;
            ref_settled = trajectory_.state().settled;
        }
        /// 输出端角度按实际总减速比换算为电机轴弧度，行星箱 4356/169 乘以蜗轮蜗杆 10:1。
        constexpr float total_reduction = 257.75148f;
        constexpr float motor_rad_per_output_deg = total_reduction * (3.14159265358979323846f / 180.0f);
        const float enter = config.hold_enter_deg * motor_rad_per_output_deg;
        const float exit = config.hold_exit_deg * motor_rad_per_output_deg;
        const float error = std::abs(target - estimate.pos_est_rad);
        input.pos_deadband_rad = ref_settled ? enter : 0;
        input.hold = pos_hold.phase == PositionHold::Phase::Holding ? Controller::Hold::Active
                                                                    : Controller::Hold::Off;
        if (!ref_settled || error >= exit)
        {
            if (pos_hold.phase == PositionHold::Phase::Holding)
            {
                controller.vel_integ_a = pos_hold.run_integ_a;
            }
            pos_hold = {};
            input.hold = Controller::Hold::Off;
        }
        else if (pos_hold.phase != PositionHold::Phase::Holding)
        {
            if (error <= enter)
            {
                pos_hold.phase = PositionHold::Phase::Settling;
                if (++pos_hold.stable_ticks >= 100U)
                {
                    pos_hold.run_integ_a = controller.vel_integ_a;
                    pos_hold.phase = PositionHold::Phase::Holding;
                    input.hold = Controller::Hold::Enter;
                }
            }
            else
            {
                pos_hold = {};
            }
        }
    }
    if (!controller.update(input, estimate.pos_est_rad, estimate.vel_est_rad_s))
    {
        trip(ControllerFault);
        stopControl();
        publish(PowerCommand::Stop, 0, false, epoch);
        return;
    }
    publish(power_state == PowerState::Ready ? PowerCommand::Run : PowerCommand::None,
            controller.output.iq_ref_a, true, epoch);
}

Axis::ControlOutput Axis::currentTick(const CurrentInput& input)
{
    ControlOutput output;
    const auto stop = [&](bool allow_awake) {
        const auto power_state = runtime.power_state;
        const bool keep_awake =
            allow_awake && current_sense.state == CurrentSense::State::Ready &&
            (power_state == PowerState::Ready || power_state == PowerState::Running ||
             power_state == PowerState::EncoderCalibration);
        if (keep_awake && input.driver_fault)
        {
            trip(Driver);
            return ControlOutput{};
        }
        encoder.calibration.cancel();
        foc.reset(0.0f);
        runtime.drive = DriveMode::Off;
        runtime.state = State::Off;
        runtime.power_state = keep_awake ? PowerState::Ready : PowerState::Off;
        if (!keep_awake)
        {
            current_sense.invalidateCalibration();
        }
        ControlOutput stopped;
        stopped.wake = keep_awake;
        return stopped;
    };
    if (command.clear_errors)
    {
        command.clear_errors = false;
        if (command.mode == State::Off)
        {
            stopControl();
            runtime.error = runtime.pwm_error = 0U;
            runtime.oc_recovering = false;
            runtime.oc_ticks = 0U;
            phase_oc_ticks_ = 0U;
            hard_oc_strikes_ = 0U;
            hard_oc_latched_ = false;
            return stop(false);
        }
    }
    const auto& sample = current_sense.measurement;
    const bool bus_ok = input.bus_fresh && std::isfinite(sample.vbus_v) &&
                        sample.vbus_v >= motor_limits::bus_min_v &&
                        sample.vbus_v <= motor_limits::bus_max_v;
    if (runtime.power_state == PowerState::Fault)
    {
        /* 仅偶发相电流硬过流且硬件健康时，冷却 500 ms 后自动清除；5 秒内达 3 次则永久锁死保护硬件。 */
        if (runtime.error == Overcurrent && !hard_oc_latched_ && !input.driver_fault && bus_ok &&
            static_cast<uint32_t>(input.now_ms - hard_oc_trip_ms_) >= hard_oc_auto_clear_ms)
        {
            runtime.error = 0U;
            runtime.oc_recovering = false;
            runtime.oc_ticks = 0U;
            phase_oc_ticks_ = 0U;
            controller.reset();
            trajectory_.invalidate();
            pos_hold = {};
            pos_filter = {};
            return stop(false);
        }
        return {};
    }
    const auto request = pending_command_;
    pending_command_ = PowerCommand::None;
    const auto mode = command.mode;
    if (mode == State::Off || request == PowerCommand::Stop)
    {
        phase_oc_ticks_ = 0U;
        if (runtime.power_state != PowerState::Off)
        {
            return stop(true);
        }
        runtime.state = State::Off;
        runtime.drive = DriveMode::Off;
        return {};
    }
    if (request == PowerCommand::CalibrateCurrent && runtime.power_state == PowerState::Off)
    {
        if (!input.hardware_ready)
        {
            trip(HardwareStop);
            return {};
        }
        if (!bus_ok)
        {
            trip(Bus);
            return {};
        }
        runtime.power_state = PowerState::Waking;
        power_started_ms_ = input.now_ms;
    }
    else if (request == PowerCommand::CalibrateEncoder && runtime.power_state == PowerState::Ready)
    {
        if (current_sense.state != CurrentSense::State::Ready || !sample.current_valid)
        {
            trip(Sample);
            return {};
        }
        if (!encoder.calibration.start(input.encoder_count, encoder.estimate.index_events,
                                       config.curr_lim_a))
        {
            trip(EncoderFault);
            return {};
        }
        foc.reset(0.0f);
        calibration_divider_ = guard_feed_count_ = 0U;
        runtime.power_state = PowerState::EncoderCalibration;
        output.guard_ms = 20U;
    }
    else if (request == PowerCommand::Run && runtime.power_state == PowerState::Ready)
    {
        if (encoder.calibration.status.state != RotorCalibration::State::Ready)
        {
            trip(EncoderFault);
            return {};
        }
        if (current_sense.state != CurrentSense::State::Ready || !sample.current_valid)
        {
            trip(Sample);
            return {};
        }
        if (!reference_enabled_)
        {
            trip(ControllerFault);
            return {};
        }
        foc.reset(0.0f);
        guard_feed_count_ = 0U;
        runtime.power_state = PowerState::Running;
        output.guard_ms = 20U;
    }
    if (runtime.power_state == PowerState::Off)
    {
        runtime.state = State::Off;
        runtime.drive = DriveMode::Off;
        return {};
    }
    if (!input.hardware_ready)
    {
        trip(HardwareStop);
        return {};
    }
    if (!bus_ok)
    {
        trip(Bus);
        return {};
    }
    if (runtime.power_state != PowerState::Waking && input.driver_fault)
    {
        trip(Driver);
        return {};
    }
    if (runtime.power_state == PowerState::Waking)
    {
        if (input.now_ms - power_started_ms_ >= 5U)
        {
            if (input.driver_fault)
            {
                trip(Driver);
                return {};
            }
            runtime.power_state = PowerState::CurrentCalibration;
            power_started_ms_ = input.now_ms;
            output.start_calibration = true;
        }
    }
    else if (runtime.power_state == PowerState::CurrentCalibration)
    {
        if (current_sense.state == CurrentSense::State::CalibrationFailed ||
            input.now_ms - power_started_ms_ > 100U)
        {
            trip(Calibration);
            return {};
        }
        if (current_sense.state == CurrentSense::State::Ready && sample.current_valid)
        {
            runtime.power_state = PowerState::Ready;
        }
    }
    else if (runtime.power_state == PowerState::Running ||
             runtime.power_state == PowerState::EncoderCalibration)
    {
        if (output.guard_ms == 0U && !input.outputs_active)
        {
            trip(HardwareStop);
            return {};
        }
        /* 高调制度下 ADC 可能碰轨；Sample 和 Overcurrent 跳闸均属于保护生效。 */
        if (!sample.current_valid)
        {
            trip(Sample);
            return {};
        }
        /* A/B 实测与重构 C 执行相电流保护：>1.45 A 单拍秒断，>1.30 A 连续 3 拍（100 μs）跳闸抗毛刺。 */
        const float phases[] = {sample.current_a[0], sample.current_a[1],
                                -sample.current_a[0] - sample.current_a[1]};
        bool instant_overcurrent = false;
        bool over_trip = false;
        for (float phase : phases)
        {
            if (!std::isfinite(phase) || std::abs(phase) > phase_instant_trip_a)
            {
                instant_overcurrent = true;
                break;
            }
            if (std::abs(phase) > motor_limits::phase_trip_a)
            {
                over_trip = true;
            }
        }
        if (instant_overcurrent || (over_trip && ++phase_oc_ticks_ >= phase_oc_glitch_ticks))
        {
            phase_oc_ticks_ = 0U;
            if (hard_oc_strikes_ == 0U ||
                static_cast<uint32_t>(input.now_ms - hard_oc_window_start_ms_) >= hard_oc_strike_window_ms)
            {
                hard_oc_window_start_ms_ = input.now_ms;
                hard_oc_strikes_ = 1U;
            }
            else if (hard_oc_strikes_ < hard_oc_max_strikes)
            {
                ++hard_oc_strikes_;
            }
            hard_oc_trip_ms_ = input.now_ms;
            hard_oc_latched_ = hard_oc_strikes_ >= hard_oc_max_strikes;
            trip(Overcurrent);
            return {};
        }
        if (!over_trip)
        {
            phase_oc_ticks_ = 0U;
            if (hard_oc_strikes_ > 0U && !hard_oc_latched_ &&
                static_cast<uint32_t>(input.now_ms - hard_oc_window_start_ms_) >= hard_oc_strike_window_ms)
            {
                hard_oc_strikes_ = 0U;
            }
        }
        foc.maximum_duty = pwm_config::maximumDuty(config.adc_offset_ticks);
        if (foc.maximum_duty <= 0.0f)
        {
            runtime.pwm_error = 2U;
            trip(Deadline);
            return {};
        }
        float id = 0.0f, iq = published_iq_;
        if (runtime.power_state == PowerState::EncoderCalibration)
        {
            if (output.guard_ms == 0U &&
                ++calibration_divider_ >= control_config::frequency_hz / 5000U)
            {
                calibration_divider_ = 0U;
                encoder.calibration.update(input.encoder_count, encoder.estimate.index_events);
            }
            if (encoder.calibration.status.state == RotorCalibration::State::Failed)
            {
                trip(EncoderFault);
                return {};
            }
            if (encoder.calibration.status.state == RotorCalibration::State::Ready)
            {
                return stop(true);
            }
            foc.setPhase(encoder.calibration.status.phase);
            id = encoder.calibration.status.current_a;
            iq = 0.0f;
        }
        else
        {
            if (!reference_enabled_)
            {
                return stop(true);
            }
            foc.setPhase(encoder.calibration.phase(input.encoder_count));
        }
        if (!foc.current(sample.current_a, id, iq, sample.vbus_v, output.duty))
        {
            trip(Modulation);
            return {};
        }
        output.enable = true;
        if (output.guard_ms == 0U && ++guard_feed_count_ >= control_config::guard_feed_samples)
        {
            guard_feed_count_ = 0U;
            output.feed_guard = true;
        }
    }
    if (runtime.power_state != PowerState::Ready)
    {
        runtime.state = runtime.power_state == PowerState::Running ? mode : State::Calibrating;
    }
    runtime.drive =
        runtime.power_state == PowerState::Running
            ? DriveMode::Encoder
            : (runtime.power_state == PowerState::EncoderCalibration ? DriveMode::Calibration
                                                                     : DriveMode::Off);
    output.wake = true;
    return output;
}

void SCurveTrajectory::initialize(const Config& cfg)
{
    cfg_ = cfg;
    config_valid_ = cfg_.dt_s > 0.0f && cfg_.acc_lim_rad_s2 > 0.0f && cfg_.jerk_lim_rad_s3 > 0.0f;
    if (config_valid_)
    {
        const float raw_n = cfg_.acc_lim_rad_s2 / (cfg_.jerk_lim_rad_s3 * cfg_.dt_s);
        const float rounded = raw_n >= 1.0f ? std::round(raw_n) : 1.0f;
        window_n_ = static_cast<unsigned int>(clamp(rounded, 1.0f, static_cast<float>(max_fir_samples)));
    }
    else
    {
        window_n_ = 1U;
    }
    invalidate();
}

void SCurveTrajectory::reset(float pos_rad)
{
    state_ = {pos_rad, 0.0f, 0.0f, pos_rad, 0.0f, 0.0f, true, true};
    fir_origin_ = pos_rad;
    trap_pos_rad_ = pos_rad;
    trap_vel_rad_s_ = 0.0f;
    fir_pos_sum_ = 0.0;
    fir_vel_sum_ = 0.0;
    fir_idx_ = 0U;
    settled_ticks_ = window_n_;
    for (unsigned int i = 0U; i < window_n_; ++i)
    {
        fir_pos_buf_[i] = 0.0f;
        fir_vel_buf_[i] = 0.0f;
    }
}

void SCurveTrajectory::invalidate()
{
    state_ = {};
    fir_origin_ = 0.0f;
    trap_pos_rad_ = 0.0f;
    trap_vel_rad_s_ = 0.0f;
    fir_pos_sum_ = 0.0;
    fir_vel_sum_ = 0.0;
    fir_idx_ = 0U;
    settled_ticks_ = 0U;
}

bool SCurveTrajectory::update(float pos_tgt_rad, float vel_lim_rad_s, Reference& ref)
{
    if (!config_valid_ || !state_.initialized || !std::isfinite(pos_tgt_rad) ||
        !std::isfinite(vel_lim_rad_s) || vel_lim_rad_s <= 0.0f)
    {
        ref = {state_.pos_ref_rad, 0.0f, 0.0f};
        return false;
    }

    const float dt = cfg_.dt_s;
    const float a_max = cfg_.acc_lim_rad_s2;
    const float dv_max = a_max * dt;

    /* 1. 离散时间最优梯形速度规划（每拍 O(1)，天然支持中途改目标与反向，零超调）。 */
    const float dist = pos_tgt_rad - trap_pos_rad_;
    const float abs_dist = std::abs(dist);
    bool trap_settled = false;
    if (abs_dist <= 0.5f * a_max * dt * dt && std::abs(trap_vel_rad_s_) <= dv_max)
    {
        trap_pos_rad_ = pos_tgt_rad;
        trap_vel_rad_s_ = 0.0f;
        trap_settled = true;
    }
    else
    {
        const float v_safe = std::max(0.0f, std::sqrt(dv_max * dv_max + 2.0f * a_max * abs_dist) - dv_max);
        const float dir = dist >= 0.0f ? 1.0f : -1.0f;
        const float v_des = dir * std::min(vel_lim_rad_s, v_safe);
        const float v_next = clamp(v_des, trap_vel_rad_s_ - dv_max, trap_vel_rad_s_ + dv_max);
        const float step = 0.5f * (trap_vel_rad_s_ + v_next) * dt;
        if (std::abs(v_next) <= dv_max && std::abs(step) >= abs_dist && step * dist > 0.0f)
        {
            trap_pos_rad_ = pos_tgt_rad;
            trap_vel_rad_s_ = 0.0f;
            trap_settled = true;
        }
        else
        {
            trap_pos_rad_ += step;
            trap_vel_rad_s_ = v_next;
        }
    }

    /* 2. FIR 滑动平均滤波：位置/速度同步滑窗，直接解析得出无微分噪声的加速度。 */
    const float rel_pos = trap_pos_rad_ - fir_origin_;
    const float old_pos = fir_pos_buf_[fir_idx_];
    const float old_vel = fir_vel_buf_[fir_idx_];
    fir_pos_sum_ += static_cast<double>(rel_pos) - static_cast<double>(old_pos);
    fir_vel_sum_ += static_cast<double>(trap_vel_rad_s_) - static_cast<double>(old_vel);
    fir_pos_buf_[fir_idx_] = rel_pos;
    fir_vel_buf_[fir_idx_] = trap_vel_rad_s_;
    if (++fir_idx_ >= window_n_)
    {
        fir_idx_ = 0U;
    }

    state_.pos_tgt_rad = pos_tgt_rad;
    if (trap_settled)
    {
        if (settled_ticks_ < window_n_)
        {
            ++settled_ticks_;
        }
    }
    else
    {
        settled_ticks_ = 0U;
    }

    if (settled_ticks_ >= window_n_)
    {
        /* 整个 FIR 窗口已全部被目标值填满：精确锁定终点，消除任何浮点累加尾差。 */
        fir_pos_sum_ = static_cast<double>(rel_pos) * static_cast<double>(window_n_);
        fir_vel_sum_ = 0.0;
        state_.pos_ref_rad = pos_tgt_rad;
        state_.vel_ref_rad_s = 0.0f;
        state_.acc_ref_rad_s2 = 0.0f;
        state_.settled = true;
    }
    else
    {
        const double inv_n = 1.0 / static_cast<double>(window_n_);
        state_.pos_ref_rad = fir_origin_ + static_cast<float>(fir_pos_sum_ * inv_n);
        state_.vel_ref_rad_s = static_cast<float>(fir_vel_sum_ * inv_n);
        state_.acc_ref_rad_s2 =
            (trap_vel_rad_s_ - old_vel) / (static_cast<float>(window_n_) * dt);
        state_.elapsed_s += dt;
        state_.settled = false;
    }

    ref = {state_.pos_ref_rad, state_.vel_ref_rad_s, state_.acc_ref_rad_s2};
    return true;
}

const SCurveTrajectory::State& SCurveTrajectory::state() const
{
    return state_;
}

float SCurveTrajectory::clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}
