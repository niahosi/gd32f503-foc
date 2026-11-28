#include "axis.hpp"
#include "motor_config.hpp"
#include "platform_api.hpp"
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
    foc = {};
    encoder.initialize({0.0002f, 1000.0f, 4096U, 3U}, initial_count);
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
        if (!trajectory_.state().initialized)
        {
            trajectory_.reset(estimate.pos_est_rad);
        }
        const float target = command.pos_tgt_rad;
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
        /* 与原 G491 使用同一电机及传动：输出端角度按 220:1 换算为电机轴弧度。 */
        const float enter = config.hold_enter_deg * 220.0f * (3.14159265358979323846f / 180.0f);
        const float exit = config.hold_exit_deg * 220.0f * (3.14159265358979323846f / 180.0f);
        const float error = std::abs(target - estimate.pos_est_rad);
        input.pos_deadband_rad = trajectory_.state().settled ? enter : 0;
        input.hold = pos_hold.phase == PositionHold::Phase::Holding ? Controller::Hold::Active
                                                                    : Controller::Hold::Off;
        if (!trajectory_.state().settled || error >= exit)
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
    const auto stop = [&]() {
        encoder.calibration.cancel();
        current_sense.invalidateCalibration();
        foc.reset(0.0f);
        runtime.drive = DriveMode::Off;
        if (runtime.power_state != PowerState::Fault)
        {
            runtime.power_state = PowerState::Off;
            runtime.state = State::Off;
        }
        return ControlOutput{};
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
            runtime.power_state = PowerState::Off;
            runtime.state = State::Off;
            return stop();
        }
    }
    if (runtime.power_state == PowerState::Fault)
    {
        return {};
    }
    const auto request = pending_command_;
    pending_command_ = PowerCommand::None;
    const auto mode = command.mode;
    if (mode == State::Off || request == PowerCommand::Stop)
    {
        if (runtime.power_state != PowerState::Off)
        {
            return stop();
        }
        runtime.state = State::Off;
        runtime.drive = DriveMode::Off;
        return {};
    }
    const auto& sample = current_sense.measurement;
    const bool bus_ok = input.bus_fresh && std::isfinite(sample.vbus_v) &&
                        sample.vbus_v >= motor_limits::bus_min_v &&
                        sample.vbus_v <= motor_limits::bus_max_v;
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
        /* A/B 实测与重构 C 执行相电流限幅；末位实测 C 只观测，不做三相和判断。 */
        const float phases[] = {sample.current_a[0], sample.current_a[1],
                                -sample.current_a[0] - sample.current_a[1]};
        for (float phase : phases)
        {
            if (!std::isfinite(phase) || std::abs(phase) > motor_limits::phase_trip_a)
            {
                trip(Overcurrent);
                return {};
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
                return stop();
            }
            foc.setPhase(encoder.calibration.status.phase);
            id = encoder.calibration.status.current_a;
            iq = 0.0f;
        }
        else
        {
            if (!reference_enabled_)
            {
                return stop();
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
    runtime.state = runtime.power_state == PowerState::Running ? mode : State::Calibrating;
    runtime.drive =
        runtime.power_state == PowerState::Running
            ? DriveMode::Encoder
            : (runtime.power_state == PowerState::EncoderCalibration ? DriveMode::Calibration
                                                                     : DriveMode::Off);
    output.wake = true;
    return output;
}
