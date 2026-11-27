#include "current_sense.hpp"

void CurrentSense::initialize(const Config& config)
{
    config_ = config;
    volt_per_count_ = config.adc_reference_v / 4095.0f;
    const float parallel_ohm = config.sense_upper_ohm * config.sense_lower_ohm /
                               (config.sense_upper_ohm + config.sense_lower_ohm);
    ampere_per_count_ = volt_per_count_ * config.mirror_ratio / parallel_ohm;
    nominal_zero_count_ =
        4095.0f * config.sense_lower_ohm / (config.sense_upper_ohm + config.sense_lower_ohm);
    vbus_volt_per_count_ =
        volt_per_count_ * (config.vbus_upper_ohm + config.vbus_lower_ohm) / config.vbus_lower_ohm;
    measurement = {};
    for (uint32_t phase = 0; phase < 3U; ++phase)
    {
        baseline_sum_[phase] = 0U;
        measurement.offset_count[phase] = 0U;
    }
    settle_remaining_ = config.settle_samples;
    state = settle_remaining_ == 0U ? State::Sampling : State::Settling;
}

void CurrentSense::observe(const AdcSample& sample)
{
    if (state == State::Idle)
    {
        return;
    }
    measurement.raw = sample;
    measurement.rail_mask = 0U;
    measurement.current_valid = false;
    for (uint32_t phase = 0; phase < 3U; ++phase)
    {
        const float raw = static_cast<float>(sample.phase[phase]);
        measurement.pin_voltage_v[phase] = raw * volt_per_count_;
        /* 正号遵循 MP6543H 的 LS 检测方向；电机相电流正方向在同步采样阶段另行核对。 */
        measurement.nominal_current_a[phase] = (raw - nominal_zero_count_) * ampere_per_count_;
        if (sample.phase[phase] == 0U || sample.phase[phase] >= 4095U)
        {
            measurement.rail_mask |= static_cast<uint8_t>(1U << phase);
        }
    }
    measurement.vbus_v = static_cast<float>(sample.vbus) * vbus_volt_per_count_;
    measurement.vbus_mv = static_cast<uint16_t>(measurement.vbus_v * 1000.0f + 0.5f);
    if (sample.vbus == 0U || sample.vbus >= 4095U)
    {
        measurement.rail_mask |= 8U;
    }

    if (state == State::Ready)
    {
        measurement.current_valid = (measurement.rail_mask & 3U) == 0U;
        for (uint32_t phase = 0; phase < 3U; ++phase)
        {
            /* 电流镜正方向是低侧回流方向，电机绕组正电流方向与其相反。 */
            measurement.current_a[phase] =
                (static_cast<float>(measurement.offset_count[phase]) - sample.phase[phase]) *
                ampere_per_count_;
        }
        return;
    }
    if (state == State::Calibrating)
    {
        if (calibration_wait_ != 0U)
        {
            --calibration_wait_;
            return;
        }
        for (uint32_t phase = 0; phase < 3U; ++phase)
        {
            const uint16_t raw = sample.phase[phase];
            calibration_sum_[phase] += raw;
            if (raw < calibration_min_[phase])
            {
                calibration_min_[phase] = raw;
            }
            if (raw > calibration_max_[phase])
            {
                calibration_max_[phase] = raw;
            }
        }
        if (++measurement.calibration_samples == config_.baseline_samples)
        {
            bool valid = true;
            for (uint32_t phase = 0; phase < 3U; ++phase)
            {
                const uint16_t offset = static_cast<uint16_t>(
                    (calibration_sum_[phase] + config_.baseline_samples / 2U) /
                    config_.baseline_samples);
                measurement.offset_count[phase] = offset;
                /* 拒绝偏离半参考超过 256 计数，或平均期间峰峰值超过 32 计数的零偏。 */
                /* C 零偏照常记录，但只由 A/B 决定闭环标定能否通过。 */
                if (phase < 2U)
                {
                    valid = valid && __builtin_fabsf(offset - nominal_zero_count_) <= 256.0f &&
                            calibration_max_[phase] - calibration_min_[phase] <= 32;
                }
            }
            state = valid ? State::Ready : State::CalibrationFailed;
        }
        return;
    }
    if (state == State::CalibrationFailed)
    {
        return;
    }
    if (state == State::Settling)
    {
        if (--settle_remaining_ == 0U)
        {
            state = State::Sampling;
        }
        return;
    }
    if (state == State::Sampling)
    {
        for (uint32_t phase = 0; phase < 3U; ++phase)
        {
            baseline_sum_[phase] += sample.phase[phase];
        }
        if (++measurement.baseline_samples == config_.baseline_samples)
        {
            for (uint32_t phase = 0; phase < 3U; ++phase)
            {
                measurement.baseline_count[phase] =
                    static_cast<uint16_t>((baseline_sum_[phase] + config_.baseline_samples / 2U) /
                                          config_.baseline_samples);
            }
            state = State::Observing;
        }
        return;
    }
    for (uint32_t phase = 0; phase < 3U; ++phase)
    {
        const int32_t delta = static_cast<int32_t>(sample.phase[phase]) -
                              static_cast<int32_t>(measurement.baseline_count[phase]);
        measurement.baseline_delta_a[phase] = static_cast<float>(delta) * ampere_per_count_;
    }
}

void CurrentSense::startCalibration()
{
    measurement.current_valid = false;
    measurement.calibration_samples = 0U;
    calibration_wait_ = config_.settle_samples;
    for (uint32_t phase = 0; phase < 3U; ++phase)
    {
        calibration_sum_[phase] = 0U;
        calibration_min_[phase] = 4095U;
        calibration_max_[phase] = 0U;
        measurement.current_a[phase] = 0.0f;
    }
    state = State::Calibrating;
}

void CurrentSense::invalidateCalibration()
{
    measurement.current_valid = false;
    for (float &current : measurement.current_a)
    {
        current = 0.0f;
    }
    if (state == State::Ready || state == State::Calibrating || state == State::CalibrationFailed)
    {
        state = State::Observing;
    }
}
