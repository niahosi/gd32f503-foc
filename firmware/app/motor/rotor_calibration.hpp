#pragma once
#include <stdint.h>

/** @brief 移植 G491 的搜 Z、回零、保持对齐流程；由 30 kHz 路径分频到 5 kHz 调用。 */
class RotorCalibration
{
public:
    enum class State : uint32_t { Idle, Search, Align, Ready, Failed };
    enum Error : uint32_t { None=0, Timeout=1, NoResponse=2 };
    struct Config
    {
        float current_a{0.70f};
        float ramp_a_s{3.0f};
        uint32_t search_hz{20U};
        uint32_t align_ms{300U};
    };
    struct Status
    {
        State state{State::Idle};
        uint32_t error{}, phase{}, phase_offset{}, index_events{};
        int32_t direction{};
        float current_a{};
    };
    bool start(uint16_t count, uint32_t index_events, float current_limit_a = 1.0f);
    void update(uint16_t count, uint32_t index_events);
    void cancel();
    uint32_t phase(uint16_t count) const;
    Config config{};
    Status status{};
private:
    Config active_{};
    uint32_t step_{}, ticks_{}, sweep_ticks_{}, sweep_limit_{}, initial_index_{};
    uint16_t last_count_{};
    int32_t movement_{}, search_direction_{1};
};
