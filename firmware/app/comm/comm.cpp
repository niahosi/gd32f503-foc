#include "comm.hpp"

#include "app.hpp"
#include "app_config.h"
#include "axis.hpp"
#include "device_config.h"

#include <limits.h>
#include <string.h>

volatile UartDebug uart_debug{};

namespace
{
/* 以下是 G491 原始位，不是上位机统一位；离线 bit7 由 G474 按应答超时生成。 */
constexpr uint16_t fault_locked_rotor = 1U << 0U; ///< 旧堵转位；已停用上报，保留用于清除与屏蔽。
constexpr uint16_t fault_over_current = 1U << 2U; ///< 软件过流恢复等待中，G474 保持 bit2。
/* G474 将原始 bit3 映射为上位机 bit6；这里仅表示编码器异常。 */
constexpr uint16_t fault_encoder = 1U << 3U;
constexpr uint16_t live_fault_mask = fault_locked_rotor | fault_over_current | fault_encoder;

/** @brief 两字节原始值按小端拼接；有符号字段由调用处再转为 int16_t。 */
uint16_t readU16(const uint8_t *data)
{
    return static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8U);
}

/** @brief 按小端输出原始两字节，负数通过补码位模式传输。 */
void writeU16(uint8_t *data, uint16_t value)
{
    data[0] = static_cast<uint8_t>(value);
    data[1] = static_cast<uint8_t>(value >> 8U);
}

} // namespace

/* 初始化与收帧入口。 */

void LegacyProtocol::reset(const Config& cfg)
{
    uart_debug.device_id = cfg.device_id;
    registers_ = {};
    registers_.device_id = cfg.device_id;
    registers_.baud = cfg.baud;
    registers_.over_temp_lim_c = cfg.over_temp_lim_c;
    registers_.over_temp_restart_c = cfg.over_temp_restart_c;
    registers_.curr_lim_ma = cfg.curr_lim_ma;
    registers_.oc_time_ms = cfg.oc_time_ms;
    registers_.vel_lim_rad_s = cfg.vel_lim_rad_s;
}

uint8_t LegacyProtocol::deviceId() const
{
    return static_cast<uint8_t>(registers_.device_id);
}

uint16_t
LegacyProtocol::process(const uint8_t *buffer, uint16_t length, uint8_t response[response_size])
{
    ++uart_debug.parse_count;
    uart_debug.device_id = deviceId();
    uart_debug.cmd = buffer != nullptr && length > 4U ? buffer[4] : 0U;
    uart_debug.result = UartDebug::Result::BadHeader;
    /* 1. 检查帧头和最小长度，保证后续能读取 LEN、ID、CMD。 */
    if (buffer == nullptr || length < 6U || buffer[0] != 0x55U || buffer[1] != 0xAAU)
    {
        return 0U;
    }

    /* 请求格式：55 AA LEN ID CMD DATA... SUM；LEN 只包含 CMD 和 DATA。
     * 最短点名为 LEN=1；也接受带两个保留字节的点名。整帧长为 LEN+5。
     * 此处只处理第一帧，既不重组分段，也不循环提取尾部可能粘连的下一帧。
     */
    const uint8_t payload_length = buffer[2];
    const uint16_t packet_length = static_cast<uint16_t>(payload_length) + 5U;
    /* 2. 检查整帧长度、设备 ID 和累加校验。 */
    if (payload_length < 1U || payload_length > max_data_len || packet_length > length)
    {
        uart_debug.result = UartDebug::Result::BadLength;
        return 0U;
    }
    const bool broadcast = buffer[3] == 0xFFU;
    if (buffer[3] != deviceId() && !broadcast)
    {
        uart_debug.result = UartDebug::Result::WrongId;
        return 0U;
    }
    if (checksum(&buffer[2], static_cast<uint16_t>(payload_length) + 2U) !=
        buffer[packet_length - 1U])
    {
        uart_debug.result = UartDebug::Result::BadChecksum;
        return 0U;
    }
    uart_debug.result = UartDebug::Result::Rejected;

    if (broadcast)
    {
        /* 广播只允许单独写左右手，不接受点名、位置或其他参数，且绝不回包。
         * 当前地址保持到统一复位，避免逐颗切换造成临时重号。 */
        if (payload_length == 5U && buffer[4] == Command::Write &&
            readU16(&buffer[5]) == Register::Hand && readU16(&buffer[7]) <= 1U)
        {
            if (writeRegisters(Register::Hand, &buffer[4], payload_length, response) != 0U)
            {
                uart_debug.result = UartDebug::Result::HandBroadcast;
            }
        }
        return 0U;
    }

    /* 3. 将 |Iq| 从 A 换成 mA，并刷新故障位；必须在执行写命令之前更新反馈。 */
    registers_.curr_meas_ma = toI16(__builtin_fabsf(axis_.foc.iq_a) * 1000.0f);
    /* 实时故障每次查询都重算，避免同一快照内写零掩盖仍存在的故障。 */
    uint16_t faults = 0U;
    if (axis_.runtime.oc_recovering || (axis_.runtime.error & Axis::Overcurrent) != 0U)
    {
        faults |= fault_over_current;
    }
    if (axis_.encoder.calibration.status.error != 0U || (axis_.runtime.error & Axis::EncoderFault) != 0U)
    {
        faults |= fault_encoder;
    }
    registers_.fault_code = (registers_.fault_code & ~live_fault_mask) | faults;

    /* 4. CMD 决定做什么；读写命令中的 ADDR 决定操作哪个参数。 */
    const uint8_t *data = &buffer[4];
    const uint8_t command = data[0];
    switch (command)
    {
    case Command::Read:
    {
        /* data：CMD、ADDR低、ADDR高、数量；应答回显地址，随后是各参数值。 */
        if (payload_length < 4U)
        {
            return 0U;
        }
        const uint16_t address = readU16(&data[1]);
        const uint8_t count = data[3];
        if (count == 0U || static_cast<uint16_t>(count) * 2U + 2U > max_data_len)
        {
            return 0U;
        }

        uint8_t values[max_data_len] = {};
        writeU16(values, address);
        for (uint8_t index = 0U; index < count; ++index)
        {
            writeU16(&values[2U + index * 2U], readRegister(address + index));
        }
        return makeResponse(Command::Read, values, 2U + count * 2U, response);
    }

    case Command::Write:
        /* 写入不带数量字段，由 LEN 推导：(LEN-3)/2；值区从 data[3] 开始。 */
        return payload_length >= 3U
                   ? writeRegisters(readU16(&data[1]), data, payload_length, response)
                   : 0U;

    case Command::Status:
        /* 通信在线与电机健康分离：校准中或校准失败也回复，故障由状态字节表达。 */
        return statusResponse(Command::Status, 0U, response);

    case Command::SyncPos:
    {
        /* 同步位置：CMD、ADDR低/高、ID3位置、ID7位置、ID11位置、ID15位置、ID19位置。
         * 当前只按本机 ID 取槽位，不使用 ADDR 选择功能，也不发送应答。
         */
        uint8_t slot;
        switch (deviceId())
        {
        case 3U:
            slot = 0U;
            break;
        case 7U:
            slot = 1U;
            break;
        case 11U:
            slot = 2U;
            break;
        case 15U:
            slot = 3U;
            break;
        case 19U:
            slot = 4U;
            break;
        default:
            return 0U;
        }
        const uint8_t offset = 3U + slot * 2U;
        if (static_cast<uint16_t>(offset) + 1U >= payload_length)
        {
            return 0U;
        }
        const int16_t position = static_cast<int16_t>(readU16(&data[offset]));
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        applyPosition(position);
        if (primask == 0U)
        {
            __enable_irq();
        }
        uart_debug.result = UartDebug::Result::SyncPosition;
        return 0U;
    }

    default:
        uart_debug.result = UartDebug::Result::Unsupported;
        return 0U;
    }
}

/* 写入流程：Flash 命令与 RAM 参数分开执行。 */

uint16_t LegacyProtocol::writeRegisters(uint16_t reg_addr,
                                        const uint8_t *data,
                                        uint8_t data_len,
                                        uint8_t response[response_size])
{
    /* process() 已保证 data 从 CMD 开始且长度至少为 3。 */
    if ((data_len - 3U) % 2U != 0U)
    {
        return 0U;
    }
    const uint8_t reg_count = static_cast<uint8_t>((data_len - 3U) / 2U);
    if (reg_count == 0U)
    {
        return 0U;
    }

    /* 左右手设置仍保持停机，复位后按新配置切换 ID。 */
    if (reg_addr == Register::Hand)
    {
        const uint16_t value = readU16(&data[3U]);
        if (reg_count != 1U || value > 1U)
        {
            return 0U;
        }
        axis_.stopControl();
        platform_delay_ms(1U);
        return dev_cfg_write(static_cast<uint8_t>(value))
                   ? statusResponse(Command::Write, reg_addr, response)
                   : 0U;
    }
    if (reg_addr == Register::SaveGains && (data_len != 5U || readU16(&data[3U]) != 1U))
    {
        return 0U;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    /* 同一临界区内记住原命令、更新增益并请求停机，避免新增益先驱动一拍。 */
    const Axis::Command saved_command = axis_.command;
    const Axis::DriveMode saved_drive = axis_.runtime.drive;
    uint8_t written = 0U;
    if (reg_addr == Register::SaveGains)
    {
        written = reg_count;
    }
    else
    {
        /* 按顺序执行；后续地址失败时，前面完成的写入不回滚。 */
        for (; written < reg_count; ++written)
        {
            const uint16_t address = reg_addr + written;
            const int16_t value = static_cast<int16_t>(readU16(&data[3U + written * 2U]));
            if (!writeRegister(address, value))
            {
                break;
            }
        }
    }

    /* 0x3A～0x3F 未实现，因此能修改增益的请求一定从 0x40～0x42 开始。 */
    uint8_t gain_count = 0U;
    if (reg_addr == Register::SaveGains)
    {
        gain_count = 3U;
    }
    else if (reg_addr >= Register::PosKp && reg_addr <= Register::VelKi)
    {
        gain_count = written;
    }
    if (gain_count != 0U)
    {
        axis_.stopControl();
    }
    if (primask == 0U)
    {
        __enable_irq();
    }

    if (gain_count != 0U)
    {
        /* TIM3 在等待期间关闭 PWM；Flash 擦写允许中断运行，一帧只保存一次。 */
        platform_delay_ms(1U);
        const uint8_t first =
            reg_addr == Register::SaveGains ? 0U : static_cast<uint8_t>(reg_addr - Register::PosKp);
        if (!loop_cfg::write(axis_.controller.cfg, first, gain_count))
        {
            return 0U; // 保存失败保持停机，已应用的 RAM 增益保留。
        }

        /* 只恢复原本正在闭环的命令；不能覆盖等待或擦写期间出现的故障状态。 */
        const uint32_t resume_mask = __get_PRIMASK();
        __disable_irq();
        if (saved_drive == Axis::DriveMode::Encoder &&
            axis_.runtime.target_state == Axis::State::Off)
        {
            axis_.command = saved_command;
            /* 先恢复完整命令，最后发布闭环请求；轨迹由 Axis 从当前位置重新规划。 */
            axis_.runtime.target_state = saved_command.mode;
        }
        if (resume_mask == 0U)
        {
            __enable_irq();
        }
    }

    return written == reg_count ? statusResponse(Command::Write, reg_addr, response) : 0U;
}

/* 寄存器映射：读值和写值都使用同一组 ADDR。 */

uint16_t LegacyProtocol::readRegister(uint16_t address) const
{
    switch (address)
    {
    case Register::DeviceId:
        return registers_.device_id;
    case Register::Hand:
        return dev_cfg_read();
    case Register::SoftwareVersion:
        return APP_SOFTWARE_VERSION;
    case Register::Baud:
        return registers_.baud;
    case Register::Zero:
        return registers_.calib_enabled;
    case Register::Dir:
        return registers_.dir_reversed;
    case Register::StartupCount:
        return registers_.startup_count;
    case Register::OverTempLim:
        return registers_.over_temp_lim_c;
    case Register::OverTempRestart:
        return registers_.over_temp_restart_c;
    case Register::CurrLim:
        return registers_.curr_lim_ma;
    case Register::OcTime:
        return registers_.oc_time_ms;
    case Register::VelLim:
    case Register::PosVelLim:
    case Register::VelLimAlias:
        return registers_.vel_lim_rad_s;
    case Register::CtrlMode:
        return registers_.ctrl_mode;
    case Register::VelTgt:
        return static_cast<uint16_t>(registers_.vel_tgt_rad_s);
    case Register::PosTgt:
        return static_cast<uint16_t>(registers_.pos_tgt_rad);
    case Register::PosEst:
    {
        /* 先按当前兼容规则分别截断位置和偏移，再相减并处理协议方向。
         * 返回的是协议机械坐标，不是 TIM2 原始计数，也不是电角度。
         */
        int32_t pos_rad = toI16(axis_.estimate.pos_est_rad);
        if (registers_.calib_enabled != 0U)
        {
            pos_rad -= toI16(axis_.estimate.pos_offset_rad);
        }
        if (registers_.dir_reversed != 0U)
        {
            pos_rad = -pos_rad;
        }
        if (pos_rad > INT16_MAX)
        {
            pos_rad = INT16_MAX;
        }
        else if (pos_rad < INT16_MIN)
        {
            pos_rad = INT16_MIN;
        }
        return static_cast<uint16_t>(pos_rad);
    }
    case Register::CurrMeas:
        return static_cast<uint16_t>(registers_.curr_meas_ma);
    case Register::ForceValue:
        return registers_.force_value;
    case Register::ForceAdc:
        return registers_.force_adc;
    case Register::Temp:
        return registers_.temp_c;
    case Register::FaultCode:
        /* 统一屏蔽旧堵转位，避免外部写入故障镜像后又在本次应答中回报。 */
        return registers_.fault_code & ~fault_locked_rotor;
    case Register::PosOffset:
        return static_cast<uint16_t>(toI16(axis_.estimate.pos_offset_rad));
    case Register::PosKp:
    case Register::VelKp:
    case Register::VelKi:
    {
        const auto entry = param_table::find(axis_, address);
        return static_cast<uint16_t>(__builtin_roundf(entry.read() * entry.legacy_scale));
    }
    case Register::SaveGains:
        return 0U;
    default:
        return 0U;
    }
}

bool LegacyProtocol::writeRegister(uint16_t address, int16_t value)
{
    /* 三个增益寄存器连续分配，外部输入只允许 0～32767。 */
    if (address >= Register::PosKp && address <= Register::VelKi && value < 0)
    {
        return false;
    }

    switch (address)
    {
    case Register::Baud:
        registers_.baud = static_cast<uint16_t>(value);
        return true;
    case Register::Zero:
        applyZero(static_cast<uint16_t>(value));
        return true;
    case Register::Dir:
        registers_.dir_reversed = static_cast<uint16_t>(value);
        return true;
    case Register::SoftwareVersion:
    case Register::Save:
    case Register::PosEst:
        /* 旧协议允许写入但不产生实际动作。 */
        return true;
    case Register::StartupCount:
        registers_.startup_count = static_cast<uint16_t>(value);
        return true;
    case Register::OverTempLim:
        registers_.over_temp_lim_c = static_cast<uint16_t>(value);
        return true;
    case Register::OverTempRestart:
        registers_.over_temp_restart_c = static_cast<uint16_t>(value);
        return true;
    case Register::CurrLim:
        registers_.curr_lim_ma = static_cast<uint16_t>(value);
        if (registers_.curr_lim_ma > Axis::max_curr_lim_ma)
        {
            registers_.curr_lim_ma = Axis::max_curr_lim_ma;
        }
        axis_.config.curr_lim_a = static_cast<float>(registers_.curr_lim_ma) * 0.001f;
        return true;
    case Register::OcTime:
        registers_.oc_time_ms = static_cast<uint16_t>(value);
        axis_.config.oc_time_ms = registers_.oc_time_ms;
        return true;
    case Register::VelLim:
    case Register::PosVelLim:
        registers_.vel_lim_rad_s = static_cast<uint16_t>(value);
        if (registers_.vel_lim_rad_s > Axis::max_vel_lim_rad_s)
        {
            registers_.vel_lim_rad_s = Axis::max_vel_lim_rad_s;
        }
        axis_.config.vel_lim_rad_s = static_cast<float>(registers_.vel_lim_rad_s);
        return true;
    case Register::StallTime:
        /* 兼容 G474 的堵转时间配置：确认写入，但当前 APP 不保存也不执行。 */
        return true;
    case Register::CtrlMode:
        registers_.ctrl_mode = static_cast<uint16_t>(value);
        return true;
    case Register::VelTgt:
        registers_.vel_tgt_rad_s = value;
        /* 收到速度目标时切换闭环，零目标也允许速度阻尼。 */
        if (registers_.ctrl_mode == 2U)
        {
            const float speed = static_cast<float>(value);
            axis_.command.vel_tgt_rad_s = registers_.dir_reversed != 0U ? -speed : speed;
            axis_.command.mode = Axis::State::Velocity;
        }
        return true;
    case Register::PosTgt:
        applyPosition(value);
        return true;
    case Register::CurrMeas:
        registers_.curr_meas_ma = value;
        return true;
    case Register::ForceValue:
        registers_.force_value = static_cast<uint16_t>(value);
        return true;
    case Register::ForceAdc:
        registers_.force_adc = static_cast<uint16_t>(value);
        return true;
    case Register::Temp:
        registers_.temp_c = static_cast<uint16_t>(value);
        return true;
    case Register::FaultCode:
        registers_.fault_code = static_cast<uint16_t>(value);
        if (value == 0)
        {
            axis_.stopControl();
            axis_.command.clear_errors = true;
        }
        return true;
    case Register::PosOffset:
        /* 直接写偏移不会自动开启 calib_enabled，也不会同步目标，需由上级安排。 */
        axis_.estimate.pos_offset_rad = static_cast<float>(value);
        return true;
    case Register::VelLimAlias:
        registers_.vel_lim_rad_s = static_cast<uint16_t>(value);
        return true;
    case Register::PosKp:
    case Register::VelKp:
    case Register::VelKi:
    {
        const auto entry = param_table::find(axis_, address);
        entry.write(static_cast<float>(value) / entry.legacy_scale);
        axis_.controller.reset();
        return true;
    }
    default:
        return false;
    }
}

/* 位置动作：协议机械坐标转换与 RAM 机械零点。 */

void LegacyProtocol::applyPosition(int16_t pos_tgt_rad)
{
    /* 内部目标 = 方向修正后的协议目标 + 已启用的机械零点偏移。
     * 只转换位置坐标，不改变编码器校准方向和电角偏置。
     */
    const int16_t directed =
        registers_.dir_reversed != 0U ? static_cast<int16_t>(-pos_tgt_rad) : pos_tgt_rad;
    const float command = static_cast<float>(directed) +
                          (registers_.calib_enabled != 0U ? axis_.estimate.pos_offset_rad : 0.0f);
    registers_.pos_tgt_rad = pos_tgt_rad;
    /* 单次指令更新保持目标；后续通信静默也继续位置闭环。 */
    axis_.command.pos_tgt_rad = command;
    axis_.command.mode = Axis::State::Position;
}

void LegacyProtocol::applyZero(uint16_t enabled)
{
    registers_.calib_enabled = enabled;
    if (enabled != 1U)
    {
        /* 非 1 写入只清除偏移，不重记零点，也不另发运动目标。常规关闭值为 0。 */
        axis_.estimate.pos_offset_rad = 0.0f;
        return;
    }

    /* G474 负责寻找机械限位；G491 只将当前估算位置记作 RAM 机械零点。
     * 不清 TIM2、不修改 Z 相/电角偏置、不写 Flash。新位置命令由 G474 指定回退量。
     */
    const float actual = axis_.estimate.pos_est_rad;
    axis_.estimate.pos_offset_rad = actual;
    registers_.pos_tgt_rad = 0;
    /* 只在当前位置建立零点并保持，回退目标由 G474 后续位置指令给出。 */
    axis_.command.pos_tgt_rad = actual;
    axis_.command.mode = Axis::State::Position;
    /* 清掉旧轨迹的速度、加速度和速度积分，避免写零后仍沿旧目标继续运动。 */
    axis_.trajectory_.reset(actual);
    axis_.pos_filter = {};
    axis_.pos_hold = {};
    axis_.controller.reset();
}

/* 应答组帧。 */

uint16_t LegacyProtocol::statusResponse(uint8_t command,
                                        uint16_t first_word,
                                        uint8_t response[response_size])
{
    uint8_t status_data[14] = {0};

    /* 0x30/0x32 应答共 20 字节，LEN=0x0F；原力值槽替换为实际速度，未增加使能字段。
     * status_data 偏移：0..1 首字，2..3 目标位置，4..5 实际位置，6..7 |Iq| mA，
     * 8..9 电机轴实际速度 int16 rpm，10..11 力 ADC，12 温度，13 原始故障。
     * G474 的 DATA[9:10] 或完整帧 response[13:14] 按小端补码读取速度。
     * 完整帧中故障在 response[18]，校验在 response[19]。
     */
    writeU16(&status_data[0], first_word);
    writeU16(&status_data[2], readRegister(Register::PosTgt));
    writeU16(&status_data[4], readRegister(Register::PosEst));
    writeU16(&status_data[6], readRegister(Register::CurrMeas));
    /* 电机轴 rad/s × 60/(2π) 转 rpm，四舍五入，再限制到有符号 16 位。 */
    const float rpm = __builtin_roundf(axis_.estimate.vel_est_rad_s * 9.54929658551372f);
    writeU16(&status_data[8], static_cast<uint16_t>(toI16(rpm)));
    if (command == Command::Write)
    {
        /* 力 ADC 仍按旧规则：写确认回传镜像，点名保持为 0。 */
        writeU16(&status_data[10], readRegister(Register::ForceAdc));
    }
    /* 旧版状态帧的温度和故障只返回低字节。 */
    status_data[12] = static_cast<uint8_t>(readRegister(Register::Temp));
    status_data[13] = static_cast<uint8_t>(readRegister(Register::FaultCode));
    return makeResponse(command, status_data, sizeof(status_data), response);
}

uint16_t LegacyProtocol::makeResponse(uint8_t command,
                                      const uint8_t *data,
                                      uint8_t data_len,
                                      uint8_t response[response_size])
{
    uint8_t frame_length = 0U;
    const uint8_t payload_length = static_cast<uint8_t>(data_len + 1U); // LEN 包含 CMD，但不含 ID。

    /* data 来自内部局部数组，长度已由 process()/statusResponse() 限制。 */
    if (response == nullptr)
    {
        return 0U;
    }

    response[frame_length++] = 0xAAU;
    response[frame_length++] = 0x55U;
    response[frame_length++] = payload_length;
    response[frame_length++] = deviceId();
    response[frame_length++] = command;
    memcpy(&response[frame_length], data, data_len);
    frame_length = static_cast<uint8_t>(frame_length + data_len);
    /* 从 LEN 开始累计 LEN、ID、CMD、DATA，不含 AA 55，也不含校验本身。 */
    response[frame_length++] = checksum(&response[2], static_cast<uint16_t>(payload_length) + 2U);
    uart_debug.result = UartDebug::Result::Reply;
    return frame_length;
}

/* 共用数值处理：有符号字限幅和累加校验。 */

int16_t LegacyProtocol::toI16(float value)
{
    if (value >= static_cast<float>(INT16_MAX))
    {
        return INT16_MAX;
    }
    if (value <= static_cast<float>(INT16_MIN))
    {
        return INT16_MIN;
    }
    return static_cast<int16_t>(value);
}

uint8_t LegacyProtocol::checksum(const uint8_t *bytes, uint16_t length)
{
    uint32_t sum = 0U;

    for (uint16_t index = 0U; index < length; ++index)
    {
        sum += bytes[index];
    }
    return static_cast<uint8_t>(sum);
}

#ifdef GD32F50X
#include "boot_memory_map.h"
#include "boot_protocol_defs.h"
#include <cstring>

LegacyProtocol legacy_protocol{axis};
namespace
{
FrameDecoder decoders[2];
uint8_t device_id{};
bool bootRequest(const uint8_t *f, uint16_t size)
{
    if (size != 14U || f[0] != 0x1A || f[1] != 0x7E || f[2] != 14 || f[3] != 1 || (f[4] != device_id && f[4] != 0xFF) ||
        f[5] != 0x80 || f[6] != 0 || f[7] != 1 || f[8] != 0xFE || f[9] != 0xAA || f[10] != 0x55 || f[12] != 14 ||
        f[13] != 13)
    {
        return false;
    }
    uint8_t sum = 0;
    for (unsigned i = 2; i < 11; ++i)
    {
        sum += f[i];
    }
    return sum == f[11];
}
} // namespace
extern "C" void app_prepare_flash();
extern "C" void app_finish_flash();
void platform_delay_ms(uint32_t duration)
{
    const uint32_t start = app_uptime_ms;
    while (app_uptime_ms - start < duration)
    {
    }
}
void serial_init()
{
    device_id = device_id_read();
    legacy_protocol.reset({
        device_id,
        3U,
        80U,
        60U,
        Axis::max_curr_lim_ma,
        Axis::default_oc_time_ms,
        Axis::max_vel_lim_rad_s,
    });
    serial_port_init();
}
void serial_process()
{
    for (unsigned port = 0; port < 2; ++port)
    {
        if (!serial_config::receiveEnabled(port))
        {
            continue;
        }
        uint8_t byte;
        for (unsigned count = 0; count < 256U && serial_port_read(port, &byte); ++count)
        {
            if (!decoders[port].push(byte, app_uptime_ms, port == 0U))
            {
                continue;
            }
            const auto *frame = decoders[port].frame;
            const auto length = decoders[port].expected;
            ++uart_debug.rx_count;
            uart_debug.rx_bytes += length;
            uart_debug.rx_ms = app_uptime_ms;
            uart_debug.rx_len = length;
            for (unsigned i = 0; i < length; ++i)
            {
                uart_debug.rx[i] = frame[i];
            }
            uint8_t response[128];
            uint16_t size = 0;
            /// RTT 持有控制权时，丢弃串口请求，防止覆盖目标或切入 Boot。
            if (rtt_debug_owns_control())
            {
                continue;
            }
            const bool fast_boot = port == 0U && length == BOOT_FAST_FRAME_OVERHEAD &&
                                   frame[0] == BOOT_FAST_HEADER0 && frame[1] == BOOT_FAST_HEADER1 &&
                                   (frame[2] == device_id || frame[2] == 0xFFU) &&
                                   frame[3] == BOOT_FAST_PING && frame[5] == 0U && frame[6] == 0U &&
                                   boot_fast_crc16(frame + 2U, 5U) ==
                                       (frame[7] | (static_cast<uint16_t>(frame[8]) << 8U));
            const bool boot = fast_boot || bootRequest(frame, length);
            if (boot)
            {
                app_prepare_flash();
            }
            if (fast_boot)
            {
                response[0] = BOOT_FAST_HEADER0;
                response[1] = BOOT_FAST_HEADER1;
                response[2] = device_id;
                response[3] = BOOT_FAST_PING | BOOT_FAST_RESPONSE;
                response[4] = frame[4];
                response[5] = 3U;
                response[6] = 0U;
                response[7] = 0U;
                response[8] = device_id;
                response[9] = 1U;
                const uint16_t crc = boot_fast_crc16(response + 2U, 8U);
                response[10] = static_cast<uint8_t>(crc);
                response[11] = static_cast<uint8_t>(crc >> 8U);
                size = 12U;
            }
            else if (boot)
            {
                std::memcpy(response, frame, 14U);
                response[3] = 0x81;
                response[4] = device_id;
                response[11] = 0;
                for (unsigned i = 2; i < 11; ++i)
                {
                    response[11] += response[i];
                }
                size = 14;
            }
            else if (frame[0] == 0x55)
            {
                size = legacy_protocol.process(frame, length, response);
            }
            if (size == 0U)
            {
                continue;
            }
            uart_debug.tx_ms = app_uptime_ms;
            uart_debug.tx_len = size;
            for (unsigned i = 0; i < size; ++i)
            {
                uart_debug.tx[i] = response[i];
            }
            if (serial_port_send(port, response, size))
            {
                ++uart_debug.tx_count;
                if (boot)
                {
                    const auto start = app_uptime_ms;
                    while (serial_port_busy(port) && app_uptime_ms - start < 20U)
                    {
                    }
                    if (!serial_port_busy(port))
                    {
                        *reinterpret_cast<volatile uint32_t *>(BOOT_REQUEST_ADDR) = BOOT_REQUEST_MAGIC;
                        __DSB();
                        NVIC_SystemReset();
                    }
                    ++uart_debug.tx_fail;
                }
            }
            else
            {
                ++uart_debug.tx_busy;
            }
            if (boot)
            {
                app_finish_flash();
            }
        }
    }
}
#endif
