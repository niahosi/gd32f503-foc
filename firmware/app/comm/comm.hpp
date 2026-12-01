#pragma once

/**
 * @file comm.hpp
 * @brief 既有 55 AA 串口协议的解析、寄存器映射与响应组帧。
 * @note 这里采用当前 G474/G491 的兼容地址定义；部分地址与厂家 PDF 含义不同。
 *       位置使用电机轴整数 rad，不采用厂家文档中的全行程 2000 步换算。
 */

#include "../../boot/include/boot_protocol.h"
#include "axis.hpp"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

namespace serial_config
{
/* 启用 G474 主控口接收，运动和参数命令沿用 G491 协议。 */
inline constexpr bool host_rx_enabled = true;
// inline constexpr bool host_rx_enabled = false; // true;
constexpr bool receiveEnabled(unsigned port)
{
    return port == 0U || (port == 1U && host_rx_enabled);
}
} // namespace serial_config

/**
 * @brief 单轴核心参数的统一描述表，供 RTT 调试协议与 55AA 兼容协议共享同一份地址、指针与上下限。
 */

namespace param_table
{
struct Entry
{
    uint16_t id{};
    float *plain{};
    volatile float *shared{};
    float min_val{};
    float max_val{};
    float legacy_scale{}; ///< 55AA 协议整数换算倍率；0 表示仅调试协议可见。

    bool valid() const
    {
        return plain != nullptr || shared != nullptr;
    }

    float read() const
    {
        return plain != nullptr ? *plain : *shared;
    }

    void write(float value) const
    {
        if (plain != nullptr)
        {
            *plain = value;
        }
        else
        {
            *shared = value;
        }
    }
};

/** @brief 按参数 ID 查找对应的 Axis 字段与合法范围；未命中返回无效项。 */
inline Entry find(Axis &axis, uint16_t id)
{
    const Entry table[] = {
        {0x20U, nullptr, &axis.config.curr_lim_a, 0.0f, static_cast<float>(Axis::max_curr_lim_ma) * 0.001f, 1000.0f},
        {0x22U, nullptr, &axis.config.vel_lim_rad_s, 0.0f, static_cast<float>(Axis::max_vel_lim_rad_s), 1.0f},
        {0x40U, nullptr, &axis.controller.cfg.pos_gain, 0.0f, 327.67f, 100.0f},
        {0x41U, nullptr, &axis.controller.cfg.vel_gain, 0.0f, 0.032767f, 1000000.0f},
        {0x42U, nullptr, &axis.controller.cfg.vel_i_gain, 0.0f, 3.2767f, 10000.0f},
        {0x50U, &axis.foc.cfg.kp, nullptr, 0.0f, 0.1f, 0.0f},
        {0x51U, &axis.foc.cfg.ki, nullptr, 0.0f, 600.0f, 0.0f},
        {0x52U, nullptr, &axis.config.vel_ramp_rate_rad_s2, 0.0f, 1000000.0f, 0.0f},
        {0x53U, nullptr, &axis.config.vel_lim_rad_s, 0.01f, 1800.0f, 0.0f},
        {0x54U, &axis.trajectory_.config().acc_lim_rad_s2, nullptr, 0.01f, 1000000.0f, 0.0f},
        {0x55U, &axis.trajectory_.config().acc_lim_rad_s2, nullptr, 0.01f, 1000000.0f, 0.0f},
    };
    for (const auto &entry : table)
    {
        if (entry.id == id)
        {
            return entry;
        }
    }
    return {};
}

/** @brief 统一查表读写浮点参数；写入时严格校验上下限，越界直接拒绝。 */
inline bool access(Axis &axis, uint16_t id, float &value, bool write)
{
    const Entry entry = find(axis, id);
    if (!entry.valid())
    {
        return false;
    }
    if (write)
    {
        if (value < entry.min_val || value > entry.max_val)
        {
            return false;
        }
        entry.write(value);
        if (id == 0x54U || id == 0x55U)
        {
            /* S 曲线加减速共用上限，修改后重新建立规划参数。 */
            axis.trajectory_.initialize(axis.trajectory_.config());
        }
    }
    value = entry.read();
    return true;
}
} // namespace param_table

#ifdef __cplusplus
extern "C"
{
#endif
    void serial_port_init(void);
    bool serial_port_read(unsigned port, uint8_t *byte);
    bool serial_port_send(unsigned port, const uint8_t *data, uint16_t length);
    bool serial_port_busy(unsigned port);
#ifdef __cplusplus
}
#endif

/** @brief 两路串口共用逐字节组帧，只有调试口支持高速升级握手。 */
class FrameDecoder
{
  public:
    uint8_t frame[128]{}; ///< 已完整接收的帧数据，有效长度为 expected。
    uint16_t expected{};  ///< 当前帧期望总字节数。

    void reset()
    {
        length_ = expected = 0U;
    }

    bool push(uint8_t byte, uint32_t now_ms, bool fast_enabled = false)
    {
        if (length_ && now_ms - last_ms_ > (frame[0] == BOOT_FAST_HEADER0 ? 20U : 10U))
        {
            reset();
        }
        last_ms_ = now_ms;
        const bool starts_frame = byte == 0x55U || byte == 0x1AU || (fast_enabled && byte == BOOT_FAST_HEADER0);
        if (length_ == 0U)
        {
            if (starts_frame)
            {
                expected = 0U;
                frame[length_++] = byte;
            }
            return false;
        }
        if ((length_ == 1U && byte != (frame[0] == 0x55U   ? 0xAAU
                                       : frame[0] == 0x1AU ? 0x7EU
                                                           : BOOT_FAST_HEADER1)) ||
            (length_ == 2U && (frame[0] == 0x55U ? (byte < 1U || byte > 70U) : frame[0] == 0x1AU && byte != 14U)))
        {
            reset();
            if (starts_frame)
            {
                frame[length_++] = byte;
            }
            return false;
        }
        if (frame[0] == BOOT_FAST_HEADER0)
        {
            /** @note App 只处理空载荷握手，其余高速帧按声明长度跳过。 */
            if (length_ < BOOT_FAST_FRAME_OVERHEAD)
            {
                frame[length_] = byte;
            }
            ++length_;
            if (length_ == 7U)
            {
                const uint16_t payload = frame[5] | (static_cast<uint16_t>(frame[6]) << 8U);
                if (payload > BOOT_FAST_MAX_PAYLOAD)
                {
                    reset();
                    if (starts_frame)
                    {
                        frame[length_++] = byte;
                    }
                    return false;
                }
                expected = BOOT_FAST_FRAME_OVERHEAD + payload;
            }
            if (expected && length_ == expected)
            {
                length_ = 0U;
                return expected == BOOT_FAST_FRAME_OVERHEAD;
            }
            return false;
        }
        frame[length_++] = byte;
        if (length_ == 3U)
        {
            expected = frame[0] == 0x55U ? byte + 5U : 14U;
        }
        if (expected && length_ == expected)
        {
            length_ = 0U;
            return true;
        }
        return false;
    }

  private:
    uint16_t length_{};
    uint32_t last_ms_{};
};

struct SerialDebug
{
    volatile uint32_t rx_bytes{}, rx_overflow{}, rx_errors{}, tx_frames{}, tx_busy{}, tx_done{};
};
extern SerialDebug serial_debug[2];
void serial_init();
void serial_process();

class Axis;

/** @brief 串口调试观测；不参与协议判断或电机控制，计数上电清零。 */
struct UartDebug
{
    enum class Result : uint8_t
    {
        None,
        BadHeader, ///< 帧头错误或少于 6 字节。
        BadLength, ///< LEN 越界或数据块不足一帧。
        WrongId,
        BadChecksum,
        Rejected,      ///< 帧校验通过，但命令参数或执行结果不接受。
        Unsupported,   ///< 未实现的 CMD。
        SyncPosition,  ///< 同步位置已提交，本来就不应答。
        Reply,         ///< 已生成运行协议应答；实际发送另看 tx_count。
        Boot,          ///< 已识别进入 Boot 的请求。
        HandBroadcast, ///< 广播左右手已保存，不发送应答，复位后切换 ID。
    };

    uint32_t rx_count;       ///< USART2 接收事件次数，包含其他 ID 的数据。
    uint32_t rx_bytes;       ///< 接收事件报告的累计字节数。
    uint32_t rx_ms;          ///< 最近接收事件时间，单位 ms。
    uint16_t rx_len;         ///< 最近接收数据块长度，最多保存 128 字节。
    uint8_t rx[128];         ///< 最近原始数据块，按十六进制观察；仅 rx_len 内有效。
    uint32_t other_id_count; ///< 非本机 ID 的运行数据块次数，不计已识别的 Boot 请求。
    uint32_t rx_busy_count;  ///< 上个快照未处理时到达的新数据块次数。
    uint32_t rx_start_fail;  ///< 接收 DMA 启动失败次数。
    uint32_t parse_count;    ///< 进入运行协议解析的次数。
    uint8_t device_id;       ///< 最近解析时的本机 ID。
    uint8_t cmd;             ///< 最近解析的运行命令码，短帧时为 0。
    Result result;           ///< 最近一次解析结果；不被其他 ID 的接收覆盖。
    uint32_t tx_count;       ///< 运行协议发送 DMA 成功启动次数，不表示已经发完。
    uint32_t tx_done;        ///< USART2 发送完成回调次数。
    uint32_t tx_busy;        ///< 运行应答因发送忙而丢弃的次数。
    uint32_t tx_fail;        ///< 运行应答 DMA 或 Boot 同步发送启动／执行失败次数。
    uint32_t tx_ms;          ///< 最近准备发送应答的时间，单位 ms。
    uint16_t tx_len;         ///< 最近准备发送的应答长度，发送失败时也保留。
    uint8_t tx[128];         ///< 最近准备发送的应答，仅 tx_len 内有效。
    uint32_t error_count;    ///< USART2 错误回调次数。
    uint32_t last_error;     ///< 最近 HAL UART 错误位，恢复前保存。
};

extern volatile UartDebug uart_debug;

class LegacyProtocol
{
  public:
    static constexpr uint16_t response_size = 128U;

    constexpr explicit LegacyProtocol(Axis &axis) : axis_(axis)
    {
    }

    /** @brief 上电协议初值；控制限制与 Axis 初始化共用同一组默认值。 */
    struct Config
    {
        uint8_t device_id;
        uint16_t baud;
        uint16_t over_temp_lim_c;
        uint16_t over_temp_restart_c;
        uint16_t curr_lim_ma;
        uint16_t oc_time_ms;
        uint16_t vel_lim_rad_s;
    };

    /** @brief 载入调用方给出的协议初值，其余镜像和反馈清零；不提交运动命令。 */
    void reset(const Config &cfg);

    /** @brief 返回当前通信 ID；Flash 左右配置改变后需复位才切换 ID。 */
    uint8_t deviceId() const;
    /**
     * @brief 处理一个完整的 55 AA 请求，返回实际应答字节数。
     * @param buffer 包含帧头、长度、ID、命令、数据和校验的接收缓冲区。
     * @param length 接收缓冲区的有效字节数。
     * @param response 调用方持有的应答缓冲区，容量至少 response_size。
     * @return 有应答时返回完整帧长；同步位置、非法请求或处理失败返回 0。
     * @note 不在这里发送串口，也不拼接跨接收事件的帧；收发由 comm.cpp 负责。
     */
    uint16_t process(const uint8_t *buffer, uint16_t length, uint8_t response[response_size]);

  private:
    static constexpr uint8_t max_data_len = 70U; ///< 解析允许的数据段上限，用于限制寄存器数量。

    /* CMD 是操作类型，ADDR 是参数地址。两者属于不同字段，数字可以相同。 */
    enum Command : uint8_t
    {
        Status = 0x30U,  ///< 查询固定状态区。
        Read = 0x31U,    ///< 读取一个或多个寄存器。
        Write = 0x32U,   ///< 写入一个或多个寄存器。
        SyncPos = 0x33U, ///< 按 ID 槽位同步位置，不应答。
    };

    /* ADDR：指定要访问的参数，枚举值就是线上传输的地址。 */
    enum Register : uint16_t
    {
        DeviceId = 0x16U,        ///< 本机 ID，只提供回读；普通写入不支持修改。
        Baud = 0x17U,            ///< 波特率枚举镜像，写入不重配 USART。
        Zero = 0x18U,            ///< 写 1 记录 RAM 机械零点并原地保持；不是清故障或电角校准。
        Dir = 0x19U,             ///< 协议位置方向，0 不反转，非 0 反转；不是急停命令。
        Hand = 0x1AU,            ///< 左右手，0 右、1 左；写 Flash，复位后生效，不是暂停命令。
        SoftwareVersion = 0x1BU, ///< 软件版本，回读 APP_SOFTWARE_VERSION，写入无动作。
        Save = 0x1CU,            ///< 兼容保存请求，仅确认，不固化机械零点或控制参数。
        StartupCount = 0x1DU,    ///< 启动次数镜像，未实现自动累计和掉电保存。
        OverTempLim = 0x1EU,     ///< 过温阈值，单位 ℃；当前没有启用温度采集保护。
        OverTempRestart = 0x1FU, ///< 回温阈值，单位 ℃；保留配置及回读。
        CurrLim = 0x20U,         ///< 电流上限，单位 mA，最大 1000，写入同步到 Axis。
        OcTime = 0x21U,          ///< 连续过流触发时间，单位 ms，写入同步到 Axis。
        VelLim = 0x22U,          ///< 电机轴速度上限，单位 rad/s，最大 1800。
        StallTime = 0x23U,       ///< 堵转时间兼容地址，只确认写入；未实现保存和执行。
        CtrlMode = 0x25U,        ///< 协议模式镜像，不能据此切换内部 Controller::Mode。
        VelTgt = 0x28U,          ///< 目标速度镜像，单位 rad/s，未接入速度控制。
        PosTgt = 0x29U,          ///< 有符号整数位置，单位 rad；写入立即提交位置控制请求。
        PosEst = 0x2AU,          ///< 实际位置，单位整数 rad，含机械偏移和协议方向换算。
        CurrMeas = 0x2BU,        ///< 实际电流镜像，单位 mA，由 |Iq| 刷新，不包含方向。
        ForceValue = 0x2CU,      ///< 力值兼容镜像；状态帧原力值槽已改为实际速度 rpm。
        ForceAdc = 0x2DU,        ///< 力 ADC 兼容镜像，无采集；点名帧固定返回 0。
        Temp = 0x2EU,            ///< 温度兼容镜像，状态帧仅返回低字节，未关联实际采样。
        FaultCode = 0x2FU, ///< 原始故障位，bit0 堵转不上报；写零停机并请求清除底层锁存故障。
        PosOffset = 0x30U,   ///< RAM 机械零点偏移，协议读写为整数 rad，断电丢失。
        VelLimAlias = 0x31U, ///< 速度上限别名；单独写入仅改协议镜像，不同步 Axis。
        PosVelLim = 0x39U,   ///< 位置速度限制别名，写入与 0x22 相同。
        PosKp = 0x40U,       ///< 位置 P，值 / 100；自动保存成功后恢复原闭环。
        VelKp = 0x41U,       ///< 速度 P，值 / 1000000；自动保存成功后恢复原闭环。
        VelKi = 0x42U,       ///< 速度 I，值 / 10000；自动保存成功后恢复原闭环。
        SaveGains = 0x43U, ///< 可选手动保存：写 1 保存全部增益，成功后恢复原闭环；读取为 0。
    };

    /** @brief 协议兼容镜像；不等于 MCU 外设寄存器，也不保证各字段均已接通控制。 */
    struct Registers
    {
        uint16_t device_id;           ///< 本次初始化确定的通信 ID，帧中只占 1 字节。
        uint16_t baud;                ///< 波特率枚举，默认 3；不跟随写入重配硬件。
        uint16_t calib_enabled;       ///< 非 0 时位置换算启用零点偏移；只有写 1 会重记零点。
        uint16_t dir_reversed;        ///< 仅对协议目标及反馈位置取反。
        uint16_t startup_count;       ///< 可读写的兼容值，不是真实启动次数统计。
        uint16_t over_temp_lim_c;     ///< 兼容过温阈值。
        uint16_t over_temp_restart_c; ///< 兼容回温阈值。
        uint16_t curr_lim_ma;         ///< 协议电流限制，转换为 A 后写入 Axis。
        uint16_t oc_time_ms;          ///< 过流持续时间。
        uint16_t vel_lim_rad_s;       ///< 多个速度限制地址共用的回读镜像。
        uint16_t ctrl_mode;           ///< 协议模式值，不等于实际运行模式。
        int16_t vel_tgt_rad_s;        ///< 未接通控制的目标速度回读值。
        int16_t pos_tgt_rad;          ///< 方向及偏移换算前的目标，记录机械零点时置 0。
        int16_t curr_meas_ma;         ///< 查询协议状态时直接读取 FOC 的 |Iq|，换算为 mA。
        uint16_t force_value;         ///< 力值寄存器镜像，不再填入点名和写确认帧。
        uint16_t force_adc;           ///< 力 ADC 镜像，未关联实际采样。
        uint16_t temp_c;              ///< 温度兼容镜像，未关联实际采样。
        uint16_t fault_code;          ///< 原始故障集合，状态帧仅发送低 8 位。
    };

    /* 写入流程与参数映射。 */
    /** @brief 已校验的写请求；data 从 CMD 开始，data_len 至少为 3。 */
    uint16_t writeRegisters(uint16_t address, const uint8_t *data, uint8_t data_len, uint8_t response[response_size]);
    /** @brief 按地址回读；未实现地址返回 0。 */
    uint16_t readRegister(uint16_t address) const;
    /** @brief 立即应用一个值；未知地址或非法值返回 false。 */
    bool writeRegister(uint16_t address, int16_t value);

    /* 运动动作，两处位置入口共用坐标转换；机械零点不等于编码器电角校准。 */
    void applyPosition(int16_t pos_tgt_rad);
    void applyZero(uint16_t enabled);

    /* 两种应答共用帧头、长度、ID 和校验组装。 */
    uint16_t statusResponse(uint8_t command, uint16_t first_word, uint8_t response[response_size]);
    uint16_t makeResponse(uint8_t command, const uint8_t *data, uint8_t data_len, uint8_t response[response_size]);

    /** @brief 限制到有符号 16 位后向零截断；单位换算由调用处完成。 */
    static int16_t toI16(float value);
    /** @brief 对指定字节求和取低 8 位；不包括帧头和校验自身。 */
    static uint8_t checksum(const uint8_t *bytes, uint16_t length);

    Axis &axis_;            ///< 协议动作作用的控制轴，不拥有其生命周期。
    Registers registers_{}; ///< 本次上电的协议镜像，不自动持久化。
};

/* USART2 后台与协议共用同一个对象；收发实现位于 comm.cpp。 */
extern LegacyProtocol legacy_protocol;
