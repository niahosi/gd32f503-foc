#include "board.h"
#include "serial_transport.hpp"
#include "serial_config.hpp"
#include <cstring>

SerialDebug serial_debug[2];
namespace
{
constexpr uint32_t peripherals[2] = {USART1, USART2};
struct Port
{
    uint8_t rx[1024]{}, tx[128]{};
    volatile uint16_t head{}, tail{}, sent{}, length{};
    volatile bool busy{};
};
Port ports[2];
void transmitGate(unsigned port, bool active)
{
    /* PA2 为共享调试总线；两路都仅在发送期间推挽，空闲开漏释放并由上拉维持高。 */
    gpio_output_options_set(port == 0U ? GPIOA : GPIOB, active ? GPIO_OTYPE_PP : GPIO_OTYPE_OD,
                            GPIO_OSPEED_LEVEL3, port == 0U ? GPIO_PIN_2 : GPIO_PIN_10);
}
void irq(unsigned n)
{
    auto &p = ports[n];
    const uint32_t uart = peripherals[n];
    const uint32_t flags = USART_STAT0(uart);
    if (flags & (USART_STAT0_ORERR | USART_STAT0_FERR | USART_STAT0_NERR))
    {
        ++serial_debug[n].rx_errors;
        (void)USART_DATA(uart);
        USART_STAT0(uart) = ~(USART_STAT0_ORERR | USART_STAT0_FERR | USART_STAT0_NERR);
    }
    else if (flags & USART_STAT0_RBNE)
    {
        const uint8_t value = USART_DATA(uart);
        const uint16_t next = (p.head + 1U) & 1023U;
        if (next != p.tail)
        {
            p.rx[p.head] = value;
            __DMB();
            p.head = next;
        }
        else
        {
            ++serial_debug[n].rx_overflow;
        }
        ++serial_debug[n].rx_bytes;
    }
    if ((USART_CTL0(uart) & USART_CTL0_TBEIE) && (flags & USART_STAT0_TBE))
    {
        if (p.sent < p.length)
        {
            USART_DATA(uart) = p.tx[p.sent++];
        }
        else
        {
            usart_interrupt_disable(uart, USART_INT_TBE);
            usart_interrupt_enable(uart, USART_INT_TC);
        }
    }
    if ((USART_CTL0(uart) & USART_CTL0_TCIE) && (USART_STAT0(uart) & USART_STAT0_TC))
    {
        usart_interrupt_disable(uart, USART_INT_TC);
        transmitGate(n, false);
        p.busy = false;
        ++serial_debug[n].tx_done;
    }
}
} // namespace
extern "C" void USART1_IRQHandler()
{
    irq(0);
}
extern "C" void USART2_IRQHandler()
{
    irq(1);
}
extern "C" void serial_port_init()
{
    transmitGate(0, false);
    transmitGate(1, false);
    for (unsigned n = 0; n < 2; ++n)
    {
        if (serial_config::receiveEnabled(n))
        {
            usart_receive_config(peripherals[n], USART_RECEIVE_ENABLE);
            usart_interrupt_enable(peripherals[n], USART_INT_RBNE);
            usart_interrupt_enable(peripherals[n], USART_INT_ERR);
        }
        else
        {
            /* 硬件停止接收，不让 G474 数据产生接收中断或进入队列。 */
            usart_interrupt_disable(peripherals[n], USART_INT_RBNE);
            usart_interrupt_disable(peripherals[n], USART_INT_ERR);
            usart_receive_config(peripherals[n], USART_RECEIVE_DISABLE);
        }
    }
    nvic_irq_enable(USART1_IRQn, 3U, 0U);
    nvic_irq_enable(USART2_IRQn, 3U, 0U);
}
extern "C" bool serial_port_read(unsigned n, uint8_t *byte)
{
    if (!serial_config::receiveEnabled(n))
    {
        return false;
    }
    auto &p = ports[n];
    if (p.tail == p.head)
    {
        return false;
    }
    *byte = p.rx[p.tail];
    __DMB();
    p.tail = (p.tail + 1U) & 1023U;
    return true;
}
extern "C" bool serial_port_busy(unsigned n)
{
    return ports[n].busy;
}
extern "C" bool serial_port_send(unsigned n, const uint8_t *data, uint16_t length)
{
    auto &p = ports[n];
    if (length == 0 || length > 128U || p.busy)
    {
        ++serial_debug[n].tx_busy;
        return false;
    }
    std::memcpy(p.tx, data, length);
    p.sent = 0;
    p.length = length;
    p.busy = true;
    transmitGate(n, true);
    usart_flag_clear(peripherals[n], USART_FLAG_TC);
    usart_interrupt_enable(peripherals[n], USART_INT_TBE);
    ++serial_debug[n].tx_frames;
    return true;
}
