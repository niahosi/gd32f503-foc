#include "boot_flash.h"
#include "boot_memory_map.h"
#include "boot_protocol.h"
#include "device_config.h"
#include "gd32f50x.h"
#include "gd32f50x_init.h"

static volatile uint32_t uptime;
void SysTick_Handler(void)
{
    ++uptime;
}
static void safe_gpio(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_GPIOE);
    gpio_bit_reset(GPIOE, GPIO_PIN_0);
    gpio_mode_set(GPIOE, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_0);
    gpio_bit_reset(GPIOB, GPIO_PIN_14);
    gpio_mode_set(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_14);
    gpio_bit_reset(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10);
    gpio_mode_set(GPIOA, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10);
    gpio_bit_reset(RUNLED_B8_GPIO_PORT, RUNLED_B8_PIN);
    gpio_mode_set(RUNLED_B8_GPIO_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, RUNLED_B8_PIN);
    gpio_output_options_set(RUNLED_B8_GPIO_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL1, RUNLED_B8_PIN);
}
__attribute__((naked, noreturn)) static void jump(uint32_t stack __attribute__((unused)),
                                                  uint32_t reset __attribute__((unused)))
{
    __asm volatile("msr msp,r0\nmovs r2,#0\nmsr control,r2\nisb\ncpsie i\nbx r1");
}
static void run_application(void)
{
    if (!boot_flash_application_valid())
    {
        return;
    }
    const uint32_t stack = *(const uint32_t *)FLASH_APP_ADDR;
    const uint32_t reset = *(const uint32_t *)(FLASH_APP_ADDR + 4U);
    __disable_irq();
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL = 0;
    for (unsigned i = 0; i < 16; ++i)
    {
        NVIC->ICER[i] = 0xFFFFFFFFU;
        NVIC->ICPR[i] = 0xFFFFFFFFU;
    }
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    SCB->VTOR = FLASH_APP_ADDR;
    __set_BASEPRI(0);
    __set_FAULTMASK(0);
    __DSB();
    __ISB();
    jump(stack, reset);
}
/** @brief 等待串口发完应答，随后释放开漏总线。 */
static bool send_response(uint32_t usart, const uint8_t *response, uint16_t length)
{
    const uint32_t gpio = usart == USART1 ? DEBUG_TX_A2_GPIO_PORT : HOST_TX_B10_GPIO_PORT;
    const uint32_t pin = usart == USART1 ? DEBUG_TX_A2_PIN : HOST_TX_B10_PIN;
    gpio_output_options_set(gpio, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL3, pin);
    const uint32_t start = uptime;
    for (unsigned i = 0; i < length; ++i)
    {
        while (usart_flag_get(usart, USART_FLAG_TBE) == RESET)
        {
            if (uptime - start > 20U)
            {
                goto failed;
            }
        }
        usart_data_transmit(usart, response[i]);
    }
    while (usart_flag_get(usart, USART_FLAG_TC) == RESET)
    {
        if (uptime - start > 20U)
        {
            goto failed;
        }
    }
    gpio_output_options_set(gpio, GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, pin);
    return true;
failed:
    gpio_output_options_set(gpio, GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, pin);
    return false;
}

/** @brief 轮询串口，跳过带接收错误标志的字节。 */
static bool receive_byte(uint32_t usart, uint8_t *byte)
{
    const uint32_t flags = USART_STAT0(usart);
    const uint32_t errors = USART_STAT0_ORERR | USART_STAT0_FERR | USART_STAT0_NERR;
    if (flags & errors)
    {
        (void)USART_DATA(usart);
        USART_STAT0(usart) = ~errors;
        return false;
    }
    if (!(flags & USART_STAT0_RBNE))
    {
        return false;
    }
    *byte = (uint8_t)usart_data_receive(usart);
    return true;
}

int main(void)
{
    safe_gpio();
    /* 首次烧录落盘身份；失败时停留 Boot，禁止以未保存的地址进入应用。 */
    const bool identity_ready = dev_cfg_initialize();
    volatile uint32_t *request = (volatile uint32_t *)BOOT_REQUEST_ADDR;
    const bool stay = *request == BOOT_REQUEST_MAGIC;
    *request = 0U;
    /* 暂存元数据有效时优先恢复安装，不能仅凭已写入的前两个向量判断半写应用合法。 */
    if (!stay && identity_ready)
    {
        if (boot_flash_image_valid())
        {
            if (boot_flash_install_image() && boot_flash_discard_image())
            {
                run_application();
            }
        }
        else
        {
            run_application();
        }
    }
    nvic_priority_group_set(NVIC_PRIGROUP_PRE4_SUB0);
    msd_clock_init();
    (void)SysTick_Config(SystemCoreClock / 1000U);
    safe_gpio();
    msd_usart1_init();
    msd_usart2_init();
    boot_protocol_init(device_id_read());
    uint8_t byte, frame[BOOT_AAC_FRAME_SIZE], response[BOOT_FAST_MAX_RESPONSE];
    uint32_t last_activity = uptime;
    uint32_t last_led = last_activity;
    bool led_on = true;
    for (;;)
    {
        if (receive_byte(USART2, &byte) && boot_protocol_push_byte(byte, uptime, frame))
        {
            const boot_protocol_result_t result = boot_protocol_process(frame, response);
            bool installed = false;
            if (result == BOOT_PROTOCOL_INSTALL_AND_RUN)
            {
                installed = boot_flash_install_image() && boot_flash_discard_image();
                if (!installed)
                {
                    boot_protocol_set_response_value(response, 8U);
                }
            }
            if (result != BOOT_PROTOCOL_NO_RESPONSE)
            {
                (void)send_response(USART2, response, BOOT_AAC_FRAME_SIZE);
            }
            if (installed)
            {
                NVIC_SystemReset();
            }
            last_activity = uptime;
        }
        if (receive_byte(USART1, &byte))
        {
            uint16_t length;
            const boot_protocol_result_t result = boot_fast_push_byte(byte, uptime, response, &length);
            if (result != BOOT_PROTOCOL_NO_RESPONSE)
            {
                if (send_response(USART1, response, length) && result == BOOT_PROTOCOL_RESET)
                {
                    NVIC_SystemReset();
                }
                last_activity = uptime;
            }
        }
        const uint32_t now = uptime;
        if (now - last_led >= 100U)
        {
            last_led = now;
            led_on = !led_on;
            gpio_bit_write(RUNLED_B8_GPIO_PORT, RUNLED_B8_PIN, led_on ? RESET : SET);
        }
        if (now - last_activity > 20000U && boot_protocol_is_idle())
        {
            last_activity = now;
            /** @note 中断安装的应用也可能有合法向量，须先恢复暂存镜像。 */
            if (identity_ready && boot_flash_application_valid() &&
                (!boot_flash_image_valid() || (boot_flash_install_image() && boot_flash_discard_image())))
            {
                run_application();
            }
        }
    }
}
