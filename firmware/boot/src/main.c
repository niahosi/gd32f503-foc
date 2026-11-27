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
static bool send_response(const uint8_t *response)
{
    gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL3, GPIO_PIN_10);
    const uint32_t start = uptime;
    for (unsigned i = 0; i < BOOT_AAC_FRAME_SIZE; ++i)
    {
        while (usart_flag_get(USART2, USART_FLAG_TBE) == RESET)
        {
            if (uptime - start > 20U)
            {
                goto failed;
            }
        }
        usart_data_transmit(USART2, response[i]);
    }
    while (usart_flag_get(USART2, USART_FLAG_TC) == RESET)
    {
        if (uptime - start > 20U)
        {
            goto failed;
        }
    }
    gpio_output_options_set(GPIOB, GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, GPIO_PIN_10);
    return true;
failed:
    gpio_output_options_set(GPIOB, GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, GPIO_PIN_10);
    return false;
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
    safe_gpio();
    msd_usart2_init();
    gpio_output_options_set(GPIOB, GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, GPIO_PIN_10);
    boot_protocol_init(device_id_read());
    uint8_t frame[14], response[14];
    for (;;)
    {
        const uint32_t flags = USART_STAT0(USART2);
        if (flags & (USART_STAT0_ORERR | USART_STAT0_FERR | USART_STAT0_NERR))
        {
            (void)USART_DATA(USART2);
            USART_STAT0(USART2) = ~(USART_STAT0_ORERR | USART_STAT0_FERR | USART_STAT0_NERR);
            continue;
        }
        if (!(flags & USART_STAT0_RBNE))
        {
            continue;
        }
        if (!boot_protocol_push_byte((uint8_t)usart_data_receive(USART2), frame))
        {
            continue;
        }
        const boot_protocol_result_t result = boot_protocol_process(frame, response);
        if (result == BOOT_PROTOCOL_NO_RESPONSE)
        {
            continue;
        }
        bool installed = false;
        if (result == BOOT_PROTOCOL_INSTALL_AND_RUN)
        {
            installed = boot_flash_install_image() && boot_flash_discard_image();
            if (!installed)
            {
                boot_protocol_set_response_value(response, 8U);
            }
        }
        if (send_response(response) && installed)
        {
            NVIC_SystemReset();
        }
    }
}
