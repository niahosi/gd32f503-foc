#include "gd32f50x.h"
#include "app.h"

/* TIMER3 由板级代码独立配置，5 kHz 时基暂只执行编码器观测。 */
void TIMER3_IRQHandler(void)
{
    if (timer_interrupt_flag_get(TIMER3, TIMER_INT_FLAG_UP) != RESET)
    {
        timer_interrupt_flag_clear(TIMER3, TIMER_INT_FLAG_UP);
        app_encoder_tick();
    }
}
