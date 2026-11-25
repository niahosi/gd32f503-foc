#ifndef SEGGER_RTT_CONF_H
#define SEGGER_RTT_CONF_H
/* RTT 只在主循环读写，中断仅向独立快照队列提交，禁止阻塞控制周期。 */
#define SEGGER_RTT_MAX_NUM_UP_BUFFERS 2
#define SEGGER_RTT_MAX_NUM_DOWN_BUFFERS 2
#define BUFFER_SIZE_UP 128
#define BUFFER_SIZE_DOWN 16
#define RTT_USE_ASM 0
#define SEGGER_RTT_MODE_DEFAULT 0
#endif
