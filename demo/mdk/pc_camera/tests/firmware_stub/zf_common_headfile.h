#ifndef CAMERA_TEST_STUB
#define CAMERA_TEST_STUB
#include <stdint.h>
#define MT9V03X_W 188
#define MT9V03X_H 120
#define UART_1 1
#define DEBUG_UART_INDEX UART_1
#define PIT_IRQn 10
#define LPUART1_IRQn 20
#define LPUART1 ((void *)1)
#define GPT_TIM_1 1
#define kLPUART_TxDataRegEmptyFlag 1u
#define __DMB() ((void)0)
uint32_t interrupt_global_disable(void);
void interrupt_global_enable(uint32_t state);
void interrupt_set_priority(int irq, uint8_t priority);
uint32_t NVIC_GetPriority(int irq);
void uart_tx_interrupt(int uart, uint32_t enabled);
uint32_t debug_read_ring_buffer(uint8_t *out, uint32_t size);
uint32_t LPUART_GetStatusFlags(void *uart);
void LPUART_WriteByte(void *uart, uint8_t byte);
uint32_t timer_get(int timer);
#endif
