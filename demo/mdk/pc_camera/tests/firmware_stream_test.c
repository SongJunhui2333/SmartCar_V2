#include "camera_stream.h"
#include "zf_common_headfile.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t rx[256], wire[50000];
static uint32_t rx_size, wire_size, enabled, ready = 1;
static uint32_t clock_us;
uint32_t timer_get(int timer) { assert(timer == GPT_TIM_1); return clock_us; }
uint32_t interrupt_global_disable(void) { return 0; }
void interrupt_global_enable(uint32_t state) { (void)state; }
void interrupt_set_priority(int irq, uint8_t priority)
{ assert(irq == LPUART1_IRQn && priority == 1); }
uint32_t NVIC_GetPriority(int irq) { assert(irq == PIT_IRQn); return 0; }
void uart_tx_interrupt(int uart, uint32_t value) { assert(uart == UART_1); enabled = value; }
uint32_t debug_read_ring_buffer(uint8_t *out, uint32_t size)
{
    uint32_t n = rx_size < size ? rx_size : size;
    memcpy(out, rx, n); memmove(rx, rx + n, rx_size - n); rx_size -= n; return n;
}
uint32_t LPUART_GetStatusFlags(void *uart) { assert(uart == LPUART1); return ready; }
void LPUART_WriteByte(void *uart, uint8_t value)
{ assert(uart == LPUART1 && wire_size < sizeof(wire)); wire[wire_size++] = value; }
static void command(const char *text, uint32_t now)
{
    assert(strlen(text) <= sizeof(rx));
    memcpy(rx, text, strlen(text)); rx_size = (uint32_t)strlen(text);
    while (rx_size) CameraStream_Poll(now);
}
static void drain(uint32_t target, uint32_t start_us)
{
    uint32_t count = 0;
    clock_us = start_us;
    while (wire_size < target)
    {
        uint32_t before = wire_size;
        if (enabled) CameraStream_TxIRQ();
        else
        {
            /* Every completed chunk pauses until the main loop grants more. */
            CameraStream_TxIRQ();
            assert(wire_size == before);
            CameraStream_Poll(clock_us + 9999u);
            assert(!enabled);
            clock_us += 10000u;
            CameraStream_Poll(clock_us);
            assert(enabled);
        }
        assert(wire_size - before <= 8);
        assert(++count < 10000);
    }
    assert(!enabled);
}
int main(int argc, char **argv)
{
    uint8_t pixels[188 * 120], changed[188 * 120];
    uint32_t now = 0xffff0000u, previous;
    FILE *out;
    assert(argc == 2);
    for (uint32_t i = 0; i < sizeof(pixels); ++i) pixels[i] = (uint8_t)(i * 37u + i / 19u);
    memset(changed, 7, sizeof(changed));
    CameraStream_Init();
    CameraStream_Submit(pixels, 188, 120, 1, now); assert(!enabled);
    command("CAM START\n", now);
    CameraStream_Submit(pixels, 188, 120, 1, now); assert(!enabled);
    CameraStream_Submit(pixels, 188, 120, 2, now); assert(enabled);
    drain(2852, now); assert(wire_size == 2852 && wire[9] == CAMERA_STREAM_MONO1);
    wire_size = 0;
    CameraStream_Init();
    command("CAM MODE=GRAY\n", now);
    command("CAM FPS=0\nCAM FPS=999\nCAM START\n", now);
    CameraStream_Submit(pixels, 188, 120, 1, now); assert(enabled);
    ready = 0; CameraStream_TxIRQ(); assert(wire_size == 0); ready = 1;
    CameraStream_TxIRQ(); assert(wire_size == 8);
    /* In-flight buffer must remain immutable even if another image arrives. */
    CameraStream_Submit(changed, 188, 120, 1, now + 1000000u);
    drain(22592, now); assert(wire_size == 22592);
    CameraStream_Submit(changed, 188, 120, 1, now + 1000000u); assert(!enabled);
    command("CAM ACK=0\n", now); /* Stale ACK cannot release the current frame. */
    CameraStream_Submit(changed, 188, 120, 1, now + 1000000u); assert(!enabled);
    command("CAM ACK=1\n", now);
    CameraStream_Submit(changed, 188, 120, 1, now + 499999u); assert(!enabled);
    CameraStream_Submit(changed, 188, 120, 1, now + 500000u); drain(45184, now + 500000u);
    assert(wire_size == 45184);
    command("CAM ACK=2\nCAM MODE=BINARY\n", now + 600000u);
    for (uint32_t i = 0; i < 39; ++i) pixels[i] = i % 3 == 0 ? 255 : 0;
    CameraStream_Submit(pixels, 13, 3, 1, now + 1000000u); assert(!enabled);
    CameraStream_Submit(pixels, 13, 3, 2, now + 1000000u); drain(45221, now + 1000000u);
    assert(wire_size == 45221);
    previous = wire_size;
    command("CAM STOP\nCAM ACK=3\n", now + 1500000u);
    CameraStream_Submit(pixels, 13, 3, 2, now + 2000000u); assert(!enabled);
    command("CAM START\n", now + 2100000u);
    CameraStream_Submit(pixels, 13, 3, 2, now + 2100000u); drain(previous + 37u, now + 2100000u);
    assert(wire_size == previous + 37u);
    /* No ACK: retry a fresh image only after timeout, across clock wrap. */
    previous = clock_us;
    CameraStream_Poll(previous + 4999999u);
    CameraStream_Submit(pixels, 13, 3, 2, previous + 4999999u); assert(!enabled);
    CameraStream_Poll(previous + 5000000u);
    CameraStream_Submit(pixels, 13, 3, 2, previous + 5000000u);
    drain(45295, previous + 5000000u);
    out = fopen(argv[1], "wb"); assert(out);
    assert(fwrite(wire, 1, wire_size, out) == wire_size); fclose(out);
    puts("PASS: bounded TX IRQ, immutable snapshot, ACK/backpressure, modes, stop, FPS, timeout and clock wrap.");
    return 0;
}
