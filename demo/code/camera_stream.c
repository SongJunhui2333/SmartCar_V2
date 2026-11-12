#include "camera_stream.h"
#include "zf_common_headfile.h"
#include <stdlib.h>
#include <string.h>

#if CAMERA_STREAM_ENABLE
#define HEADER_SIZE 32u
#define MAX_PIXELS (MT9V03X_W * MT9V03X_H)
#define ACK_TIMEOUT_US 5000000u
/* Limit bursts into HC-05 when RTS/CTS are not wired. */
#define TX_CHUNK_BYTES 64u
#define TX_CHUNK_INTERVAL_US 10000u

static uint8_t packet[HEADER_SIZE + MAX_PIXELS];
static volatile uint32_t tx_position, tx_length, tx_chunk_end, tx_finished_us;
static volatile uint8_t tx_busy, tx_chunk_active;
static uint32_t tx_last_chunk_us;
static uint8_t initialized, streaming, awaiting_ack, captured;
static uint8_t requested_format = CAMERA_STREAM_MONO1;
static uint32_t sequence, last_capture_us, period_us = 500000u;
static char command[48];
static uint8_t command_length, discard_command;

static uint32_t crc32_bytes(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xffffffffu;
    while (length--)
    {
        crc ^= *data++;
        for (uint8_t bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
    }
    return crc ^ 0xffffffffu;
}

static void put16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8);
}

static void put32(uint8_t *out, uint32_t value)
{
    for (uint8_t i = 0; i < 4; ++i) out[i] = (uint8_t)(value >> (8u * i));
}

static void parse_command(void)
{
    char *end;
    unsigned long value;
    if (!strcmp(command, "CAM START"))
    {
        streaming = 1;
        awaiting_ack = captured = 0;
    }
    else if (!strcmp(command, "CAM STOP")) streaming = 0;
    else if (!strcmp(command, "CAM MODE=GRAY")) requested_format = CAMERA_STREAM_GRAY8;
    else if (!strcmp(command, "CAM MODE=BINARY")) requested_format = CAMERA_STREAM_MONO1;
    else if (!strncmp(command, "CAM FPS=", 8))
    {
        value = strtoul(command + 8, &end, 10);
        if (end != command + 8 && !*end && value >= 1 && value <= 10)
            period_us = 1000000u / (uint32_t)value;
    }
    else if (!strncmp(command, "CAM ACK=", 8))
    {
        value = strtoul(command + 8, &end, 10);
        if (end != command + 8 && !*end && (uint32_t)value == sequence)
            awaiting_ack = 0;
    }
}

void CameraStream_Init(void)
{
    if (DEBUG_UART_INDEX != UART_1) return;
    uart_tx_interrupt(UART_1, 0);
    tx_position = tx_length = tx_chunk_end = tx_finished_us = 0;
    tx_last_chunk_us = 0;
    tx_chunk_active = 0;
    tx_busy = streaming = awaiting_ack = captured = 0;
    sequence = last_capture_us = 0;
    requested_format = CAMERA_STREAM_MONO1;
    period_us = 500000u;
    command_length = discard_command = 0;
    /* Keep UART work below the existing PIT priority without changing PIT. */
    uint32_t priority = NVIC_GetPriority(PIT_IRQn);
    interrupt_set_priority(LPUART1_IRQn, (uint8_t)(priority < 15u ? priority + 1u : 15u));
    initialized = 1;
}

void CameraStream_Poll(uint32_t now_us)
{
    uint8_t received[128];
    uint32_t length, irq_state;
    if (!initialized) return;
    irq_state = interrupt_global_disable();
    length = debug_read_ring_buffer(received, sizeof(received));
    interrupt_global_enable(irq_state);
    for (uint32_t i = 0; i < length; ++i)
    {
        uint8_t byte = received[i];
        if (byte == '\n' || byte == '\r')
        {
            if (!discard_command && command_length)
            {
                command[command_length] = 0;
                parse_command();
            }
            command_length = discard_command = 0;
        }
        else if (!discard_command)
        {
            if (byte < 32u || byte > 126u || command_length >= sizeof(command) - 1u)
                discard_command = 1;
            else command[command_length++] = (char)byte;
        }
    }
    if (tx_busy && !tx_chunk_active &&
        (uint32_t)(now_us - tx_last_chunk_us) >= TX_CHUNK_INTERVAL_US)
    {
        irq_state = interrupt_global_disable();
        uint32_t remaining = tx_length - tx_position;
        tx_chunk_end = tx_position + (remaining < TX_CHUNK_BYTES ? remaining : TX_CHUNK_BYTES);
        tx_last_chunk_us = now_us;
        __DMB();
        tx_chunk_active = 1;
        uart_tx_interrupt(UART_1, 1);
        interrupt_global_enable(irq_state);
    }
    /* now_us may predate a TX IRQ that completed during this poll. */
    uint32_t ack_elapsed_us = (uint32_t)(now_us - tx_finished_us);
    if (awaiting_ack && !tx_busy && ack_elapsed_us < 0x80000000u &&
        ack_elapsed_us >= ACK_TIMEOUT_US)
        awaiting_ack = 0; /* Timeout starts after the final paced chunk is queued. */
}

void CameraStream_Submit(const uint8_t *pixels, uint16_t width, uint16_t height,
                         uint8_t format, uint32_t now_us)
{
    uint32_t count = (uint32_t)width * height, length, irq_state;
    if (!initialized || !streaming || tx_busy || awaiting_ack || !pixels ||
        !width || !height || width > MT9V03X_W || height > MT9V03X_H ||
        count > MAX_PIXELS || format != requested_format ||
        (captured && (uint32_t)(now_us - last_capture_us) < period_us)) return;
    if (format == CAMERA_STREAM_GRAY8)
    {
        length = count;
        memcpy(packet + HEADER_SIZE, pixels, count);
    }
    else if (format == CAMERA_STREAM_MONO1)
    {
        length = (count + 7u) / 8u;
        memset(packet + HEADER_SIZE, 0, length);
        for (uint32_t i = 0; i < count; ++i)
            if (pixels[i]) packet[HEADER_SIZE + i / 8u] |= (uint8_t)(0x80u >> (i % 8u));
    }
    else return;
    memcpy(packet, "SCAMIMG1", 8);
    packet[8] = 1;
    packet[9] = format;
    put16(packet + 10, HEADER_SIZE);
    put16(packet + 12, width);
    put16(packet + 14, height);
    ++sequence;
    put32(packet + 16, sequence);
    put32(packet + 20, length);
    put32(packet + 24, crc32_bytes(packet + HEADER_SIZE, length));
    put32(packet + 28, crc32_bytes(packet, 28));
    last_capture_us = now_us;
    captured = awaiting_ack = 1;
    irq_state = interrupt_global_disable();
    tx_position = 0;
    tx_length = HEADER_SIZE + length;
    tx_chunk_end = tx_length < TX_CHUNK_BYTES ? tx_length : TX_CHUNK_BYTES;
    tx_last_chunk_us = now_us;
    tx_chunk_active = 1;
    __DMB(); /* Publish the complete immutable packet before enabling its IRQ. */
    tx_busy = 1;
    uart_tx_interrupt(UART_1, 1);
    interrupt_global_enable(irq_state);
}

void CameraStream_TxIRQ(void)
{
    uint8_t budget = 8;
    if (!tx_busy || !tx_chunk_active) return;
    while (budget-- && tx_position < tx_chunk_end &&
           (LPUART_GetStatusFlags(LPUART1) & kLPUART_TxDataRegEmptyFlag))
    {
        LPUART_WriteByte(LPUART1, packet[tx_position++]);
    }
    if (tx_position == tx_chunk_end)
    {
        uart_tx_interrupt(UART_1, 0);
        if (tx_position == tx_length)
        {
            tx_finished_us = timer_get(GPT_TIM_1);
            __DMB();
            tx_busy = 0;
        }
        __DMB();
        tx_chunk_active = 0;
    }
}
#else
void CameraStream_Init(void) {}
void CameraStream_Poll(uint32_t now_us) { (void)now_us; }
void CameraStream_Submit(const uint8_t *p, uint16_t w, uint16_t h, uint8_t f, uint32_t t)
{ (void)p; (void)w; (void)h; (void)f; (void)t; }
void CameraStream_TxIRQ(void) {}
#endif
