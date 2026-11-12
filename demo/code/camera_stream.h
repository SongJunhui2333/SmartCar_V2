#ifndef CAMERA_STREAM_H
#define CAMERA_STREAM_H

#include <stdint.h>

/* UART1/B12/B13 is shared with debug. Keep VOFA/text telemetry disabled. */
#define CAMERA_STREAM_ENABLE 1
#define CAMERA_STREAM_GRAY8  1u
#define CAMERA_STREAM_MONO1  2u

/* Call after debug_init and GPT1 microsecond timer initialization. */
void CameraStream_Init(void);
/* Main loop: consume CAM commands from the existing debug RX ring. */
void CameraStream_Poll(uint32_t now_us);
/* Source is unpacked row-major pixels; format=2 expects 0/255 binary pixels.
 * The function copies only when a new frame can be accepted; it never waits. */
void CameraStream_Submit(const uint8_t *pixels, uint16_t width, uint16_t height,
                         uint8_t format, uint32_t now_us);
/* UART1 ISR only: bounded FIFO writes, no image processing or waits. */
void CameraStream_TxIRQ(void);

#endif
