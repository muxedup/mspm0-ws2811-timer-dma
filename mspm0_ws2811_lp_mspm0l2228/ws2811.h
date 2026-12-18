/*
 * ws2811.h - Timer + DMA based WS2811 RGB LED driver for MSPM0
 *
 * See README.md for a description of the timer / DMA scheme.
 */
#ifndef WS2811_H_
#define WS2811_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define WS2811_BITS_PER_LED     (24U)

/* The DMA streams bits from a small ring buffer split into two halves. While
 * the DMA sends one half, an interrupt encodes the next LEDs into the other.
 * Each half holds WS2811_LEDS_PER_HALF_BUF LEDs; there is no limit on the
 * length of the string.
 *
 * Larger halves mean fewer interrupts and more time to refill each half
 * (WS2811_LEDS_PER_HALF_BUF x 60 us at 400 kHz, x 30 us at 800 kHz), at a cost
 * of 2 x WS2811_SIZE_DMA_BUF bytes of RAM. */
#ifndef WS2811_LEDS_PER_HALF_BUF
#define WS2811_LEDS_PER_HALF_BUF (2U)
#endif

/* Number of entries (bit periods) in the DMA ring buffer */
#define WS2811_SIZE_DMA_BUF \
    (2U * WS2811_LEDS_PER_HALF_BUF * WS2811_BITS_PER_LED)

typedef enum {
    WS2811_400KHz = 0, /* WS2811 SET pin tied to VDD (low-speed mode)  */
    WS2811_800KHz = 1, /* WS2811 SET pin left open (high-speed mode)    */
} ws2811Speed_t;

typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} rgb_t;

/* Initialize the timer and DMA for the requested bus speed. The timer then
 * runs continuously, with the output low between frames.
 * SYSCFG_DL_init() must be called first. */
void ws2811_init(ws2811Speed_t busSpeed);

/* Write one color to the first LED in the string. Non-blocking.
 * Returns false (and does nothing) if a previous write is still in progress. */
bool ws2811_writeLED(uint8_t R, uint8_t G, uint8_t B);

/* Write colors[0..nLEDs-1] to the string. Non-blocking.
 * Returns false (and does nothing) if a previous write is still in progress,
 * or if nLEDs is 0.
 *
 * The driver reads colors[] while the frame is being sent, so the array must
 * stay valid and unchanged until ws2811_isBusy() returns false. */
bool ws2811_writeLEDs(const rgb_t *colors, size_t nLEDs);

/* Send only a reset (>= 50 us low) pulse. Non-blocking.
 * Returns false if a previous write is still in progress. */
bool ws2811_resetLED(void);

/* True while a frame (data + trailing reset pulse) is being sent. The LEDs
 * latch their new colors when this goes back to false. */
bool ws2811_isBusy(void);

/* True if the last frame was cut short because a buffer refill ran late
 * (the DMA interrupt was blocked for longer than half a buffer). Some LEDs
 * may show wrong colors; write the frame again. Cleared when the next
 * frame starts. */
bool ws2811_getError(void);

#endif /* WS2811_H_ */
