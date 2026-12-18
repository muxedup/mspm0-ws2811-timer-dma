/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "ti_msp_dl_config.h"
#include "ws2811.h"

#define NUM_LEDS (100U)

#ifndef WS2811_DEMO_SPEED
#define WS2811_DEMO_SPEED WS2811_400KHz
#endif

/* Test builds (set one to 1). Both drive a marker on PA22 (BoosterPack J1_6)
 * after each frame so a logic analyzer can measure the reset time:
 *   LENGTH_TEST   : frame length cycles through 1, 2, 3, 10 and 100 LEDs.
 *                   Marker pulse is 10 us.
 *   UNDERRUN_TEST : interrupts are blocked for 400 us during each frame to
 *                   force a late refill. Marker pulse is 30 us when
 *                   ws2811_getError() reports it, 10 us otherwise. */
#ifndef LENGTH_TEST
#define LENGTH_TEST 0
#endif
#ifndef UNDERRUN_TEST
#define UNDERRUN_TEST 0
#endif
#define USE_MARKER (LENGTH_TEST || UNDERRUN_TEST)

#if USE_MARKER
#define MARKER_PORT   (GPIOA)
#define MARKER_PIN    (DL_GPIO_PIN_22)
#define MARKER_IOMUX  (IOMUX_PINCM57)

static void markerPulse(uint32_t us)
{
    DL_GPIO_setPins(MARKER_PORT, MARKER_PIN);
    delay_cycles((CPUCLK_FREQ / 1000000U) * us);
    DL_GPIO_clearPins(MARKER_PORT, MARKER_PIN);
}
#endif

int main(void)
{
    static const rgb_t palette[] = {
        {.r = 0xF0, .g = 0x00, .b = 0x00},
        {.r = 0x00, .g = 0xF0, .b = 0x00},
        {.r = 0x00, .g = 0x00, .b = 0xF0},
    };
    /* static: the driver reads it while the frame is being sent */
    static rgb_t leds[NUM_LEDS];
    uint32_t offset = 0;
#if LENGTH_TEST
    static const uint32_t lengths[] = {1U, 2U, 3U, 10U, 100U};
    uint32_t lenIdx = 0;
#endif

    SYSCFG_DL_init();
    ws2811_init(WS2811_DEMO_SPEED);

#if USE_MARKER
    DL_GPIO_initDigitalOutput(MARKER_IOMUX);
    DL_GPIO_clearPins(MARKER_PORT, MARKER_PIN);
    DL_GPIO_enableOutput(MARKER_PORT, MARKER_PIN);
#endif

    /* Demo: a red / green / blue pattern that rotates along the string
     * every 250 ms. */
    while (1) {
        uint32_t n = NUM_LEDS;
#if LENGTH_TEST
        n = lengths[lenIdx];
        lenIdx = (lenIdx + 1U) % (sizeof(lengths) / sizeof(lengths[0]));
#endif
        for (uint32_t i = 0; i < n; i++) {
            leds[i] = palette[(i + offset) % 3U];
        }

        /* Non-blocking: other work could run while the frame is sent */
        while (!ws2811_writeLEDs(leds, n)) {
        }
#if UNDERRUN_TEST
        delay_cycles(CPUCLK_FREQ / 10000U); /* let ~40 bits go out first */
        __disable_irq();
        delay_cycles((CPUCLK_FREQ / 10000U) * 4U); /* 400 us */
        __enable_irq();
#endif
        while (ws2811_isBusy()) {
        }

#if LENGTH_TEST
        markerPulse(10U);
#elif UNDERRUN_TEST
        markerPulse(ws2811_getError() ? 30U : 10U);
#endif

        offset++;
#if USE_MARKER
        delay_cycles(CPUCLK_FREQ / 100U); /* 10 ms */
#else
        delay_cycles(CPUCLK_FREQ / 4U); /* 250 ms */
#endif
    }
}
