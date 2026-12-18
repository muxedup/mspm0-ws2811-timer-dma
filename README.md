# MSPM0 WS2811 Timer + DMA Driver

A non-blocking driver for WS2811 RGB LED strings on TI MSPM0 microcontrollers. A PWM timer creates the bit waveform, and the DMA feeds it one compare value per bit from a small ring buffer. The CPU only refills the buffer in a short interrupt, so the application keeps running while a frame is sent.

Includes a demo project for the [LP-MSPM0L2228](https://www.ti.com/tool/LP-MSPM0L2228) LaunchPad.

Based loosely around [MaJerle's STM32 WS281x driver](https://github.com/MaJerle/stm32-ws2811-ws2812-ws2812b-ws281x-tim-pwm-dma-timer)

## Features
- **Non-blocking:** `ws2811_writeLEDs()` returns right away, and `ws2811_isBusy()` tells you when the LEDs have latched.
- **Any string length:** the DMA ring holds only a few LEDs (192 bytes by default). The string itself has no length limit.
- **400 kHz and 800 kHz** bus speeds, selected in `ws2811_init()`.
- **Low CPU load:** at 32 MHz the CPU is busy 11% of the time while a frame is sent at 400 kHz, and 22% at 800 kHz. The longest interrupt is 13.3 µs.
- **Underrun detection:** if a refill interrupt runs too late, the driver stops the frame cleanly, holds the line low, and reports it through `ws2811_getError()`.
- **No busy waiting:** the timer runs freely, and a frame starts on the next bit period.

## How it works
```
 timer zero event ──► event channel ──► DMA ──► timer CC0 shadow register
       ▲                                 │
       └──── PWM output on data pin      └──► half / done interrupts refill the ring
```
Each timer period is one bit. The output goes high at the start of the period and low at the compare match, so the compare value sets the high time. A compare value of 0 keeps the line low, which gives the reset pulse and the idle state.

The full description is in the [project README](mspm0_ws2811_lp_mspm0l2228/README.md).

## Repository layout
| Path | Contents |
|------|----------|
| `mspm0_ws2811_lp_mspm0l2228/ws2811.c`, `ws2811.h` | The driver |
| `mspm0_ws2811_lp_mspm0l2228/main.c` | Demo: a red, green and blue pattern rotating along 100 LEDs |
| `mspm0_ws2811_lp_mspm0l2228/*.syscfg` | SysConfig pin, clock and timer setup |
| `mspm0_ws2811_lp_mspm0l2228/README.md` | Timing, SysConfig settings, timer choice, DMA scheme and API reference |

## Requirements
| Software | Version| 
|----------|--------|
| [CCStudio for VSCode](https://marketplace.visualstudio.com/items?itemName=ti-development-tools.ccstudio) | latest |
| [SysConfig](https://www.ti.com/tool/sysconfig) | 1.29.1 |
| [MSPM0 SDK](https://www.ti.com/tool/MSPM0-SDK) | 2.12.0.08 |
| [TI ARM Clang](https://www.ti.com/tool/download/ARM-CGT-CLANG) | 5.1.0 or later | 

- LP-MSPM0L2228 LaunchPad, or another MSPM0 device with a timer that has a shadow compare register (see [Choosing a timer](mspm0_ws2811_lp_mspm0l2228/README.md#choosing-a-timer))
- A 3.3 V to 5 V level shifter for the data line.

## Usage
```c
#include "ti_msp_dl_config.h"
#include "ws2811.h"

static rgb_t leds[100];  /* must stay valid until the frame is sent */

int main(void)
{
    SYSCFG_DL_init();
    ws2811_init(WS2811_400KHz);

    leds[0] = (rgb_t){.r = 0xFF, .g = 0x00, .b = 0x00};
    ws2811_writeLEDs(leds, 100);    /* returns right away */

    while (ws2811_isBusy()) {
        /* other work */
    }
    if (ws2811_getError()) {
        ws2811_writeLEDs(leds, 100);   /* a refill ran late: send again */
    }
}
```

To add the driver to your own project, copy `ws2811.c` and `ws2811.h` and set up a `WS2811_TIMER` PWM instance in SysConfig as described in [SysConfig setup](mspm0_ws2811_lp_mspm0l2228/README.md#sysconfig-setup). The driver sets up its own DMA channel (channel 0), so don't add one in SysConfig.

