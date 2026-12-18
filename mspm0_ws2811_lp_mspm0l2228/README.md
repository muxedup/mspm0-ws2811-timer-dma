# MSPM0 WS2811 Driver
Timer-based implementation of a WS2811 RGB LED driver for the MSPM0 family.

## Timer configuration
Either a TIMA or a TIMG instance can be used for the waveform generation, but the timer needs a shadow compare register (see [SysConfig setup](#sysconfig-setup)). It is assumed that the timer is dedicated to the LED string. Spare channels can be used for other tasks, but the timer period, clock division, etc. need to stay the same for the driver to meet its timings. The driver uses channel 0 only, so its output (`CCP0`) must be available on a pin.
The selected timer is configured in SysConfig as `WS2811_TIMER`, and is configured in up-counting mode. Timer output goes high on the zero event (start of each bit period) and low on the compare-up match, so the CC value is the high time in timer ticks.
Overall bus frequency is 400 kHz with a bit timing as follows:

| Bit Value | T_high | T_low |
|-----------|--------|-------|
| `0` | 0.5 µs | 2.0 µs |
| `1` | 1.2 µs | 1.3 µs |
| `reset` | N/A | 50 µs |

The reset is sent as bit periods with CC = 0. The compare-up event then lands on the same tick as the zero event, and compare actions have priority over zero actions (TRM, CCACT register), so the line stays low for the whole period. The reset and the end of the frame are just CC = 0 entries in the DMA stream.

Timing defaults to 400 kHz (`WS2811_400KHz`), but can also be configured to `WS2811_800KHz` in `ws2811_init()`.

### Timer channel configuration
The selected channel is set up for edge-aligned PWM (up counting). CC0 is shadowed and updated on the zero **or load** event. The load event is the last tick of a period, so a new value is already active on the zero tick of the next period. A zero-event-only update takes effect one tick after the zero event, which is too late for a CC = 0 period that follows a data bit. The zero event also triggers the DMA that loads the next compare value.

**Start of a frame:** the timer runs all the time after `ws2811_init()`. Between frames CC0 is 0, so the line idles low, and the DMA channel is disabled. Starting a frame only fills the ring and enables the DMA channel; the next zero event sends the first entry, so there is no waiting. The ring holds only data and tail entries, so each half holds whole LEDs.

This relies on the DMA ignoring zero events that arrive while its channel is disabled. That was checked on MSPM0L2228 hardware at every timer phase, at 400 and 800 kHz. Check it again when porting to another device: if a device latches the event, the first transfer could happen in the middle of a period, and a CC = 0 entry at the start of the ring would make that harmless.

Enabling the counter raises a zero event of its own, which sets the output high (seen on hardware). This happens only once, in `ws2811_init()`. The pin is held low with ODIS until the counter has wrapped, which takes one bit period.

**Power:** because the timer runs between frames, it draws some current while idle. Stop it and call `ws2811_init()` again if the application needs a low-power mode that halts TIMA0.

## SysConfig setup
The driver gets its timer, pin and event channel from the code that SysConfig generates. Add a **TIMER - PWM** instance and set:

| SysConfig setting | Value | Notes |
|-------------------|-------|-------|
| Name | `WS2811_TIMER` | Must match exactly. The driver uses the generated names `WS2811_TIMER_INST`, `GPIO_WS2811_TIMER_C0_IDX` and `WS2811_TIMER_INST_PUB_0_CH`. |
| Timer Clock Source | BUSCLK | |
| Timer Clock Divider / Prescale | Divided by 1 / 1 | Calculated Clock Frequency must read **32000000**. The bit timings in `ws2811.c` assume it, and the driver doesn't check. |
| PWM Period Count | 80 | `ws2811_init()` overwrites it for the selected bus speed. |
| Start Timer | Off | `ws2811_init()` starts the timer. |
| PWM Mode | Edge-aligned Up Counting | |
| PWM Channel(s) | PWM Channel 0 only | Other channels don't work without changing the driver. |
| Channel 0: Initial Value / Invert Channel | Low / off | Keeps the line low when idle. |
| Channel 0: Counter Compare Value | 0 | |
| Channel 0: Channel Update Mode | "...after timer counter reaches 0 or in a LOAD event" | Makes SysConfig check that the timer has a shadow compare register. |
| Event 1 Publisher Channel ID | Any free channel (1 here) | Must not be Disabled. Don't use the channel for anything else. |
| Event 1 Enable Controller Interrupts | Zero event only | Each event moves one compare value, so a second event source would corrupt the data. |
| Enable Interrupts | None | The driver has no timer interrupt. |
| PinMux: Timer Peripheral | See below | |
| PinMux: Capture/Compare Pin 0 | Your data pin | |

Do **not** add a DMA channel for the driver in SysConfig, because `ws2811_init()` sets it up. If the application uses the DMA as well:
- Leave DMA channel 0 and DMA subscriber 0 free. `ws2811.c` fails to compile if the SysConfig channel named `DMA_CH0` is assigned to the driver's channel; other channel names aren't checked.
- The driver defines `DMA_IRQHandler`. It ignores the interrupts of other channels, so the application has to add its own handling there.

### Choosing a timer
`WS2811_TIMER` can be any TIMA or TIMG that has:
1. **A shadow compare register** ("Shadow CC" in the timer table of the TRM or data sheet). Without it, a new compare value would take effect in the middle of a bit.
2. **Its `CCP0` output on a pin you can use.**
3. **A 32 MHz clock** from BUSCLK.

Shadow *load* is not needed, and neither are deadband, fault handling or more than one channel.

To assign the timer, open the `WS2811_TIMER` instance in SysConfig, go to **PinMux**, and select it under **Timer Peripheral**. Then pick the pin under **Capture/Compare Pin 0**. If the timer you want isn't listed, set the pin to **Any** first, because a fixed pin limits the list. No driver change is needed. If the timer has no shadow compare register, SysConfig reports an error on Channel Update Mode.

Options on MSPM0L2228 (LQFP-80):

| Timer | Suitable | `CCP0` pins |
|-------|----------|-------------|
| TIMA0 | Yes (default, tested) | PA0\*, PA2, PA8, **PA21**, PB3, PB8, PB14, PB26, PB28, PC2, PC6 |
| TIMG4 | Yes (tested on PA21) | PA5, **PA21**, PA25, PA29, PB2, PB4, PB6, PB8, PB10, PB17, PB26, PB30, PC4 |
| TIMG5 | Yes (builds, not run on hardware) | PA3, PA9, PA17, PA23, PA26, PA28, PB15, PC8 |
| TIMG12 | Yes (builds, not run on hardware) | PA0\*, PA10, PA14, PA15, PA17, PB2, PB6, PB13, PB20 |
| TIMG0, TIMG8 | **No** | No shadow compare register |

\* PA0 is an open-drain pin, so it can't drive the line high by itself. Avoid it: a pull-up resistor makes the rising edges slow. SysConfig may pick it when the pin is set to Any (it does for TIMG12).

TIMG4 is a good choice if you want to keep TIMA0, the only advanced timer on this device, free for something like motor control. TIMG12 is the only 32-bit timer, so use it here only if nothing else needs the long count.

After changing the timer, rebuild and check the data pin with a logic analyzer. On another MSPM0 device, check the timer table in its data sheet, and also repeat the DMA check described under [Timer channel configuration](#timer-channel-configuration).

## DMA configuration
The DMA streams compare values for `0` and `1` bits from a small ring buffer. The timer zero event triggers each transfer, so one value is loaded per bit period. The string length is not limited by the buffer size.

On MSPM0L222x the timers have no direct DMA trigger, so the timer zero event is published to a generic event channel and the DMA subscribes to it (`DMA_GENERIC_SUB0_TRIG`).

One DMA channel runs over a ring of `WS2811_SIZE_DMA_BUF` entries in repeat-single mode and copies `s_ccBuf[i]` into the CC0 shadow register. The hardware reloads the address and count when the ring wraps, so nothing has to be restarted under a tight deadline. Every entry after the last data bit is 0, so the line stays low.

### Ping-pong refill
The ring is split into two halves of `WS2811_LEDS_PER_HALF_BUF` LEDs each:
- **Early interrupt:** the data channel raises it after the first half has been sent (`DMAPREIRQ` = half). The handler encodes the next LEDs into the first half while the DMA sends the second.
- **DONE interrupt:** raised when the ring wraps. The handler refills the second half.

Each refill must finish before the DMA comes back to that half, so the deadline is half a ring:
- 400 kHz: `WS2811_LEDS_PER_HALF_BUF` x 60 µs
- 800 kHz: `WS2811_LEDS_PER_HALF_BUF` x 30 µs

The driver sets the DMA interrupt to the highest priority (0).

**Encoding:** the handler encodes four bits at a time. `ws2811_init()` builds a 16-entry table (128 bytes of RAM) with the four compare values for each nibble at the selected speed. Each color byte is then two table lookups and four 32-bit writes.

CPU load while a frame is being sent, measured on MSPM0L2228 at 32 MHz with a 1000-LED frame and `WS2811_LEDS_PER_HALF_BUF` = 2:

| Speed | Longest interrupt | Deadline | CPU load |
|-------|--------------------|----------|----------|
| 400 kHz | 13.3 µs | 120 µs | 11% |
| 800 kHz | 13.3 µs | 60 µs | 22% |

**Late refills:** the DMA keeps resending the old contents of the half that wasn't refilled. When the interrupt does run, it sees that the DMA got there first and stops the frame:
1. Fills the whole ring with CC = 0, so the line stays low.
2. Lets a full reset pulse go out, then stops.
3. Sets the error flag that `ws2811_getError()` reports.

Halting at a breakpoint during a frame has the same effect.

### End of frame
There is no timer interrupt. Each DMA interrupt marks a known number of transfers (one per bit period): half a ring for the early interrupt, a full ring for DONE. Once the transfers cover the data bits plus the reset periods, that interrupt disables the DMA channel and clears the busy flag. The timer keeps running with CC = 0.

Because the stop is only checked at the half-ring interrupts, the reset low time is between the required periods and that plus half a ring (`WS2811_LEDS_PER_HALF_BUF` x 24 periods; up to 120 µs extra at 400 kHz with the default of 2). The line is low the whole time, so this only delays `ws2811_isBusy()`.

## MSPM0L2228 LaunchPad implementation
| Item | Setting |
|------|---------|
| Data output | PA21, `TIMA0_CCP0` (BoosterPack J3_8, free at default jumpers) |
| Timer | `WS2811_TIMER` = TIMA0, BUSCLK 32 MHz, no divider, edge-aligned PWM (up count), CC0 update on zero or load event, zero event published on event channel 1 |
| DMA channel | Channel 0, set up in `ws2811_init()` (not SysConfig): trigger `DMA_GENERIC_SUB0_TRIG` (subscriber 0 on event channel 1), repeat-single mode, 16-bit source to 32-bit CC register write, early interrupt at half and DONE interrupt |
| Ring buffer | `WS2811_LEDS_PER_HALF_BUF` = 2 (default) -> `WS2811_SIZE_DMA_BUF` = 2 x 2 x 24 = 96 entries of 2 bytes, 192 bytes |

The DMA channel must be a FULL channel (channels 0-2 on L222x), because only those have repeat mode and the early interrupt.

The DMA channel is set up in the driver because the SysConfig DMA module couldn't be edited through the AI tooling. The `DMA0` instance in the `.syscfg` (one software-triggered channel) isn't used by the driver and can be removed in the SysConfig GUI. `ws2811.c` fails to compile if that channel ever overlaps the driver's channel.

| Speed | Ticks/bit | `0` high | `1` high | Reset |
|-------|-----------|----------|----------|-------|
| 400 kHz | 80 | CC 16 (0.50 µs) | CC 38 (1.19 µs) | 21+ periods of CC 0 |
| 800 kHz | 40 | CC 8 (0.25 µs) | CC 19 (0.59 µs) | 41+ periods of CC 0 |

The WS2811 SET pin selects the speed (tied to VDD = 400 kHz, left open = 800 kHz) and must match `busSpeed`. The WS2811 needs VIH >= 0.7 x VDD, so the 3.3 V MCU output needs a level shifter. On 12 V strips the WS2811 runs from its internal ~6 V regulator, so VIH is about 4.2 V. Power the output side of the level translator from **5 V, not from the 12 V LED supply**. (Verified on hardware: with the output side at 12 V the strip ignored the data; at 5 V it showed the correct colors.)

# API
All write functions are non-blocking. They return `false` without doing anything if a frame is still being sent.

`void ws2811_init(ws2811Speed_t busSpeed)` initializes the timer and DMA for the desired bus speed. Call it after `SYSCFG_DL_init()`. The timer then runs continuously, with the output low between frames.
`bool ws2811_writeLED(uint8_t R, uint8_t G, uint8_t B)` sends one color to the first LED in the string.
`bool ws2811_writeLEDs(const rgb_t *colors, size_t nLEDs)` sends `nLEDs` colors to the string. There is no maximum length. **The driver reads `colors[]` while the frame is being sent**, so the array must stay valid and unchanged until `ws2811_isBusy()` returns `false`. Don't pass a local array from a function that returns before then.
`bool ws2811_resetLED(void)` sends only a reset pulse (>= 50 µs low).
`bool ws2811_isBusy(void)` returns `true` while a frame and its trailing reset pulse are being sent. The LEDs show their new colors once it returns `false`.
`bool ws2811_getError(void)` returns `true` if the last frame was cut short because a buffer refill ran late. Write the frame again. The flag is cleared when the next frame starts.
