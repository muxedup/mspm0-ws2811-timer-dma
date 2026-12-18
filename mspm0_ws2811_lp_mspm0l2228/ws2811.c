/*
 * ws2811.c - Timer + DMA based WS2811 RGB LED driver for MSPM0
 *
 * How it works
 * ------------
 * WS2811_TIMER runs in up-counting, edge-aligned PWM mode. On the zero event
 * (start of each bit period) the output goes high, and on the compare-up
 * match it goes low, so the high time of each bit period is CC timer ticks.
 *
 * A CC value of 0 holds the line low for the whole period: the compare-up
 * event then happens on the same tick as the zero event, and compare events
 * have priority over zero events (TRM, CCACT register: a disabled or
 * lower-priority action yields to the higher one). The reset pulse and the
 * end of the frame are therefore just CC = 0 entries in the same stream, so
 * only one DMA channel is needed.
 *
 * The CC0 register is shadowed and updated on the zero *or load* event. The
 * load event (counter = LOAD) is the last tick of a period, so a value
 * written during period q is already active on the zero tick that starts
 * period q+1. (With a zero-event-only update the new value would only take
 * effect one tick after the zero event, too late for a CC = 0 compare.)
 *
 * The timer zero event is published on an event channel and triggers one
 * DMA channel in repeat-single mode over a ring of WS2811_SIZE_DMA_BUF
 * entries. It copies s_ccBuf[i] into the CC0 shadow register.
 *
 * The DMA raises an early interrupt when half of the ring has been sent
 * (DMAPREIRQ = half) and a done interrupt when the ring wraps. Each
 * interrupt encodes the next LEDs into the half that was just sent. The
 * interrupts also count the DMA transfers (= bit periods): once enough
 * CC = 0 periods have gone out for the reset pulse, the next interrupt
 * disables the DMA channel and clears the busy flag. No timer interrupt is
 * used.
 *
 * Start of a frame
 * ----------------
 * The timer runs all the time after ws2811_init(). Between frames CC0 is 0,
 * so the line idles low, and the DMA channel is disabled, so the zero events
 * move nothing. Starting a frame is just enabling the DMA channel: the next
 * zero event sends the first ring entry.
 *
 * This relies on the DMA not latching zero events while the channel is
 * disabled; otherwise the first transfer could happen at once, in the middle
 * of a period. Checked on MSPM0L2228 hardware at every timer phase. Check it
 * again when porting to another device.
 *
 * Enabling the counter raises a zero event of its own (seen on hardware: the
 * output went high). That happens only once, in ws2811_init(), where the pin
 * is held low with ODIS until the counter has wrapped.
 *
 * Entries after the last data bit are "tail" entries (CC = 0).
 */
#include "ws2811.h"
#include "ti_msp_dl_config.h"

/* ------------------------------------------------------------------------ */
/* Timer: configured in SysConfig as WS2811_TIMER (TIMA0, CC0 on PA21,      */
/* edge-aligned up count, zero event published on event route 1).          */
/* ------------------------------------------------------------------------ */
#define WS2811_TIM              (WS2811_TIMER_INST)
#define WS2811_TIM_CC_IDX       (GPIO_WS2811_TIMER_C0_IDX)
#define WS2811_TIM_EVENT_CH     (WS2811_TIMER_INST_PUB_0_CH)

/* Shadow update method for CC0 (see the header comment) */
#ifndef WS2811_CC_UPDATE
#define WS2811_CC_UPDATE        (DL_TIMER_CC_UPDATE_METHOD_ZERO_OR_LOAD_EVT)
#endif

/* ------------------------------------------------------------------------ */
/* DMA: configured here in ws2811_init(), not in SysConfig. The channel     */
/* must be a FULL channel (repeat mode, early interrupt): 0-2 on L222x.     */
/* Pick a channel that no other SysConfig DMA channel uses (SysConfig's     */
/* DMA_CH0 is on DMA_CH0_CHAN_ID).                                          */
/* ------------------------------------------------------------------------ */
#define WS2811_DMA              (DMA)
#define WS2811_DMA_IRQN         (DMA_INT_IRQn)
#define WS2811_DMA_IRQHandler   DMA_IRQHandler
#define WS2811_DMA_CH           (0U)

#define WS2811_DMA_INT_DONE     (DL_DMA_INTERRUPT_CHANNEL0 << WS2811_DMA_CH)
#define WS2811_DMA_INT_HALF \
    (DL_DMA_FULL_CH_INTERRUPT_EARLY_CHANNEL0 << WS2811_DMA_CH)
#define WS2811_DMA_IIDX_DONE \
    ((DL_DMA_EVENT_IIDX) ((uint32_t) DL_DMA_EVENT_IIDX_DMACH0 + WS2811_DMA_CH))
#define WS2811_DMA_IIDX_HALF                                             \
    ((DL_DMA_EVENT_IIDX) ((uint32_t) DL_DMA_FULL_CH_EVENT_IIDX_EARLY_IRQ_DMACH0 + \
                          WS2811_DMA_CH))

#if (WS2811_DMA_CH >= DMA_SYS_N_DMA_FULL_CHANNEL)
#error "WS2811 DMA channel must be a FULL channel"
#endif
#if defined(DMA_CH0_CHAN_ID) && (DMA_CH0_CHAN_ID == WS2811_DMA_CH)
#error "WS2811 DMA channel collides with the SysConfig DMA_CH0 channel"
#endif

/* ------------------------------------------------------------------------ */
/* Buffer sizing                                                            */
/* ------------------------------------------------------------------------ */
#define WS2811_HALF_BUF         (WS2811_SIZE_DMA_BUF / 2U)  /* entries   */
#define WS2811_HALF_WORDS       (WS2811_HALF_BUF / 2U)      /* 32-bit words */

_Static_assert(WS2811_LEDS_PER_HALF_BUF >= 1U,
    "WS2811_LEDS_PER_HALF_BUF must be at least 1");
_Static_assert(WS2811_SIZE_DMA_BUF <= 0xFFFFU,
    "WS2811_SIZE_DMA_BUF must fit the 16-bit DMA transfer size");

/* ------------------------------------------------------------------------ */
/* Timing (timer clock = 32 MHz BUSCLK, 31.25 ns per tick)                  */
/* ------------------------------------------------------------------------ */
#define WS2811_RESET_US         (50U)

/* CC value that holds the line low for a whole period */
#define WS2811_CC_LOW           (0U)

typedef struct {
    uint32_t load;          /* LOAD register value (period ticks - 1)      */
    uint32_t cc0;           /* CC value (= high ticks) for a '0' bit       */
    uint32_t cc1;           /* CC value (= high ticks) for a '1' bit       */
    uint32_t resetPeriods;  /* bit periods needed for >= 50 us reset       */
} ws2811Timing_t;

/* High time = CC ticks.
 *  400 kHz: 80 ticks/bit. T0H 16 ticks = 0.500 us, T1H 38 ticks = 1.188 us
 *  800 kHz: 40 ticks/bit. T0H  8 ticks = 0.250 us, T1H 19 ticks = 0.594 us
 * The datasheet tolerance is +/-150 ns. */
static const ws2811Timing_t s_timing[] = {
    [WS2811_400KHz] = {.load = 79U, .cc0 = 16U, .cc1 = 38U,
                       .resetPeriods = (WS2811_RESET_US * 400U / 1000U) + 1U},
    [WS2811_800KHz] = {.load = 39U, .cc0 = 8U, .cc1 = 19U,
                       .resetPeriods = (WS2811_RESET_US * 800U / 1000U) + 1U},
};

/* ------------------------------------------------------------------------ */
/* State                                                                    */
/* ------------------------------------------------------------------------ */
/* DMA ring buffer. Each word holds two 16-bit CC entries, the first one in
 * the low half. The DMA reads it as half words and zero-extends them into
 * full 32-bit CC register writes. */
static uint32_t s_ccBuf[WS2811_SIZE_DMA_BUF / 2U];

/* CC entries for the four bits of each nibble value, MSB first, packed like
 * s_ccBuf. Built by ws2811_init() for the selected bus speed. In RAM, so
 * the encoder reads it without flash wait states. */
static uint32_t s_nibbleCc[16][2];

static const ws2811Timing_t *s_t = &s_timing[WS2811_400KHz];

static volatile bool s_busy;
static volatile bool s_error;

/* Frame state, shared by startFrame() and the DMA interrupt */
static const rgb_t *s_colors;
static size_t s_nLEDs;
static size_t s_ledIdx;        /* next LED to encode                       */
static uint32_t s_cycleBase;   /* transfers done before this ring cycle     */
static uint32_t s_stopAt;      /* stop once this many transfers are done    */
static bool s_halfIsTail[2];   /* ring half holds only tail entries         */

static rgb_t s_single;         /* storage for ws2811_writeLED()            */

/* ------------------------------------------------------------------------ */
/* Helpers                                                                  */
/* ------------------------------------------------------------------------ */
static void holdLow(void)
{
    DL_Timer_setCCPOutputDisabled(
        WS2811_TIM, DL_TIMER_CCP_DIS_OUT_LOW, DL_TIMER_CCP_DIS_OUT_LOW);
}

static void releaseOutput(void)
{
    DL_Timer_setCCPOutputDisabled(WS2811_TIM,
        DL_TIMER_CCP_DIS_OUT_SET_BY_OCTL, DL_TIMER_CCP_DIS_OUT_LOW);
}

/* End of a frame. The timer keeps running; CC = 0 keeps the line low. */
static void stopFrame(void)
{
    DL_DMA_disableChannel(WS2811_DMA, WS2811_DMA_CH);
    /* The last entry sent is normally already 0. If this interrupt ran very
     * late the DMA may have wrapped into old data, and the free-running
     * timer would repeat that bit forever. */
    DL_Timer_setCaptureCompareValue(WS2811_TIM, WS2811_CC_LOW, WS2811_TIM_CC_IDX);
    s_busy = false;
}

static void buildNibbleTable(void)
{
    for (uint32_t v = 0; v < 16U; v++) {
        const uint32_t b3 = (v & 8U) ? s_t->cc1 : s_t->cc0;
        const uint32_t b2 = (v & 4U) ? s_t->cc1 : s_t->cc0;
        const uint32_t b1 = (v & 2U) ? s_t->cc1 : s_t->cc0;
        const uint32_t b0 = (v & 1U) ? s_t->cc1 : s_t->cc0;
        s_nibbleCc[v][0] = b3 | (b2 << 16);
        s_nibbleCc[v][1] = b1 | (b0 << 16);
    }
}

/* Encode one color byte, MSB first. Returns the next free word. */
static inline uint32_t *encodeByte(uint32_t *out, uint32_t byte)
{
    const uint32_t *hi = s_nibbleCc[byte >> 4];
    const uint32_t *lo = s_nibbleCc[byte & 0xFU];

    out[0] = hi[0];
    out[1] = hi[1];
    out[2] = lo[0];
    out[3] = lo[1];
    return out + 4;
}

/* Encode the next WS2811_LEDS_PER_HALF_BUF LEDs into one half of the ring.
 * After the last LED, tail entries (CC = 0) keep the line low. */
static void encodeHalf(uint32_t *out)
{
    const uint32_t *const end = out + WS2811_HALF_WORDS;
    const size_t left = s_nLEDs - s_ledIdx;
    const size_t n =
        (left < WS2811_LEDS_PER_HALF_BUF) ? left : WS2811_LEDS_PER_HALF_BUF;
    const rgb_t *c = &s_colors[s_ledIdx];

    s_ledIdx += n;
    for (size_t i = 0; i < n; i++, c++) {
        /* WS2811 datasheet: RGB order */
        out = encodeByte(out, c->r);
        out = encodeByte(out, c->g);
        out = encodeByte(out, c->b);
    }
    while (out < end) {
        *out++ = WS2811_CC_LOW; /* two entries */
    }
}

/* Refill one half of the ring (the half the DMA has just sent). Returns
 * false if it already held only tail entries, so nothing was rewritten. */
static bool refillHalf(uint32_t half)
{
    const bool tailBefore = (s_ledIdx >= s_nLEDs);

    if (tailBefore && s_halfIsTail[half]) {
        return false;
    }
    encodeHalf(&s_ccBuf[half * WS2811_HALF_WORDS]);
    s_halfIsTail[half] = tailBefore;
    return true;
}

/* A refill ran late: the DMA may have sent stale entries. Turn the whole
 * ring into CC = 0 entries so the line stays low, and stop once a full
 * reset pulse has gone out from here. Only called from the DMA interrupt. */
static void abortFrame(void)
{
    s_nLEDs = s_ledIdx;
    for (uint32_t i = 0; i < (2U * WS2811_HALF_WORDS); i++) {
        s_ccBuf[i] = WS2811_CC_LOW; /* two entries */
    }
    s_halfIsTail[0] = true;
    s_halfIsTail[1] = true;
    s_error = true;

    /* Restart the transfer count from the current ring position. Flags still
     * pending from before must not be counted as new progress: that would
     * end the reset pulse early. */
    DL_DMA_clearInterruptStatus(
        WS2811_DMA, WS2811_DMA_INT_DONE | WS2811_DMA_INT_HALF);
    s_cycleBase = 0U;
    uint32_t done = WS2811_SIZE_DMA_BUF -
                    DL_DMA_getTransferSize(WS2811_DMA, WS2811_DMA_CH);
    /* Read the size before the wrap flag: a wrap in between then counts too
     * much, which only makes the reset longer. */
    if (DL_DMA_getRawInterruptStatus(WS2811_DMA, WS2811_DMA_INT_DONE)) {
        done += WS2811_SIZE_DMA_BUF;
    }
    /* A value written by transfer k is active until transfer k+2, and
     * everything after that is low: the reset is complete after k+R+2
     * transfers. */
    s_stopAt = done + s_t->resetPeriods + 2U;
}

/* Send nLEDs from colors[] (nLEDs may be 0: reset pulse only), followed by
 * a reset pulse. */
static void startFrame(const rgb_t *colors, size_t nLEDs)
{
    s_colors    = colors;
    s_nLEDs     = nLEDs;
    s_ledIdx    = 0U;
    s_cycleBase = 0U;
    /* Transfer k happens at the start of a period, and the value it writes is
     * active for the next one, so it ends at transfer k+2. The last data bit
     * is written by transfer nBits; the reset (R periods) is then complete
     * after nBits+R+2 transfers. */
    s_stopAt    = ((uint32_t) nLEDs * WS2811_BITS_PER_LED) +
                  s_t->resetPeriods + 2U;
    s_error     = false;

    s_halfIsTail[0] = false;
    s_halfIsTail[1] = false;
    (void)refillHalf(0U);
    (void)refillHalf(1U);

    /* The channel streams the whole ring and reloads it in hardware. The
     * previous frame may have stopped mid-ring, so rewind it. */
    DL_DMA_setSrcAddr(WS2811_DMA, WS2811_DMA_CH, (uint32_t) s_ccBuf);
    DL_DMA_setTransferSize(WS2811_DMA, WS2811_DMA_CH, WS2811_SIZE_DMA_BUF);
    DL_DMA_clearInterruptStatus(
        WS2811_DMA, WS2811_DMA_INT_DONE | WS2811_DMA_INT_HALF);
    NVIC_ClearPendingIRQ(WS2811_DMA_IRQN);

    /* The timer is already running: the next zero event sends entry 0 */
    DL_DMA_enableChannel(WS2811_DMA, WS2811_DMA_CH);
}

static bool startWrite(const rgb_t *colors, size_t nLEDs)
{
    if (s_busy) {
        return false;
    }
    s_busy = true;
    startFrame(colors, nLEDs);
    return true;
}

/* Start the free-running timer with the line low. Runs once per init and
 * waits for one bit period (2.5 us at 400 kHz, 1.25 us at 800 kHz). */
static void startTimer(void)
{
    DL_Timer_stopCounter(WS2811_TIM);
    holdLow();
    DL_Timer_setLoadValue(WS2811_TIM, s_t->load);

    /* CC = 0 in both the active register and the shadow */
    DL_Timer_setCaptCompUpdateMethod(
        WS2811_TIM, DL_TIMER_CC_UPDATE_METHOD_IMMEDIATE, WS2811_TIM_CC_IDX);
    DL_Timer_setCaptureCompareValue(WS2811_TIM, WS2811_CC_LOW, WS2811_TIM_CC_IDX);
    DL_Timer_setCaptCompUpdateMethod(
        WS2811_TIM, WS2811_CC_UPDATE, WS2811_TIM_CC_IDX);
    DL_Timer_setCaptureCompareValue(WS2811_TIM, WS2811_CC_LOW, WS2811_TIM_CC_IDX);

    /* Start from 0: a count left over from a slower bus speed could be past
     * the new LOAD value, and the counter would take up to 2 ms to wrap. */
    DL_Timer_setCounterValueAfterEnable(
        WS2811_TIM, DL_TIMER_COUNT_AFTER_EN_NO_CHANGE);
    DL_Timer_setTimerCount(WS2811_TIM, 0U);
    DL_Timer_startCounter(WS2811_TIM);

    /* Enabling the counter can set the output high. Once it has wrapped, the
     * CC = 0 compare has forced the output low again. CC0 stays 0 until a
     * frame starts, so an interrupt here only delays the release. */
    uint32_t prev = 0U;
    for (;;) {
        uint32_t now = DL_Timer_getTimerCount(WS2811_TIM);
        if (now < prev) {
            break;
        }
        prev = now;
    }
    releaseOutput();
}

/* ------------------------------------------------------------------------ */
/* API                                                                      */
/* ------------------------------------------------------------------------ */
void ws2811_init(ws2811Speed_t busSpeed)
{
    if (s_busy) {
        return;
    }
    if ((uint32_t) busSpeed > (uint32_t) WS2811_800KHz) {
        busSpeed = WS2811_400KHz;
    }
    s_t = &s_timing[busSpeed];
    buildNibbleTable();

    DL_Timer_disableInterrupt(WS2811_TIM, DL_TIMER_INTERRUPT_ZERO_EVENT);

    /* The timer zero event (WS2811_TIM_EVENT_CH -> subscriber 0) moves one
     * half word per event into CC0, repeat mode. */
    static const DL_DMA_Config dmaCfg = {
        .trigger       = DMA_GENERIC_SUB0_TRIG,
        .triggerType   = DL_DMA_TRIGGER_TYPE_EXTERNAL,
        .transferMode  = DL_DMA_FULL_CH_REPEAT_SINGLE_TRANSFER_MODE,
        .extendedMode  = DL_DMA_NORMAL_MODE,
        .srcWidth      = DL_DMA_WIDTH_HALF_WORD, /* 16-bit ring entries     */
        .destWidth     = DL_DMA_WIDTH_WORD,      /* full 32-bit reg write   */
        .srcIncrement  = DL_DMA_ADDR_INCREMENT,
        .destIncrement = DL_DMA_ADDR_UNCHANGED,
    };

    DL_DMA_disableChannel(WS2811_DMA, WS2811_DMA_CH);
    DL_DMA_initChannel(WS2811_DMA, WS2811_DMA_CH, (DL_DMA_Config *) &dmaCfg);
    DL_DMA_Full_Ch_setEarlyInterruptThreshold(WS2811_DMA, WS2811_DMA_CH,
        DL_DMA_EARLY_INTERRUPT_THRESHOLD_HALF);
    DL_DMA_setSubscriberChanID(
        WS2811_DMA, DL_DMA_SUBSCRIBER_INDEX_0, WS2811_TIM_EVENT_CH);
    DL_DMA_setDestAddr(WS2811_DMA, WS2811_DMA_CH,
        (uint32_t) &WS2811_TIM->COUNTERREGS.CC_01[WS2811_TIM_CC_IDX]);

    DL_DMA_clearInterruptStatus(
        WS2811_DMA, WS2811_DMA_INT_DONE | WS2811_DMA_INT_HALF);
    DL_DMA_enableInterrupt(WS2811_DMA, WS2811_DMA_INT_DONE | WS2811_DMA_INT_HALF);

    /* Refills have a hard deadline: give the driver the highest priority */
    NVIC_SetPriority(WS2811_DMA_IRQN, 0U);
    NVIC_ClearPendingIRQ(WS2811_DMA_IRQN);
    NVIC_EnableIRQ(WS2811_DMA_IRQN);

    startTimer();

    s_busy = false;
}

bool ws2811_writeLEDs(const rgb_t *colors, size_t nLEDs)
{
    /* Upper bound only keeps the 32-bit bit counter from overflowing */
    if ((colors == NULL) || (nLEDs == 0U) || (nLEDs > 0x00FFFFFFU)) {
        return false;
    }
    return startWrite(colors, nLEDs);
}

bool ws2811_writeLED(uint8_t R, uint8_t G, uint8_t B)
{
    if (s_busy) {
        return false;
    }
    /* Must outlive this call: the DMA interrupt reads it */
    s_single.r = R;
    s_single.g = G;
    s_single.b = B;
    return ws2811_writeLEDs(&s_single, 1U);
}

bool ws2811_resetLED(void)
{
    /* A frame with no LEDs: only CC = 0 entries */
    return startWrite(NULL, 0U);
}

bool ws2811_isBusy(void)
{
    return s_busy;
}

bool ws2811_getError(void)
{
    return s_error;
}

/* ------------------------------------------------------------------------ */
/* Interrupt                                                                */
/* ------------------------------------------------------------------------ */
void WS2811_DMA_IRQHandler(void)
{
    DL_DMA_EVENT_IIDX iidx;

    while ((iidx = DL_DMA_getPendingInterrupt(WS2811_DMA)) !=
           DL_DMA_EVENT_IIDX_NO_INTR) {
        if (!s_busy) {
            continue; /* frame already stopped; just drain the flags */
        }
        if (iidx == WS2811_DMA_IIDX_HALF) {
            /* First half sent, the DMA is on the second half */
            if (s_cycleBase + WS2811_HALF_BUF >= s_stopAt) {
                stopFrame(); /* reset pulse complete */
                continue;
            }
            /* Refill the first half before the ring wraps */
            /* Check even if the new entries are all tail: the DMA may have
             * sent some of the old data first. */
            if (refillHalf(0U) &&
                DL_DMA_getRawInterruptStatus(WS2811_DMA, WS2811_DMA_INT_DONE)) {
                abortFrame(); /* wrapped before the refill finished */
            }
        } else if (iidx == WS2811_DMA_IIDX_DONE) {
            /* Ring wrapped, the DMA is on the first half */
            s_cycleBase += WS2811_SIZE_DMA_BUF;
            if (DL_DMA_getRawInterruptStatus(WS2811_DMA, WS2811_DMA_INT_HALF)) {
                /* Both flags pending: this interrupt is at least half a ring
                 * late (DONE is reported first, whichever came first). */
                if (!s_halfIsTail[0] || !s_halfIsTail[1]) {
                    abortFrame(); /* old data may have been sent again */
                    continue;
                }
                /* Only tail entries: nothing wrong was sent. Drop the half
                 * flag so it isn't counted on top of this full ring. */
                DL_DMA_clearInterruptStatus(WS2811_DMA, WS2811_DMA_INT_HALF);
            }
            if (s_cycleBase >= s_stopAt) {
                stopFrame(); /* reset pulse complete */
                continue;
            }
            /* Refill the second half before the DMA reaches it */
            if (refillHalf(1U) &&
                DL_DMA_getRawInterruptStatus(WS2811_DMA, WS2811_DMA_INT_HALF)) {
                abortFrame(); /* reached the second half before the refill */
            }
        } else {
            /* Not ours */
        }
    }
}
