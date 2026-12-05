// status_led.h
// Bit-banged WS2812 driver for a single RGB status LED (RP2040-Zero: WS2812 on GP16).
// PIO is intentionally not used: on RP2040 both PIO blocks are taken by Pico-PIO-USB.
//
// One update = 24 bits = ~30 us with interrupts disabled on the calling core.
// The bit loop runs from RAM, so flash (XIP) cache misses cannot break the timing.

#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <Arduino.h>
#include "hardware/sync.h"
#include "hardware/clocks.h"
#include "hardware/structs/sio.h"

// Busy loop, 3 CPU cycles per iteration on Cortex-M0+ (subs 1 + taken bne 2).
// n must be > 0.
static inline void __attribute__((always_inline)) ws2812DelayLoops(uint32_t n)
{
    // .syntax unified: GCC defaults to divided syntax for Thumb-1, where 'subs' is rejected
    // (same approach as pico_default_asm_volatile in the Pico SDK)
    __asm volatile
    (
        ".syntax unified\n"
        "1: subs %0, %0, #1\n"
        "   bne 1b\n"
        : "+l" (n)
        :
        : "cc"
    );
}

// noinline is essential: an inlined copy would land in the caller's flash section
// and XIP cache misses would randomly stretch the pulses
static void __no_inline_not_in_flash_func(ws2812SendBits)(uint32_t mask, uint32_t data,
                                                uint32_t t0h, uint32_t t0l,
                                                uint32_t t1h, uint32_t t1l)
{
    uint32_t irq = save_and_disable_interrupts();
    for (uint32_t bit = 0x800000UL; bit != 0; bit >>= 1)
    {
        if (data & bit)
        {
            sio_hw->gpio_set = mask;
            ws2812DelayLoops(t1h);
            sio_hw->gpio_clr = mask;
            ws2812DelayLoops(t1l);
        }
        else
        {
            sio_hw->gpio_set = mask;
            ws2812DelayLoops(t0h);
            sio_hw->gpio_clr = mask;
            ws2812DelayLoops(t0l);
        }
    }
    restore_interrupts(irq);
}

class StatusLed
{
public:
    // grb = true for standard WS2812 (GRB order); set false if red and green are swapped
    void begin(uint8_t pin, bool grb)
    {
        pin_ = pin;
        grb_ = grb;
        mask_ = 1UL << pin_;
        pinMode(pin_, OUTPUT);
        digitalWrite(pin_, LOW);

        uint32_t hz = clock_get_hz(clk_sys);
        // Standard WS2812 timing, period 1.25 us
        t0h_ = loops(hz, 350);
        t0l_ = loops(hz, 900);
        t1h_ = loops(hz, 700);
        t1l_ = loops(hz, 550);

        delayMicroseconds(300);
        write(0, 0, 0);
    }

    // Writes only on change, plus a periodic refresh in case of a glitch
    void set(uint8_t r, uint8_t g, uint8_t b)
    {
        if ((r == r_) && (g == g_) && (b == b_) && ((millis() - lastWriteMs_) < 1000))
        {
            return;
        }
        write(r, g, b);
    }

private:
    // Nanoseconds to delay loop count (computed here, no division in the RAM bit loop)
    static uint32_t loops(uint32_t hz, uint32_t ns)
    {
        uint32_t n = (uint32_t)(((uint64_t)hz * ns) / 1000000000ULL / 3);
        return (n > 0) ? n : 1;
    }

    void write(uint8_t r, uint8_t g, uint8_t b)
    {
        uint32_t data;
        if (grb_)
        {
            data = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;
        }
        else
        {
            data = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
        }
        ws2812SendBits(mask_, data, t0h_, t0l_, t1h_, t1l_);
        r_ = r;
        g_ = g;
        b_ = b;
        lastWriteMs_ = millis();
    }

    uint8_t  pin_ = 16;
    bool     grb_ = true;
    uint32_t mask_ = 0;
    uint32_t t0h_ = 1;
    uint32_t t0l_ = 1;
    uint32_t t1h_ = 1;
    uint32_t t1l_ = 1;
    uint8_t  r_ = 0;
    uint8_t  g_ = 0;
    uint8_t  b_ = 0;
    uint32_t lastWriteMs_ = 0;
};

#endif
