// NoU3.7 motor MCU firmware (PY32F030K28, Cortex-M0+).
//
// Phase 1: prove the chip can be programmed and talked to. It blinks the
// yellow LED on PA4 and exchanges data with the ESP32-S3 through the shared
// memory block described in src/Alfredo_NoU3_MotorMCU_link.h.
//
// Bare metal on purpose - no vendor HAL - so the whole thing builds with just
// arm-none-eabi-gcc (see build.py). Register addresses come from Puya's
// py32f030x8.h.
//
// Rules this firmware must keep, because the SWD pins are the ONLY connection
// to the ESP32:
//   - never reconfigure PA13 (SWDIO) or PA14 (SWCLK)
//   - never enter Stop mode (it would cut the debug port off)

#include <stdint.h>
#include "Alfredo_NoU3_MotorMCU_link.h"

#define FW_VERSION 1u

#define REG(addr) (*(volatile uint32_t *)(addr))

#define RCC_CR        REG(0x40021000u)
#define RCC_ICSCR     REG(0x40021004u)
#define RCC_IOPENR    REG(0x40021034u)
#define GPIOA_MODER   REG(0x50000000u)
#define GPIOA_BSRR    REG(0x50000018u)
#define SYST_CSR      REG(0xE000E010u)
#define SYST_RVR      REG(0xE000E014u)
#define SYST_CVR      REG(0xE000E018u)

#define RCC_CR_HSIRDY        (1u << 10)
#define RCC_IOPENR_GPIOAEN   (1u << 0)
#define HSI_FS_24MHZ         (4u << 13)
#define HSI_TRIM_24MHZ       REG(0x1FFF0F10u)  // factory calibration word

#define CPU_HZ   24000000u
#define LED_PIN  4u  // PA4, active high (D60 on MCU A, D61 on MCU B)

#define HOST_TIMEOUT_MS 500u

__attribute__((section(".fwheader"), used))
const NoU3_McuFwHeader fw_header = {NOU3_MCU_FW_MAGIC, FW_VERSION, 0, 0};

__attribute__((section(".link"), used))
volatile NoU3_McuLink link;

static volatile uint32_t millis_now;

void SysTick_Handler(void)
{
    millis_now++;
}

static void clock_init(void)
{
    // Internal oscillator to 24 MHz using the factory trim for that range.
    // The upper half of ICSCR holds the LSI trim and must be preserved.
    RCC_ICSCR = (RCC_ICSCR & 0xFFFF0000u) | HSI_FS_24MHZ | (HSI_TRIM_24MHZ & 0x1FFFu);
    while ((RCC_CR & RCC_CR_HSIRDY) == 0) {
    }

    SYST_RVR = CPU_HZ / 1000u - 1u;
    SYST_CVR = 0;
    SYST_CSR = 0x7;  // enable, interrupt, processor clock
}

static void led_init(void)
{
    RCC_IOPENR |= RCC_IOPENR_GPIOAEN;
    // PA4 -> general purpose output. Read-modify-write: PA13/PA14 must stay
    // in their reset (SWD) configuration.
    GPIOA_MODER = (GPIOA_MODER & ~(3u << (LED_PIN * 2))) | (1u << (LED_PIN * 2));
}

static void led_write(int on)
{
    GPIOA_BSRR = on ? (1u << LED_PIN) : (1u << (LED_PIN + 16));
}

static void link_init(void)
{
    volatile uint32_t *p = (volatile uint32_t *)&link;
    for (uint32_t i = 0; i < NOU3_MCU_WORDS(NoU3_McuLink); i++)
        p[i] = 0;
    link.linkVersion = NOU3_MCU_LINK_VERSION;
    link.fwVersion = FW_VERSION;
    link.magic = NOU3_MCU_LINK_MAGIC;  // last: tells the ESP32 the block is valid
}

int main(void)
{
    link.magic = 0;  // RAM survives a reset; drop the stale magic first
    clock_init();
    led_init();
    link_init();

    // Settings in force (defaults until the ESP32 says otherwise)
    uint32_t ledMode = NOU3_MCU_LED_BLINK;
    uint32_t blinkPeriodMs = 1000;
    uint32_t echo[4] = {0, 0, 0, 0};

    uint32_t lastCommandSeq = 0;
    uint32_t lastCommandMs = 0;
    uint32_t commandCount = 0;
    uint32_t hostAlive = 0;

    uint32_t loopCount = 0;
    uint32_t blinkStartMs = 0;
    uint32_t lastPublishMs = 0;
    uint32_t statusSeq[2] = {0, 0};
    int ledOn = 0;

    for (;;) {
        uint32_t now = millis_now;
        loopCount++;

        // ---- receive: accept a command only if it was stable while copied
        uint32_t seq = link.command.seq;
        if ((seq & 1u) == 0 && seq != lastCommandSeq) {
            uint32_t mode = link.command.ledMode;
            uint32_t period = link.command.blinkPeriodMs;
            uint32_t data[4];
            for (int i = 0; i < 4; i++)
                data[i] = link.command.data[i];

            if (link.command.seq == seq) {
                ledMode = mode;
                blinkPeriodMs = period < 2 ? 2 : period;
                for (int i = 0; i < 4; i++)
                    echo[i] = data[i];
                lastCommandSeq = seq;
                lastCommandMs = now;
                commandCount++;
                hostAlive = 1;
            }
        }
        if (hostAlive && (now - lastCommandMs) > HOST_TIMEOUT_MS)
            hostAlive = 0;

        // ---- LED
        if (ledMode == NOU3_MCU_LED_BLINK) {
            if ((now - blinkStartMs) >= blinkPeriodMs)
                blinkStartMs = now;
            ledOn = (now - blinkStartMs) < (blinkPeriodMs / 2);
        } else {
            ledOn = (ledMode == NOU3_MCU_LED_ON);
        }
        led_write(ledOn);

        // ---- publish status every 5 ms into the buffer the ESP32 is NOT
        // pointed at, then flip statusIndex to it
        if ((now - lastPublishMs) >= 5u) {
            lastPublishMs = now;
            uint32_t n = link.statusIndex ^ 1u;
            volatile NoU3_McuStatus *s = &link.status[n];

            s->seq = ++statusSeq[n];  // odd: write in progress
            s->uptimeMs = now;
            s->loopCount = loopCount;
            s->commandCount = commandCount;
            s->flags = (hostAlive ? NOU3_MCU_FLAG_HOST_ALIVE : 0) |
                       (ledOn ? NOU3_MCU_FLAG_LED_ON : 0);
            for (int i = 0; i < 4; i++)
                s->echo[i] = echo[i];
            s->seq = ++statusSeq[n];  // even: complete

            link.statusIndex = n;
        }
    }
}
