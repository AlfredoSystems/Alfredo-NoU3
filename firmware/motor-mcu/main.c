// NoU3.7 motor MCU firmware (PY32F030K28, Cortex-M0+).
//
// Drives four DC motor ports through two HR8833 dual H-bridges, blinks the
// yellow LED on PA4, and exchanges data with the ESP32-S3 through the shared
// memory block described in src/Alfredo_NoU3_MotorMCU_link.h.
//
// Safety: the motors coast whenever the ESP32 stops sending commands
// (NOU3_MCU_HOST_TIMEOUT_MS), and the independent watchdog resets the chip -
// which also releases the motors - if this main loop ever stops running.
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

#define FW_VERSION 3u

#define REG(addr) (*(volatile uint32_t *)(addr))

#define RCC_CR        REG(0x40021000u)
#define RCC_ICSCR     REG(0x40021004u)
#define RCC_IOPENR    REG(0x40021034u)
#define RCC_APBENR1   REG(0x4002103Cu)
#define RCC_APBENR2   REG(0x40021040u)
#define RCC_CSR       REG(0x40021060u)
#define GPIOA_BASE    0x50000000u
#define GPIOB_BASE    0x50000400u
#define GPIOF_BASE    0x50001400u
#define GPIOA_MODER   REG(GPIOA_BASE)
#define GPIOA_BSRR    REG(GPIOA_BASE + 0x18u)
#define TIM1_BASE     0x40012C00u
#define TIM3_BASE     0x40000400u
#define IWDG_KR       REG(0x40003000u)
#define IWDG_PR       REG(0x40003004u)
#define IWDG_RLR      REG(0x40003008u)
#define IWDG_SR       REG(0x4000300Cu)

// Timer register offsets
#define TIM_CR1    0x00u
#define TIM_EGR    0x14u
#define TIM_CCMR1  0x18u
#define TIM_CCMR2  0x1Cu
#define TIM_CCER   0x20u
#define TIM_PSC    0x28u
#define TIM_ARR    0x2Cu
#define TIM_CCR1   0x34u
#define TIM_CCR2   0x38u
#define TIM_CCR3   0x3Cu
#define TIM_CCR4   0x40u
#define TIM_BDTR   0x44u
#define SYST_CSR      REG(0xE000E010u)
#define SYST_RVR      REG(0xE000E014u)
#define SYST_CVR      REG(0xE000E018u)

#define RCC_CR_HSIRDY        (1u << 10)
#define RCC_IOPENR_GPIOAEN   (1u << 0)
#define RCC_IOPENR_GPIOBEN   (1u << 1)
#define RCC_IOPENR_GPIOFEN   (1u << 5)
#define RCC_APBENR1_TIM3EN   (1u << 1)
#define RCC_APBENR2_TIM1EN   (1u << 11)
#define RCC_CSR_LSION         (1u << 0)
#define RCC_CSR_LSIRDY        (1u << 1)
#define HSI_FS_24MHZ         (4u << 13)
#define HSI_TRIM_24MHZ       REG(0x1FFF0F10u)  // factory calibration word

#define CPU_HZ   24000000u
#define LED_PIN  4u  // PA4, active high (D60 on MCU A, D61 on MCU B)

// 24 MHz / 1000 = 24 kHz PWM with 1000 duty steps. Deliberately well above
// 20 kHz: the motors must not whine, and young ears hear higher than adults.
// Both timers share one clock and one period, so they cannot beat against
// each other either. Do not lower this.
#define PWM_PERIOD 1000u

// Motor input pins. "plus" is the H-bridge input that makes the terminal
// marked + on the board positive. All eight are timer outputs:
//   motor 0 (port 1/5): plus PF3 TIM3_CH3, minus PA2  TIM3_CH1
//   motor 1 (port 2/6): plus PB3 TIM1_CH2, minus PB6  TIM1_CH3
//   motor 2 (port 3/7): plus PA8 TIM1_CH1, minus PA11 TIM1_CH4
//   motor 3 (port 4/8): plus PA5 TIM3_CH2, minus PB1  TIM3_CH4
static volatile uint32_t *const motor_plus[NOU3_MCU_MOTORS] = {
    &REG(TIM3_BASE + TIM_CCR3), &REG(TIM1_BASE + TIM_CCR2),
    &REG(TIM1_BASE + TIM_CCR1), &REG(TIM3_BASE + TIM_CCR2),
};
static volatile uint32_t *const motor_minus[NOU3_MCU_MOTORS] = {
    &REG(TIM3_BASE + TIM_CCR1), &REG(TIM1_BASE + TIM_CCR3),
    &REG(TIM1_BASE + TIM_CCR4), &REG(TIM3_BASE + TIM_CCR4),
};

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

// Put one pin into alternate-function mode. Leaves every other pin alone.
static void pin_alternate(uint32_t gpio, uint32_t pin, uint32_t af)
{
    volatile uint32_t *afr = &REG(gpio + 0x20u + (pin / 8u) * 4u);
    uint32_t shift = (pin % 8u) * 4u;
    *afr = (*afr & ~(0xFu << shift)) | (af << shift);
    REG(gpio) = (REG(gpio) & ~(3u << (pin * 2u))) | (2u << (pin * 2u));
}

static void timer_pwm_init(uint32_t tim)
{
    REG(tim + TIM_PSC) = 0;
    REG(tim + TIM_ARR) = PWM_PERIOD - 1u;
    REG(tim + TIM_CCR1) = 0;
    REG(tim + TIM_CCR2) = 0;
    REG(tim + TIM_CCR3) = 0;
    REG(tim + TIM_CCR4) = 0;
    REG(tim + TIM_CCMR1) = 0x6868u;  // channels 1+2: PWM mode 1, preloaded
    REG(tim + TIM_CCMR2) = 0x6868u;  // channels 3+4: same
    REG(tim + TIM_CCER) = 0x1111u;   // all four outputs on, active high
    REG(tim + TIM_BDTR) = 1u << 15;  // main output enable (TIM1 needs it)
    REG(tim + TIM_EGR) = 1u;         // load the registers
    REG(tim + TIM_CR1) = (1u << 7) | 1u;  // auto-reload preload, run
}

static void motors_init(void)
{
    RCC_IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOFEN;
    RCC_APBENR1 |= RCC_APBENR1_TIM3EN;
    RCC_APBENR2 |= RCC_APBENR2_TIM1EN;

    // Timers first, at 0 % duty, so the pins come up low (motors coasting).
    timer_pwm_init(TIM1_BASE);
    timer_pwm_init(TIM3_BASE);

    pin_alternate(GPIOF_BASE, 3, 13);  // TIM3_CH3
    pin_alternate(GPIOA_BASE, 2, 13);  // TIM3_CH1
    pin_alternate(GPIOB_BASE, 3, 1);   // TIM1_CH2
    pin_alternate(GPIOB_BASE, 6, 1);   // TIM1_CH3
    pin_alternate(GPIOA_BASE, 8, 2);   // TIM1_CH1
    pin_alternate(GPIOA_BASE, 11, 2);  // TIM1_CH4
    pin_alternate(GPIOA_BASE, 5, 13);  // TIM3_CH2
    pin_alternate(GPIOB_BASE, 1, 1);   // TIM3_CH4
}

// value: -NOU3_MCU_MOTOR_FULL..+NOU3_MCU_MOTOR_FULL
static void motor_write(uint32_t index, int32_t value, int brake)
{
    uint32_t magnitude = (uint32_t)(value < 0 ? -value : value);
    if (magnitude > NOU3_MCU_MOTOR_FULL)
        magnitude = NOU3_MCU_MOTOR_FULL;
    // Scale to timer counts; +1 so full scale really reaches PWM_PERIOD.
    uint32_t duty = ((magnitude + 1u) * PWM_PERIOD) >> 15;

    volatile uint32_t *drive = value >= 0 ? motor_plus[index] : motor_minus[index];
    volatile uint32_t *other = value >= 0 ? motor_minus[index] : motor_plus[index];

    if (brake) {
        // Slow decay: both inputs high (brake) except while driving.
        *drive = PWM_PERIOD;
        *other = PWM_PERIOD - duty;
    } else {
        // Fast decay: both inputs low (coast) except while driving.
        *other = 0;
        *drive = duty;
    }
}

static void motors_coast(void)
{
    for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++)
        motor_write(i, 0, 0);
}

static void watchdog_init(void)
{
    // The watchdog runs from the 32.768 kHz internal oscillator, which on
    // this chip has to be switched on by hand first.
    RCC_CSR |= RCC_CSR_LSION;
    while ((RCC_CSR & RCC_CSR_LSIRDY) == 0) {
    }

    IWDG_KR = 0xCCCCu;  // start
    IWDG_KR = 0x5555u;  // unlock the settings
    IWDG_PR = 3u;       // divide by 32 -> about 1 kHz
    IWDG_RLR = 500u;    // about half a second
    // The new settings take a few slow-clock cycles to land. Do not wait
    // forever: the watchdog is already running with its (longer) defaults.
    for (uint32_t start = millis_now; IWDG_SR != 0 && (millis_now - start) < 50u;) {
    }
    IWDG_KR = 0xAAAAu;  // reload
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
    motors_init();
    link_init();
    watchdog_init();

    // Settings in force (defaults until the ESP32 says otherwise)
    uint32_t ledMode = NOU3_MCU_LED_BLINK;
    uint32_t blinkPeriodMs = 1000;
    uint32_t echo = 0;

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
        IWDG_KR = 0xAAAAu;

        // ---- receive: accept a command only if it was stable while copied
        uint32_t seq = link.command.seq;
        if ((seq & 1u) == 0 && seq != lastCommandSeq) {
            uint32_t mode = link.command.ledMode;
            uint32_t period = link.command.blinkPeriodMs;
            int32_t motor[NOU3_MCU_MOTORS];
            for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++)
                motor[i] = link.command.motor[i];
            uint32_t brakeMask = link.command.brakeMask;
            uint32_t newEcho = link.command.echo;

            if (link.command.seq == seq) {
                ledMode = mode;
                blinkPeriodMs = period < 2 ? 2 : period;
                echo = newEcho;
                for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++)
                    motor_write(i, motor[i], (brakeMask >> i) & 1u);
                lastCommandSeq = seq;
                lastCommandMs = now;
                commandCount++;
                hostAlive = 1;
            }
        }
        if (hostAlive && (now - lastCommandMs) > NOU3_MCU_HOST_TIMEOUT_MS) {
            // The ESP32 went quiet: release the motors until it comes back.
            hostAlive = 0;
            motors_coast();
        }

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
            s->echo = echo;
            s->seq = ++statusSeq[n];  // even: complete

            link.statusIndex = n;
        }
    }
}
