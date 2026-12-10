// NoU3.7 motor MCU firmware (PY32F030K28, Cortex-M0+).
//
// Drives four DC motor ports through two HR8833 dual H-bridges, counts their
// four quadrature encoders, measures their current, can hold a speed or a
// position on each one, blinks the yellow LED on PA4, and exchanges data
// with the ESP32-S3 through the shared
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

#define FW_VERSION 8u

#define REG(addr) (*(volatile uint32_t *)(addr))

#define RCC_CR        REG(0x40021000u)
#define RCC_ICSCR     REG(0x40021004u)
#define RCC_IOPENR    REG(0x40021034u)
#define RCC_AHBRSTR   REG(0x40021028u)
#define RCC_APBRSTR2  REG(0x40021030u)
#define RCC_AHBENR    REG(0x40021038u)
#define RCC_APBENR1   REG(0x4002103Cu)
#define RCC_APBENR2   REG(0x40021040u)
#define RCC_CSR       REG(0x40021060u)
#define GPIOA_BASE    0x50000000u
#define GPIOB_BASE    0x50000400u
#define GPIOF_BASE    0x50001400u
#define GPIOA_MODER   REG(GPIOA_BASE)
#define GPIOA_BSRR    REG(GPIOA_BASE + 0x18u)
#define GPIO_PUPDR    0x0Cu
#define GPIO_IDR      0x10u
#define EXTI_RTSR     REG(0x40021800u)
#define EXTI_FTSR     REG(0x40021804u)
#define EXTI_PR       REG(0x4002180Cu)
#define EXTI_EXTICR   ((volatile uint32_t *)0x40021860u)
#define EXTI_IMR      REG(0x40021880u)
#define NVIC_ISER     REG(0xE000E100u)
#define SYSCFG_CFGR3  REG(0x4001001Cu)
#define ADC_ISR       REG(0x40012400u)
#define ADC_CR        REG(0x40012408u)
#define ADC_CFGR1     REG(0x4001240Cu)
#define ADC_CFGR2     REG(0x40012410u)
#define ADC_SMPR      REG(0x40012414u)
#define ADC_CHSELR    REG(0x40012428u)
#define ADC_DR_ADDR   0x40012440u
#define DMA1_CH1_CCR   REG(0x40020008u)
#define DMA1_CH1_CNDTR REG(0x4002000Cu)
#define DMA1_CH1_CPAR  REG(0x40020010u)
#define DMA1_CH1_CMAR  REG(0x40020014u)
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
#define RCC_APBENR2_SYSCFGEN (1u << 0)
#define RCC_APBENR2_TIM1EN   (1u << 11)
#define RCC_APBENR2_ADCEN    (1u << 20)
#define RCC_AHBENR_DMAEN      (1u << 0)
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

// What each motor is being driven with right now, for the status block.
static int16_t motor_output[NOU3_MCU_MOTORS];
static uint8_t motor_brake[NOU3_MCU_MOTORS];

// Direction settings from the ESP32, NOU3_MCU_INVERT_*. Read by the encoder
// interrupts, written only as one whole word.
static volatile uint32_t invert_mask;

// value: -NOU3_MCU_MOTOR_FULL..+NOU3_MCU_MOTOR_FULL
static void motor_write(uint32_t index, int32_t value, int brake)
{
    uint32_t magnitude = (uint32_t)(value < 0 ? -value : value);
    if (magnitude > NOU3_MCU_MOTOR_FULL)
        magnitude = NOU3_MCU_MOTOR_FULL;
    motor_output[index] = (int16_t)(value < 0 ? -(int32_t)magnitude : (int32_t)magnitude);
    motor_brake[index] = (uint8_t)(brake != 0);
    if (invert_mask & NOU3_MCU_INVERT_MOTOR(index))
        value = -value;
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

// ---- Encoders
//
// One quadrature encoder per motor port, decoded in software from pin-change
// interrupts on both channels (4 counts per encoder cycle):
//   encoder 0 (port 1/5): A PF0,  B PF1
//   encoder 1 (port 2/6): A PA15, B PB7
//   encoder 2 (port 3/7): A PA10, B PA12
//   encoder 3 (port 4/8): A PB2,  B PA9
// Every pin has its own interrupt line number, so there are no clashes.

#define ENC_LINES_0_1   ((1u << 0) | (1u << 1))
#define ENC_LINES_2_3   (1u << 2)
#define ENC_LINES_4_15  ((1u << 7) | (1u << 9) | (1u << 10) | (1u << 12) | (1u << 15))

static volatile int32_t enc_position[NOU3_MCU_MOTORS];
static uint8_t enc_state[NOU3_MCU_MOTORS];

// Current (A << 1) | B for one encoder
static uint32_t enc_read(uint32_t index)
{
    uint32_t a = REG(GPIOA_BASE + GPIO_IDR);
    uint32_t b = REG(GPIOB_BASE + GPIO_IDR);
    switch (index) {
    case 0: {
        uint32_t f = REG(GPIOF_BASE + GPIO_IDR);
        return ((f << 1) & 2u) | ((f >> 1) & 1u);
    }
    case 1:
        return ((a >> 14) & 2u) | ((b >> 7) & 1u);
    case 2:
        return ((a >> 9) & 2u) | ((a >> 12) & 1u);
    default:
        return ((b >> 1) & 2u) | ((a >> 9) & 1u);
    }
}

static void enc_update(uint32_t index)
{
    // Indexed by (previous state << 2) | new state. 0 = no change, or both
    // channels changed at once (a missed edge; direction unknown).
    static const int8_t step[16] = {
         0, -1,  1,  0,
         1,  0,  0, -1,
        -1,  0,  0,  1,
         0,  1, -1,  0,
    };
    uint32_t state = enc_read(index);
    // Subtracted so that a positive motor output counts up with the motors
    // and cables Alfredo sells (measured on the NoU3.7 prototype). Inverting
    // here, per count, means changing the setting never jumps the position.
    int32_t moved = step[(enc_state[index] << 2) | state];
    if (invert_mask & NOU3_MCU_INVERT_ENCODER(index))
        enc_position[index] += moved;
    else
        enc_position[index] -= moved;
    enc_state[index] = (uint8_t)state;
}

// The pending flags are cleared BEFORE the pins are read, so an edge that
// arrives during the handler raises the interrupt again instead of being lost.
void EXTI0_1_IRQHandler(void)
{
    EXTI_PR = ENC_LINES_0_1;
    enc_update(0);
}

void EXTI2_3_IRQHandler(void)
{
    EXTI_PR = ENC_LINES_2_3;
    enc_update(3);
}

void EXTI4_15_IRQHandler(void)
{
    EXTI_PR = ENC_LINES_4_15;
    enc_update(1);
    enc_update(2);
    enc_update(3);
}

static void pin_input_pullup(uint32_t gpio, uint32_t pin)
{
    REG(gpio + GPIO_PUPDR) = (REG(gpio + GPIO_PUPDR) & ~(3u << (pin * 2u))) | (1u << (pin * 2u));
    REG(gpio) &= ~(3u << (pin * 2u));
}

// Route interrupt line `line` to a port: 0 = PA, 1 = PB, 2 = PF.
static void exti_select(uint32_t line, uint32_t port)
{
    uint32_t shift = (line % 4u) * 8u;
    EXTI_EXTICR[line / 4u] = (EXTI_EXTICR[line / 4u] & ~(3u << shift)) | (port << shift);
}

static void encoders_init(void)
{
    // GPIO clocks are already on (motors_init).
    pin_input_pullup(GPIOF_BASE, 0);  exti_select(0, 2);
    pin_input_pullup(GPIOF_BASE, 1);  exti_select(1, 2);
    pin_input_pullup(GPIOA_BASE, 15); exti_select(15, 0);
    pin_input_pullup(GPIOB_BASE, 7);  exti_select(7, 1);
    pin_input_pullup(GPIOA_BASE, 10); exti_select(10, 0);
    pin_input_pullup(GPIOA_BASE, 12); exti_select(12, 0);
    pin_input_pullup(GPIOB_BASE, 2);  exti_select(2, 1);
    pin_input_pullup(GPIOA_BASE, 9);  exti_select(9, 0);

    for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++) {
        enc_position[i] = 0;
        enc_state[i] = (uint8_t)enc_read(i);
    }

    uint32_t lines = ENC_LINES_0_1 | ENC_LINES_2_3 | ENC_LINES_4_15;
    EXTI_RTSR |= lines;  // both edges
    EXTI_FTSR |= lines;
    EXTI_PR = lines;
    EXTI_IMR |= lines;
    NVIC_ISER = (1u << 5) | (1u << 6) | (1u << 7);
}

// ---- Current sensing
//
// Each H-bridge returns its motor current to ground through a 0.1 ohm shunt,
// but only while it is driving - during the off part of a PWM cycle the
// current circulates without passing through the shunt. So the shunt voltage
// is a pulse train at the PWM frequency, and a single reading means nothing.
//
// The ADC therefore free-runs over the four shunt pins, with DMA filling a
// ring buffer. One scan of four channels takes 256 CPU clocks and a PWM
// cycle is 1000, so successive scans land on different points of the cycle
// and the pattern repeats exactly every 125 scans (32 PWM cycles). Adding up
// any 125 consecutive scans therefore averages each channel evenly over the
// whole PWM cycle, with no synchronisation needed.
//
// Scan order is by ADC channel number: PA0 (motor 1), PA1 (motor 0),
// PA7 (motor 3), PB0 (motor 2).

#define ADC_CHANNELS 4u
static volatile uint16_t adc_ring[NOU3_MCU_SHUNT_SAMPLES * ADC_CHANNELS];
static const uint8_t adc_slot_motor[ADC_CHANNELS] = {1, 0, 3, 2};
static uint32_t shunt_zero[NOU3_MCU_MOTORS];

static void delay_ms(uint32_t ms)
{
    for (uint32_t start = millis_now; (millis_now - start) <= ms;) {
    }
}

// Sum of the last NOU3_MCU_SHUNT_SAMPLES readings of every motor's shunt.
static void shunt_sums(uint32_t sums[NOU3_MCU_MOTORS])
{
    for (uint32_t m = 0; m < NOU3_MCU_MOTORS; m++)
        sums[m] = 0;
    for (uint32_t i = 0; i < NOU3_MCU_SHUNT_SAMPLES * ADC_CHANNELS; i++)
        sums[adc_slot_motor[i % ADC_CHANNELS]] += adc_ring[i];
}

#define ADC_ISR_OVR   (1u << 4)
#define ADC_CR_ADEN   (1u << 0)
#define ADC_CR_ADSTART (1u << 2)
#define ADC_CR_ADSTP  (1u << 4)
#define DMA_CCR_ADC   ((1u << 10) | (1u << 8) | (1u << 7) | (1u << 5))  // 16-bit, memory increment, circular

// (Re)start the conversions with the DMA pointing at the start of the ring,
// so that slot 0 is the first channel of a scan.
static void current_sense_start(void)
{
    if (ADC_CR & ADC_CR_ADSTART) {
        ADC_CR = ADC_CR_ADSTP | ADC_CR_ADEN;
        for (uint32_t start = millis_now; (ADC_CR & ADC_CR_ADSTP) && (millis_now - start) < 5u;) {
        }
    }
    DMA1_CH1_CCR = DMA_CCR_ADC;  // disabled, so the count can be reloaded
    DMA1_CH1_CNDTR = NOU3_MCU_SHUNT_SAMPLES * ADC_CHANNELS;
    DMA1_CH1_CCR = DMA_CCR_ADC | 1u;
    ADC_ISR = 0x1Fu;  // clear every flag, including overrun
    ADC_CR = ADC_CR_ADSTART | ADC_CR_ADEN;
}

static void current_sense_init(void)
{
    RCC_APBENR2 |= RCC_APBENR2_ADCEN | RCC_APBENR2_SYSCFGEN;
    RCC_AHBENR |= RCC_AHBENR_DMAEN;
    // The four pins are already in analog mode (the reset state).

    // Start from the power-on state. Found on the bench: after a warm reset
    // the ADC can still be converting with its old settings, and it then
    // ignores the configuration below. (Same bit positions as the enables.)
    RCC_APBRSTR2 |= RCC_APBENR2_ADCEN;
    RCC_AHBRSTR |= RCC_AHBENR_DMAEN;
    RCC_APBRSTR2 &= ~RCC_APBENR2_ADCEN;
    RCC_AHBRSTR &= ~RCC_AHBENR_DMAEN;

    // Route the ADC's DMA request to DMA channel 1. This is NOT reliably the
    // power-on default; without it the DMA never sees a request.
    SYSCFG_CFGR3 &= ~0x1Fu;

    ADC_CFGR2 = 2u << 28;  // ADC clock = 24 MHz / 4
    ADC_CR = 1u << 31;     // self-calibrate (ADC still disabled, DMA off)
    for (uint32_t start = millis_now; (ADC_CR & (1u << 31)) && (millis_now - start) < 20u;) {
    }
    delay_ms(1);

    ADC_SMPR = 0;          // 3.5 clock sample time -> 16 clocks per conversion
    ADC_CHSELR = (1u << 0) | (1u << 1) | (1u << 7) | (1u << 8);
    // Continuous conversion, circular DMA, and overwrite on overrun so a
    // missed sample cannot stall the stream (see shunt_check()).
    ADC_CFGR1 = (1u << 13) | (1u << 12) | (1u << 1) | (1u << 0);

    DMA1_CH1_CPAR = ADC_DR_ADDR;
    DMA1_CH1_CMAR = (uint32_t)adc_ring;

    ADC_CR = ADC_CR_ADEN;
    delay_ms(1);
    current_sense_start();

    // Motors are off right now: whatever the ADC reads is its zero.
    delay_ms(5);
    shunt_sums(shunt_zero);
}

// If the DMA ever misses a sample, every later sample lands one slot off and
// the four channels would be attributed to the wrong motors. The ADC flags
// that as an overrun; restart the stream to line it up again.
static void shunt_check(void)
{
    if (ADC_ISR & ADC_ISR_OVR)
        current_sense_start();
}

// ---- Closed-loop control
//
// Runs once per millisecond for every motor that is in velocity or position
// mode. All integer maths (this core has no FPU): gains are 16.16 fixed
// point, see NoU3_McuGains.

#define OUTPUT_FULL_Q16 ((int64_t)NOU3_MCU_MOTOR_FULL << 16)

static NoU3_McuGains gains[NOU3_MCU_MOTORS];
static uint8_t control_mode[NOU3_MCU_MOTORS];
static int32_t control_target[NOU3_MCU_MOTORS];
static int64_t control_integral[NOU3_MCU_MOTORS];  // output units, Q16
static int32_t velocity_last_position[NOU3_MCU_MOTORS];
static int32_t velocity_q8[NOU3_MCU_MOTORS];       // counts/second * 256

// Runaway guard, see NOU3_MCU_GUARD_OUTPUT in the link header.
static uint32_t control_fault;                       // bit n: motor n tripped
static uint16_t guard_ms[NOU3_MCU_MOTORS];           // how long it has looked wrong
static int32_t guard_start_speed[NOU3_MCU_MOTORS];   // speed when that began

// Speed estimate: counts moved in the last millisecond, scaled to
// counts/second and run through a low-pass filter (time constant 32 ms).
// One count per millisecond is 1000 counts/second, so the raw figure is far
// too coarse to use directly.
static void velocity_update(void)
{
    for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++) {
        int32_t position = enc_position[i];
        int32_t moved = position - velocity_last_position[i];
        velocity_last_position[i] = position;
        velocity_q8[i] += (moved * 256000 - velocity_q8[i]) >> 5;
    }
}

static void control_set(uint32_t index, uint32_t mode, int32_t target)
{
    if (control_mode[index] != mode)
        control_integral[index] = 0;  // do not carry wind-up into a new mode
    control_mode[index] = (uint8_t)mode;
    control_target[index] = target;
    if (mode == NOU3_MCU_MODE_OUTPUT) {
        // A direct output is how the sketch acknowledges a guard fault.
        control_fault &= ~(1u << index);
        guard_ms[index] = 0;
    }
}

// Returns 1 if motor `index` has been pushing hard one way while moving the
// other, and not slowing, for NOU3_MCU_GUARD_MS: the feedback has the wrong
// sign. An ordinary reversal looks the same at first, but there the motor is
// slowing down, so the check starts over instead of tripping.
static int guard_check(uint32_t index, int32_t output, int32_t speed)
{
    int32_t magnitude = speed < 0 ? -speed : speed;
    int wrong = (output >= NOU3_MCU_GUARD_OUTPUT && speed < -NOU3_MCU_GUARD_SPEED) ||
                (output <= -NOU3_MCU_GUARD_OUTPUT && speed > NOU3_MCU_GUARD_SPEED);
    if (!wrong) {
        guard_ms[index] = 0;
        return 0;
    }
    if (guard_ms[index] == 0)
        guard_start_speed[index] = magnitude;
    if (++guard_ms[index] < NOU3_MCU_GUARD_MS)
        return 0;
    guard_ms[index] = 0;
    return magnitude * 4 >= guard_start_speed[index] * 3;
}

static void control_stop_all(void)
{
    for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++)
        control_set(i, NOU3_MCU_MODE_OUTPUT, 0);
}

static void control_update(void)
{
    for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++) {
        const NoU3_McuGains *g = &gains[i];
        int32_t speed = velocity_q8[i] >> 8;
        int64_t output;
        int64_t integralStep;

        if (control_mode[i] == NOU3_MCU_MODE_VELOCITY) {
            int32_t error = control_target[i] - speed;
            integralStep = (int64_t)g->velocityI * error;
            output = (int64_t)g->velocityF * control_target[i] + (int64_t)g->velocityP * error;
        } else if (control_mode[i] == NOU3_MCU_MODE_POSITION) {
            int32_t error = control_target[i] - enc_position[i];
            integralStep = (int64_t)g->positionI * error;
            output = (int64_t)g->positionP * error - (int64_t)g->positionD * speed;
        } else {
            continue;
        }

        if (control_fault & (1u << i)) {
            motor_write(i, 0, 1);  // tripped: hold it braked
            continue;
        }

        // Anti-wind-up: while the other terms already ask for full output
        // (the middle of a long move), the integral can add nothing, so it
        // is frozen instead of piling up and causing overshoot later. It
        // also may never grow past what the output can deliver.
        if (output < OUTPUT_FULL_Q16 && output > -OUTPUT_FULL_Q16)
            control_integral[i] += integralStep;
        if (control_integral[i] > OUTPUT_FULL_Q16)
            control_integral[i] = OUTPUT_FULL_Q16;
        if (control_integral[i] < -OUTPUT_FULL_Q16)
            control_integral[i] = -OUTPUT_FULL_Q16;

        output += control_integral[i];
        if (output > OUTPUT_FULL_Q16)
            output = OUTPUT_FULL_Q16;
        if (output < -OUTPUT_FULL_Q16)
            output = -OUTPUT_FULL_Q16;

        if (guard_check(i, (int32_t)(output >> 16), speed)) {
            control_fault |= 1u << i;
            control_integral[i] = 0;
            motor_write(i, 0, 1);
            continue;
        }

        // Always slow decay: it responds in proportion to the output, where
        // fast decay has a wide dead zone that a controller would fight.
        motor_write(i, (int32_t)(output >> 16), 1);
    }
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
    encoders_init();
    current_sense_init();
    link_init();
    watchdog_init();

    // Settings in force (defaults until the ESP32 says otherwise)
    uint32_t ledMode = NOU3_MCU_LED_BLINK;
    uint32_t blinkPeriodMs = 1000;
    uint32_t echo = 0;

    uint32_t lastConfigSeq = 0;
    uint32_t lastControlMs = 0;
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
            uint32_t modes = link.command.modes;
            uint32_t newEcho = link.command.echo;

            if (link.command.seq == seq) {
                ledMode = mode;
                blinkPeriodMs = period < 2 ? 2 : period;
                echo = newEcho;
                for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++) {
                    uint32_t motorMode = (modes >> (i * 2u)) & 3u;
                    if (motorMode == NOU3_MCU_MODE_VELOCITY || motorMode == NOU3_MCU_MODE_POSITION) {
                        control_set(i, motorMode, motor[i]);  // control_update() drives it
                    } else {
                        control_set(i, NOU3_MCU_MODE_OUTPUT, 0);
                        motor_write(i, motor[i], (brakeMask >> i) & 1u);
                    }
                }
                lastCommandSeq = seq;
                lastCommandMs = now;
                commandCount++;
                hostAlive = 1;
            }
        }
        if (hostAlive && (now - lastCommandMs) > NOU3_MCU_HOST_TIMEOUT_MS) {
            // The ESP32 went quiet: release the motors until it comes back.
            hostAlive = 0;
            control_stop_all();
            motors_coast();
        }

        // ---- gains and directions: same stable-copy rule as the command block
        uint32_t configSeq = link.config.seq;
        if ((configSeq & 1u) == 0 && configSeq != lastConfigSeq) {
            NoU3_McuGains incoming[NOU3_MCU_MOTORS];
            volatile uint32_t *src = (volatile uint32_t *)link.config.gains;
            uint32_t *dst = (uint32_t *)incoming;
            for (uint32_t i = 0; i < NOU3_MCU_WORDS(NoU3_McuGains) * NOU3_MCU_MOTORS; i++)
                dst[i] = src[i];
            uint32_t invert = link.config.invert;
            if (link.config.seq == configSeq) {
                for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++)
                    gains[i] = incoming[i];
                if (invert != invert_mask) {
                    invert_mask = invert;
                    // A new direction is a fresh start for the guard, and
                    // direct outputs have to be re-applied the new way round.
                    control_fault = 0;
                    for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++) {
                        guard_ms[i] = 0;
                        control_integral[i] = 0;
                        if (control_mode[i] == NOU3_MCU_MODE_OUTPUT)
                            motor_write(i, motor_output[i], motor_brake[i]);
                    }
                }
                lastConfigSeq = configSeq;
            }
        }

        // ---- once per millisecond: speed estimate, then the control loops
        if (now != lastControlMs) {
            lastControlMs = now;
            velocity_update();
            control_update();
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
            uint32_t shunt[NOU3_MCU_MOTORS];
            shunt_check();
            shunt_sums(shunt);

            s->seq = ++statusSeq[n];  // odd: write in progress
            s->uptimeMs = now;
            s->loopCount = loopCount;
            s->commandCount = commandCount;
            s->flags = (hostAlive ? NOU3_MCU_FLAG_HOST_ALIVE : 0) |
                       (ledOn ? NOU3_MCU_FLAG_LED_ON : 0) |
                       (control_fault * NOU3_MCU_FLAG_FAULT(0));
            s->echo = echo;
            for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++) {
                s->position[i] = enc_position[i];
                s->velocity[i] = velocity_q8[i] >> 8;
                s->output[i] = motor_output[i];
                s->shunt[i] = shunt[i] > shunt_zero[i] ? shunt[i] - shunt_zero[i] : 0;
            }
            s->seq = ++statusSeq[n];  // even: complete

            link.statusIndex = n;
        }
    }
}
