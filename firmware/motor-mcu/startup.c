// Vector table and reset code for the PY32F030 (Cortex-M0+).

#include <stdint.h>

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;

int main(void);
void SysTick_Handler(void);
void EXTI0_1_IRQHandler(void);
void EXTI2_3_IRQHandler(void);
void EXTI4_15_IRQHandler(void);

void Default_Handler(void)
{
    for (;;) {
    }
}

void Reset_Handler(void)
{
    uint32_t *src = &_sidata;
    for (uint32_t *dst = &_sdata; dst < &_edata;)
        *dst++ = *src++;
    for (uint32_t *dst = &_sbss; dst < &_ebss;)
        *dst++ = 0;

    main();
    for (;;) {
    }
}

typedef void (*Handler)(void);

// 16 core exceptions + 32 peripheral interrupts. The firmware header in
// main.c is linked immediately after this table, at 0x080000C0.
__attribute__((section(".vectors"), used))
const Handler vectors[48] = {
    (Handler)&_estack,   // initial stack pointer
    Reset_Handler,
    Default_Handler,     // NMI
    Default_Handler,     // HardFault
    0, 0, 0, 0, 0, 0, 0,
    Default_Handler,     // SVCall
    0, 0,
    Default_Handler,     // PendSV
    SysTick_Handler,
    [16 ... 20] = Default_Handler,
    EXTI0_1_IRQHandler,  // IRQ 5: pin-change lines 0-1
    EXTI2_3_IRQHandler,  // IRQ 6: lines 2-3
    EXTI4_15_IRQHandler, // IRQ 7: lines 4-15
    [24 ... 47] = Default_Handler,
};
