// Vector table and reset code for the PY32F030 (Cortex-M0+).

#include <stdint.h>

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;

int main(void);
void SysTick_Handler(void);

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
    [16 ... 47] = Default_Handler,
};
