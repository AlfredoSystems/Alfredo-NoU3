// Flash loader stub for the PY32F030.
//
// The ESP32 copies this into PY32 RAM over SWD and runs it to erase and
// program flash pages. Programming is done by code running on the PY32 itself
// (rather than by poking the flash registers over SWD) because Puya's
// sequence writes the 32 words of a page back to back with interrupts off,
// and that timing cannot be reproduced from a bit-banged debug link.
//
// Calling convention (set up by the ESP32 through the debug registers):
//   r0 = flash address of the FIRST page to write (page aligned)
//   r1 = RAM address of the data (pages * 128 bytes)
//   r2 = number of pages
//   sp = top of RAM, pc = stub_entry
// The stub ends on a BKPT with r0 = 0 on success, or the failing FLASH_SR
// value otherwise. Before it runs, the ESP32 has already unlocked the flash
// and loaded the factory erase/program timing values.
//
// Pages are written last-to-first so that page 0 and 1 (vector table and
// firmware header) go in last: an interrupted update leaves a header that
// does not match, and the next boot re-flashes.

#include <stdint.h>

#define FLASH_SR (*(volatile uint32_t *)0x40022010u)
#define FLASH_CR (*(volatile uint32_t *)0x40022014u)

#define SR_EOP     (1u << 0)
#define SR_WRPERR  (1u << 4)
#define SR_OPTVERR (1u << 15)
#define SR_BSY     (1u << 16)
#define SR_CLEAR   (SR_EOP | SR_WRPERR | SR_OPTVERR)

#define CR_PG      (1u << 0)
#define CR_PER     (1u << 1)
#define CR_PGSTRT  (1u << 19)

#define PAGE_WORDS 32u

uint32_t flash_pages(volatile uint32_t *dst, const uint32_t *src, uint32_t pages);

__attribute__((naked, section(".entry"), used))
void stub_entry(void)
{
    __asm__("cpsid i\n"
            "bl flash_pages\n"
            "bkpt #0\n");
}

uint32_t flash_pages(volatile uint32_t *dst, const uint32_t *src, uint32_t pages)
{
    while (pages--) {
        volatile uint32_t *d = dst + pages * PAGE_WORDS;
        const uint32_t *s = src + pages * PAGE_WORDS;

        // Erase the page: set PER, then write anything inside it.
        FLASH_SR = SR_CLEAR;
        FLASH_CR = CR_PER;
        *d = 0xFF;
        while (FLASH_SR & SR_BSY) {
        }
        FLASH_CR = 0;
        if (FLASH_SR & SR_WRPERR)
            return FLASH_SR | 0x80000000u;

        // Program it: 32 words, with PGSTRT set just before the last one.
        FLASH_SR = SR_CLEAR;
        FLASH_CR = CR_PG;
        for (uint32_t i = 0; i < PAGE_WORDS; i++) {
            d[i] = s[i];
            if (i == PAGE_WORDS - 2)
                FLASH_CR = CR_PG | CR_PGSTRT;
        }
        while (FLASH_SR & SR_BSY) {
        }
        FLASH_CR = 0;
        if (FLASH_SR & SR_WRPERR)
            return FLASH_SR | 0x80000000u;
    }
    return 0;
}
