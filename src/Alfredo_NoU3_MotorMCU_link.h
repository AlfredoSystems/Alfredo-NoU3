#pragma once

// Shared memory layout between the ESP32-S3 and the two PY32F030 motor MCUs
// on the NoU3.7. This header is plain C and is compiled into BOTH sides: the
// Arduino library (ESP32) and the PY32 firmware in firmware/motor-mcu/.
//
// There is no UART/I2C/SPI between the ESP32 and a PY32 - the only wires are
// that chip's SWD pins (plus a shared reset). So the link is a block of PY32
// RAM at a fixed address that the ESP32 reads and writes through the SWD debug
// port while the PY32 firmware keeps running (the same idea as SEGGER RTT).
//
// Every field is a 32-bit word: SWD memory access is word based, and a single
// word read/write is atomic from the firmware's point of view. Multi-word
// consistency is handled with sequence counters:
//
//   command (ESP32 -> PY32): the ESP32 makes command.seq odd, writes the
//     fields, then makes it even again. The firmware only accepts a command
//     when it reads the same even seq before and after copying it.
//
//   status (PY32 -> ESP32): the firmware alternates between two status
//     buffers and publishes the index of the finished one in statusIndex, so
//     the buffer the ESP32 is reading is not being rewritten underneath it.
//     Each buffer also carries its own seq (odd while being written) so the
//     ESP32 can prove the snapshot it read is consistent.
//
// Bump NOU3_MCU_LINK_VERSION whenever this layout changes. The firmware image
// is embedded in the library and re-flashed automatically when it differs, so
// the two sides can never disagree for longer than one boot.

#include <stdint.h>

#define NOU3_MCU_LINK_ADDR      0x20000000u  // start of PY32 RAM
#define NOU3_MCU_LINK_MAGIC     0x4C37554Eu  // bytes "NU7L" in memory
#define NOU3_MCU_LINK_VERSION   1u

// Firmware identity, stored in flash right after the 48-entry vector table.
#define NOU3_MCU_FW_HEADER_ADDR 0x080000C0u
#define NOU3_MCU_FW_MAGIC       0x4637554Eu  // bytes "NU7F" in memory

typedef struct {
    uint32_t magic;    // NOU3_MCU_FW_MAGIC
    uint32_t version;  // firmware version number
    uint32_t size;     // image size in bytes (filled in by build.py)
    uint32_t crc32;    // CRC-32 of the image with this field as 0 (build.py)
} NoU3_McuFwHeader;

// LED modes for NoU3_McuCommand.ledMode
#define NOU3_MCU_LED_OFF   0u
#define NOU3_MCU_LED_ON    1u
#define NOU3_MCU_LED_BLINK 2u

// ESP32 -> PY32
typedef struct {
    uint32_t seq;            // odd while the ESP32 is mid-write
    uint32_t ledMode;        // NOU3_MCU_LED_*
    uint32_t blinkPeriodMs;  // full on+off period in NOU3_MCU_LED_BLINK mode
    uint32_t data[4];        // free-form words, echoed back in status.echo
} NoU3_McuCommand;

// Bits in NoU3_McuStatus.flags
#define NOU3_MCU_FLAG_HOST_ALIVE 0x1u  // a command arrived in the last 500 ms
#define NOU3_MCU_FLAG_LED_ON     0x2u

// PY32 -> ESP32
typedef struct {
    uint32_t seq;            // odd while the firmware is mid-write
    uint32_t uptimeMs;       // milliseconds since the PY32 booted
    uint32_t loopCount;      // main loop iterations (shows the MCU is alive)
    uint32_t commandCount;   // commands accepted so far
    uint32_t flags;          // NOU3_MCU_FLAG_*
    uint32_t echo[4];        // copy of the last accepted command.data
} NoU3_McuStatus;

typedef struct {
    uint32_t magic;          // NOU3_MCU_LINK_MAGIC once the firmware is up
    uint32_t linkVersion;    // NOU3_MCU_LINK_VERSION
    uint32_t fwVersion;      // same as the flash header's version
    uint32_t statusIndex;    // which status[] buffer is complete (0 or 1)
    NoU3_McuCommand command;
    NoU3_McuStatus status[2];
} NoU3_McuLink;

#define NOU3_MCU_WORDS(type) (sizeof(type) / sizeof(uint32_t))
