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
#define NOU3_MCU_LINK_VERSION   7u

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

// Motor outputs. Each MCU drives 4 motor ports: index 0-3 is port 1-4 on
// MCU A and port 5-8 on MCU B.
#define NOU3_MCU_MOTORS          4u
#define NOU3_MCU_MOTOR_FULL      32767  // command value for 100 % duty

// The firmware coasts every motor when no command has arrived for this long,
// so the ESP32 must keep re-sending (the library's link task does).
#define NOU3_MCU_HOST_TIMEOUT_MS 250u

// Current sensing. Each motor port has a 0.1 ohm shunt between its H-bridge
// and ground, read by the PY32's 12-bit ADC (3.3 V full scale). The firmware
// adds up NOU3_MCU_SHUNT_SAMPLES readings spread evenly across the PWM cycle
// and subtracts the zero-current reading it took at boot.
#define NOU3_MCU_SHUNT_SAMPLES   125u
#define NOU3_MCU_SHUNT_OHMS      0.1f
// status.shunt[n] * this = average current through the shunt, in amps
#define NOU3_MCU_SHUNT_AMPS_PER_COUNT (3.3f / 4095.0f / NOU3_MCU_SHUNT_SAMPLES / NOU3_MCU_SHUNT_OHMS)

// Control modes, two bits per motor in NoU3_McuCommand.modes
// (motor n uses bits 2n and 2n+1). They decide what command.motor[n] means.
#define NOU3_MCU_MODE_OUTPUT   0u  // motor[n] is the output, +-NOU3_MCU_MOTOR_FULL
#define NOU3_MCU_MODE_VELOCITY 1u  // motor[n] is a target speed in counts/second
#define NOU3_MCU_MODE_POSITION 2u  // motor[n] is a target position in counts,
                                   // on the same scale as status.position[n]

// ESP32 -> PY32
typedef struct {
    uint32_t seq;            // odd while the ESP32 is mid-write
    uint32_t ledMode;        // NOU3_MCU_LED_*
    uint32_t blinkPeriodMs;  // full on+off period in NOU3_MCU_LED_BLINK mode
    int32_t motor[NOU3_MCU_MOTORS];  // output or target, see NOU3_MCU_MODE_*.
                             // A positive output makes the terminal marked +
                             // positive (negative with NOU3_MCU_INVERT_MOTOR).
    uint32_t brakeMask;      // bit n set: motor n brakes (slow decay) during
                             // the off part of the PWM cycle instead of coasting.
                             // Only used in NOU3_MCU_MODE_OUTPUT; the closed-
                             // loop modes always drive with slow decay.
    uint32_t modes;          // NOU3_MCU_MODE_* for each motor
    uint32_t echo;           // free-form word, returned in status.echo
} NoU3_McuCommand;

// Closed-loop gains, run by the firmware 1000 times a second.
//
//   velocity mode: output = kF * target + kP * error + sum(kI * error)
//                  with error = target - measured speed, in counts/second
//   position mode: output = kP * error + sum(kI * error) - kD * measured speed
//                  with error = target - position, in counts
//
// The numbers here are fixed point: (gain in output-units per count, where
// full output is NOU3_MCU_MOTOR_FULL) * 65536. The integral gains are per
// millisecond step. NoU3_MotorMCU converts from the friendlier units of its
// own API (output as -1..1, time in seconds).
typedef struct {
    int32_t velocityP;
    int32_t velocityI;
    int32_t velocityF;
    int32_t positionP;
    int32_t positionI;
    int32_t positionD;
} NoU3_McuGains;

// Bits in NoU3_McuConfig.invert, for motor n (0-3)
#define NOU3_MCU_INVERT_MOTOR(n)   (1u << (n))         // swap the motor's + and -
#define NOU3_MCU_INVERT_ENCODER(n) (1u << ((n) + 4u))  // count the other way

// Runaway guard. The closed-loop modes only work when a positive output makes
// the encoder count up. If it counts down instead (encoder wired the other
// way round, or only one of motor/encoder inverted) the loop pushes the wrong
// way harder and harder. The firmware spots that - at least
// NOU3_MCU_GUARD_OUTPUT applied while the motor moves the opposite way faster
// than NOU3_MCU_GUARD_SPEED, without slowing down, for NOU3_MCU_GUARD_MS -
// then brakes the motor and sets its fault flag. The fault lasts until the
// motor is given a direct output (NOU3_MCU_MODE_OUTPUT) or its direction
// settings change.
#define NOU3_MCU_GUARD_OUTPUT (NOU3_MCU_MOTOR_FULL / 4 * 3)
#define NOU3_MCU_GUARD_SPEED  100   // counts/second
#define NOU3_MCU_GUARD_MS     250u

// ESP32 -> PY32, written only when a setting changes. Same seq rule as the
// command block.
typedef struct {
    uint32_t seq;
    NoU3_McuGains gains[NOU3_MCU_MOTORS];
    uint32_t invert;         // NOU3_MCU_INVERT_*
} NoU3_McuConfig;

// Bits in NoU3_McuStatus.flags
#define NOU3_MCU_FLAG_HOST_ALIVE 0x1u  // commands are arriving; motors enabled
#define NOU3_MCU_FLAG_LED_ON     0x2u
#define NOU3_MCU_FLAG_FAULT(n)   (0x100u << (n))  // motor n: runaway guard tripped

// PY32 -> ESP32
typedef struct {
    uint32_t seq;            // odd while the firmware is mid-write
    uint32_t uptimeMs;       // milliseconds since the PY32 booted
    uint32_t loopCount;      // main loop iterations (shows the MCU is alive)
    uint32_t commandCount;   // commands accepted so far
    uint32_t flags;          // NOU3_MCU_FLAG_*
    uint32_t echo;           // copy of the last accepted command.echo
    int32_t position[NOU3_MCU_MOTORS];  // encoder counts since the PY32 booted
                             // (4 per encoder cycle). Should count up while
                             // the motor is driven with a positive output;
                             // NOU3_MCU_INVERT_ENCODER is there for when it
                             // does not
    uint32_t shunt[NOU3_MCU_MOTORS];    // shunt reading, averaged over whole
                             // PWM cycles; see NOU3_MCU_SHUNT_AMPS_PER_COUNT
    int32_t velocity[NOU3_MCU_MOTORS];  // encoder speed in counts/second,
                             // smoothed over roughly 30 ms
    int16_t output[NOU3_MCU_MOTORS];    // output being applied right now,
                             // +-NOU3_MCU_MOTOR_FULL, whatever the mode
                             // (before NOU3_MCU_INVERT_MOTOR)
} NoU3_McuStatus;

typedef struct {
    uint32_t magic;          // NOU3_MCU_LINK_MAGIC once the firmware is up
    uint32_t linkVersion;    // NOU3_MCU_LINK_VERSION
    uint32_t fwVersion;      // same as the flash header's version
    uint32_t statusIndex;    // which status[] buffer is complete (0 or 1)
    NoU3_McuCommand command;
    NoU3_McuConfig config;
    NoU3_McuStatus status[2];
} NoU3_McuLink;

#define NOU3_MCU_WORDS(type) (sizeof(type) / sizeof(uint32_t))
