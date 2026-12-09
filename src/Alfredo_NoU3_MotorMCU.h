#pragma once

// One PY32F030 motor MCU on the NoU3.7.
//
// The NoU3.7 replaces the PCA9685 PWM chip with two PY32F030 microcontrollers
// ("MCU A" drives motor ports 1-4, "MCU B" drives 5-8). Each is connected to
// the ESP32-S3 by its SWD pins only, so this class does three jobs over SWD:
//
//   1. Program:  the PY32 firmware is embedded in this library
//                (Alfredo_NoU3_MotorMCU_firmware.h). begin() compares it with
//                what is in the chip and re-flashes when they differ, so a
//                library update updates the PY32s on the next boot.
//   2. Send:     writeCommand() / setLed() write the command block in PY32 RAM.
//   3. Receive:  readStatus() reads a consistent snapshot of the status block.
//
// The block layout is in Alfredo_NoU3_MotorMCU_link.h.
//
// Not thread safe: call it from one task at a time.

#include <Arduino.h>

#include "Alfredo_NoU3_MotorMCU_link.h"
#include "Alfredo_NoU3_SWD.h"

class NoU3_MotorMCU {
  public:
    NoU3_MotorMCU(uint8_t pinSwclk, uint8_t pinSwdio);

    // Connect, update the firmware if needed, and start it. The chip must
    // already be out of reset (NoU3.begin() pulses the shared reset line).
    // Returns true when the firmware is running and the link is up.
    bool begin();

    // True once begin() has succeeded.
    bool isReady() const { return _ready; }
    // True if begin() had to program the chip.
    bool wasFlashed() const { return _flashed; }
    // Why the last operation failed, or "" if it did not.
    const char *lastError() const { return _error; }

    // Firmware version reported by the running firmware.
    uint32_t firmwareVersion() const { return _fwVersion; }

    // Send a command. The seq field is managed here; whatever is passed in
    // it is ignored.
    bool writeCommand(const NoU3_McuCommand &command);
    // Read the latest status snapshot.
    bool readStatus(NoU3_McuStatus &status);

    // Convenience wrappers around writeCommand(). They resend the last
    // command with one field changed.
    bool setLed(uint32_t ledMode, uint32_t blinkPeriodMs = 1000);
    bool setData(uint32_t d0, uint32_t d1 = 0, uint32_t d2 = 0, uint32_t d3 = 0);

    // Lower-level steps, used by begin().
    bool firmwareIsCurrent();
    bool flashFirmware();
    bool start();

    // Direct access to the debug port, for diagnostics.
    NoU3_SWD swd;

  private:
    bool fail(const char *message);
    bool prepareFlash();

    uint8_t _pinSwclk;
    uint8_t _pinSwdio;
    bool _ready = false;
    bool _flashed = false;
    const char *_error = "";
    uint32_t _fwVersion = 0;
    NoU3_McuCommand _command = {0, NOU3_MCU_LED_BLINK, 1000, {0, 0, 0, 0}};
};
