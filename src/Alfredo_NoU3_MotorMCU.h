#pragma once

// One PY32F030 motor MCU on the NoU3.7.
//
// The NoU3.7 replaces the PCA9685 PWM chip with two PY32F030 microcontrollers
// ("MCU A" drives motor ports 1-4, "MCU B" drives 5-8). Each is connected to
// the ESP32-S3 by its SWD pins only, so this class does everything over SWD:
//
//   Program:  the PY32 firmware is embedded in this library
//             (Alfredo_NoU3_MotorMCU_firmware.h). begin() compares it with
//             what is in the chip and re-flashes when they differ, so a
//             library update updates the PY32s on the next boot.
//   Command:  setMotor() / setLed() / setEcho() change the command that
//             service() writes into PY32 RAM.
//   Status:   service() reads the PY32's status block; getStatus() returns
//             the latest copy.
//
// The block layout is in Alfredo_NoU3_MotorMCU_link.h.
//
// Threading: the setters and getStatus() only touch local copies and can be
// called from any task. All SWD traffic happens in begin() and service();
// after NoU3.begin() the library's link task is the only caller of service().
// The firmware coasts the motors if commands stop arriving, so service() has
// to keep running - which it does without any help from the sketch.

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

    // Motor output, index 0-3. output is -1..1; positive makes the terminal
    // marked + positive. With brake set the motor brakes during the off part
    // of each PWM cycle (and at 0) instead of coasting.
    void setMotor(uint8_t index, float output, bool brake = false);
    void stopMotors();

    void setLed(uint32_t ledMode, uint32_t blinkPeriodMs = 1000);
    // A word the firmware hands straight back in status.echo.
    void setEcho(uint32_t value);

    // Latest status read from the MCU. False until the first one arrives.
    bool getStatus(NoU3_McuStatus &status);

    // Link upkeep: sends the command when it has changed (and every
    // COMMAND_REFRESH_MS as a heartbeat) and re-reads the status every
    // STATUS_REFRESH_MS. Returns false if an SWD access failed.
    bool service();

    // SWD accesses that have failed since begin().
    uint32_t linkErrorCount() const { return _linkErrors; }
    // Times the PY32 was seen to have restarted on its own (watchdog).
    uint32_t mcuResetCount() const { return _mcuResets; }

    // Lower-level steps, used by begin().
    bool firmwareIsCurrent();
    bool flashFirmware();
    bool start();

    // Direct access to the debug port, for diagnostics.
    NoU3_SWD swd;

    static const uint32_t COMMAND_REFRESH_MS = 50;
    static const uint32_t STATUS_REFRESH_MS = 20;

  private:
    bool fail(const char *message);
    bool prepareFlash();
    bool writeCommand(NoU3_McuCommand &command);
    bool readStatus(NoU3_McuStatus &status);

    uint8_t _pinSwclk;
    uint8_t _pinSwdio;
    bool _ready = false;
    bool _flashed = false;
    const char *_error = "";
    uint32_t _fwVersion = 0;

    // Guards _command, _commandChanged, _status, _haveStatus.
    portMUX_TYPE _lock = portMUX_INITIALIZER_UNLOCKED;
    NoU3_McuCommand _command = {0, NOU3_MCU_LED_BLINK, 1000, {0, 0, 0, 0}, 0, 0};
    bool _commandChanged = false;
    NoU3_McuStatus _status = {0, 0, 0, 0, 0, 0};
    bool _haveStatus = false;

    // Only touched by service()
    uint32_t _seq = 0;
    uint32_t _lastCommandMs = 0;
    uint32_t _lastStatusMs = 0;
    uint32_t _failuresInARow = 0;
    uint32_t _linkErrors = 0;
    uint32_t _mcuResets = 0;
};
