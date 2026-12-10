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
//   Status:   service() reads the PY32's status block; getStatus() and
//             getPosition() return the latest copy.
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

    // Closed-loop control, run by the PY32 1000 times a second. Needs an
    // encoder on the port and gains set first (all gains start at 0, which
    // produces no output). Output is on the -1..1 scale of setMotor(),
    // speeds are encoder counts/second, positions encoder counts.
    //
    //   velocity: output = kF * target + kP * error + kI * (error summed over time)
    //   position: output = kP * error + kI * (error summed over time) - kD * speed
    //
    // Calling setMotor() or stopMotors() returns the motor to direct output.
    void setVelocityGains(uint8_t index, float kP, float kI, float kF);
    void setPositionGains(uint8_t index, float kP, float kI, float kD);
    void setVelocity(uint8_t index, float countsPerSecond);
    void setPosition(uint8_t index, int32_t counts);  // same zero as getPosition()

    // Measured speed in counts/second, smoothed over about 30 ms.
    float getVelocity(uint8_t index);

    // Directions, index 0-3. Both can be set at any time, before begin() too.
    //
    // setMotorInverted() swaps which way a positive output (or a positive
    // velocity, or an increasing position) turns the motor. It does not
    // touch the encoder.
    //
    // setEncoderInverted() swaps which way the encoder counts. The position
    // does not jump; it just counts the other way from then on. The closed-
    // loop modes need a positive output to count UP, so set this (or clear
    // it) if setMotor(index, 0.5) makes getPosition() go down.
    void setMotorInverted(uint8_t index, bool inverted);
    void setEncoderInverted(uint8_t index, bool inverted);

    // True when the firmware stopped this motor because closed-loop control
    // was running away: it kept pushing one way while the encoder showed the
    // motor going the other. That means the encoder counts down for a
    // positive output - fix it with setEncoderInverted(). The motor stays
    // braked until setMotor() or stopMotors() is called for it, or one of
    // its directions is changed.
    bool controlFault(uint8_t index);

    void setLed(uint32_t ledMode, uint32_t blinkPeriodMs = 1000);
    // A word the firmware hands straight back in status.echo.
    void setEcho(uint32_t value);

    // Latest status read from the MCU. False until the first one arrives.
    bool getStatus(NoU3_McuStatus &status);

    // Encoder position for motor index 0-3, in counts (4 per encoder cycle),
    // relative to the last resetPosition(). It counts up while the motor is
    // driven with a positive output. The value is as fresh as the last
    // status read, and it carries on across a PY32 watchdog restart.
    int32_t getPosition(uint8_t index);
    void resetPosition(uint8_t index);

    // Current for motor index 0-3, in amps, as fresh as the last status read.
    //
    // getShuntCurrent() is what the shunt resistor sees averaged over the
    // whole PWM cycle: the current this motor is drawing from the battery.
    //
    // getMotorCurrent() is the current through the motor while it is being
    // driven (the shunt current divided by the output being applied), which is
    // what tracks torque and shows a stall. It is 0 when the output is 0,
    // because nothing flows through the shunt then.
    float getShuntCurrent(uint8_t index);
    float getMotorCurrent(uint8_t index);

    // How often service() re-reads the status. Encoders want it fast;
    // without them a slow refresh saves ESP32 time.
    void setStatusInterval(uint32_t ms) { _statusIntervalMs = ms; }

    // Link upkeep: sends the command when it has changed (and every
    // COMMAND_REFRESH_MS as a heartbeat) and re-reads the status at the
    // status interval. Returns false if an SWD access failed.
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
    static const uint32_t STATUS_INTERVAL_IDLE_MS = 50;
    static const uint32_t STATUS_INTERVAL_ENCODER_MS = 10;  // also used for current sensing

  private:
    bool fail(const char *message);
    bool prepareFlash();
    bool writeCommand(NoU3_McuCommand &command);
    bool writeConfig(NoU3_McuConfig &config);
    void setMode(uint8_t index, uint32_t mode);
    void setInvertBit(uint32_t bit, bool on);
    void refreshPositionTarget(uint8_t index);
    bool readStatus(NoU3_McuStatus &status);

    uint8_t _pinSwclk;
    uint8_t _pinSwdio;
    bool _ready = false;
    bool _flashed = false;
    const char *_error = "";
    uint32_t _fwVersion = 0;

    // Guards everything from here down to the "only touched by service()"
    // block.
    portMUX_TYPE _lock = portMUX_INITIALIZER_UNLOCKED;
    NoU3_McuCommand _command = {0, NOU3_MCU_LED_BLINK, 1000, {0, 0, 0, 0}, 0, 0, 0};
    NoU3_McuConfig _config = {};
    bool _configChanged = false;
    // Position targets as the sketch gave them (relative to resetPosition()).
    int32_t _positionTarget[NOU3_MCU_MOTORS] = {0, 0, 0, 0};
    bool _commandChanged = false;
    NoU3_McuStatus _status = {};
    bool _haveStatus = false;
    // position reported = _positionBase + status.position - _positionZero.
    // Base absorbs the counts from before a PY32 restart; zero is where
    // resetPosition() was last called.
    int32_t _positionBase[NOU3_MCU_MOTORS] = {0, 0, 0, 0};
    int32_t _positionZero[NOU3_MCU_MOTORS] = {0, 0, 0, 0};
    volatile uint32_t _statusIntervalMs = STATUS_INTERVAL_IDLE_MS;

    // Only touched by service()
    uint32_t _seq = 0;
    uint32_t _configSeq = 0;
    uint32_t _lastCommandMs = 0;
    uint32_t _lastStatusMs = 0;
    uint32_t _failuresInARow = 0;
    uint32_t _linkErrors = 0;
    uint32_t _mcuResets = 0;
};
