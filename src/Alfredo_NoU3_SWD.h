#pragma once

// Bit-banged ARM Serial Wire Debug (SWD) host for the ESP32-S3.
//
// On the NoU3.7 each PY32F030 motor MCU is wired to the ESP32-S3 by its two
// SWD pins only. This class is the transport for everything that crosses
// those wires: programming the PY32's flash, and reading/writing its RAM
// while its firmware runs (see Alfredo_NoU3_MotorMCU.h).
//
// It implements just what a Cortex-M0+ needs: the SW-DP, one MEM-AP, 32-bit
// memory access, and the core debug registers (halt/run/reset, core register
// access). SWD is clocked by the host and has no timing requirements on the
// host side, so being preempted mid-transfer is harmless.

#include <Arduino.h>

class NoU3_SWD {
  public:
    // Both pins must be GPIO 0-31.
    void begin(uint8_t pinClk, uint8_t pinDio);

    // Stop driving the pins (both become inputs).
    void end();

    // Wake the debug port: line reset, JTAG-to-SWD switch, read the ID,
    // power up the debug domain and set up the memory access port. Does not
    // disturb a running core. Returns false if no target answers.
    bool connect();

    // Debug port ID read by the last successful connect() (0x0BC11477 for a
    // Cortex-M0+).
    uint32_t idcode() const { return _idcode; }

    // 32-bit memory access. Addresses must be word aligned.
    bool readMem32(uint32_t addr, uint32_t &value);
    bool writeMem32(uint32_t addr, uint32_t value);
    bool readBlock32(uint32_t addr, uint32_t *buffer, size_t words);
    bool writeBlock32(uint32_t addr, const uint32_t *buffer, size_t words);

    // Memory accesses are buffered by the debug port, so a failed one only
    // shows up as an error flag afterwards. By default every call above
    // checks that flag before returning. For a burst of accesses, turn the
    // automatic check off, do them all, then call checkErrors() once.
    void setAutoCheck(bool enabled) { _autoCheck = enabled; }
    bool checkErrors();

    // Core control.
    bool halt();
    bool isHalted(bool &halted);
    bool waitHalted(uint32_t timeoutMs);
    // Reset the core (not the debug port) and stop it before it executes
    // anything. Falls back to a plain halt if the reset catch does not work.
    bool resetAndHalt();
    // Reset the core, let it run, and switch halting debug back off.
    bool resetAndRun();
    // Resume from a halt, keeping halting debug enabled (so a BKPT halts).
    bool resume();

    // Core registers, only valid while halted. 0-12 = r0-r12, 13 = sp,
    // 14 = lr, 15 = pc, 16 = xPSR.
    bool readCoreRegister(uint8_t reg, uint32_t &value);
    bool writeCoreRegister(uint8_t reg, uint32_t value);

    // Half-period delay in busy-loop iterations. 0 is as fast as the ESP32
    // can toggle the pins. The default was error-free on the NoU3.7 with
    // margin either side (0 and 20 both work).
    void setClockDelay(uint16_t loops) { _delayLoops = loops; }

  private:
    enum : uint8_t { ACK_OK = 1, ACK_WAIT = 2, ACK_FAULT = 4 };

    // Debug port registers (address, used with ap = false)
    enum : uint8_t { DP_IDCODE = 0x0, DP_ABORT = 0x0, DP_CTRLSTAT = 0x4, DP_SELECT = 0x8, DP_RDBUFF = 0xC };
    // Memory access port registers (ap = true)
    enum : uint8_t { AP_CSW = 0x0, AP_TAR = 0x4, AP_DRW = 0xC };

    void clockDelay();
    void writeBits(uint32_t value, uint8_t count);
    uint32_t readBits(uint8_t count);
    void lineReset();

    uint8_t transferOnce(uint8_t request, bool read, uint32_t &data);
    bool transfer(bool ap, bool read, uint8_t addr, uint32_t &data);
    bool readDP(uint8_t addr, uint32_t &value) { return transfer(false, true, addr, value); }
    bool writeDP(uint8_t addr, uint32_t value) { return transfer(false, false, addr, value); }
    bool readAP(uint8_t addr, uint32_t &value) { return transfer(true, true, addr, value); }
    bool writeAP(uint8_t addr, uint32_t value) { return transfer(true, false, addr, value); }

    uint32_t _clkMask = 0;
    uint32_t _dioMask = 0;
    uint8_t _pinClk = 0;
    uint8_t _pinDio = 0;
    uint16_t _delayLoops = 2;
    bool _autoCheck = true;
    uint32_t _idcode = 0;
};
