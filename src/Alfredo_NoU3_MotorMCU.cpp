#include "Alfredo_NoU3_MotorMCU.h"

#include <stddef.h>

#include "Alfredo_NoU3_MotorMCU_firmware.h"

// ---- PY32F030 memory map (from Puya's py32f030x8.h)
static const uint32_t FLASH_BASE_ADDR = 0x08000000;
static const uint32_t RAM_BASE_ADDR = 0x20000000;
static const uint32_t RAM_TOP_ADDR = 0x20002000; // 8 KB

static const uint32_t RCC_ICSCR = 0x40021004;
static const uint32_t FLASH_KEYR = 0x40022008;
static const uint32_t FLASH_CR = 0x40022014;
static const uint32_t FLASH_TS0 = 0x40022100;
static const uint32_t FLASH_TS1 = 0x40022104;
static const uint32_t FLASH_TS2P = 0x40022108;
static const uint32_t FLASH_TPS3 = 0x4002210C;
static const uint32_t FLASH_TS3 = 0x40022110;
static const uint32_t FLASH_PERTPE = 0x40022114;
static const uint32_t FLASH_SMERTPE = 0x40022118;
static const uint32_t FLASH_PRGTPE = 0x4002211C;
static const uint32_t FLASH_PRETPE = 0x40022120;

static const uint32_t FLASH_KEY1 = 0x45670123;
static const uint32_t FLASH_KEY2 = 0xCDEF89AB;
static const uint32_t FLASH_CR_LOCK = 1u << 31;

// Factory-programmed flash erase/program timing, one 5-word set per internal
// oscillator frequency setting (4, 8, 16, 22.12, 24 MHz).
static const uint32_t FLASH_TIMING_TABLE = 0x1FFF0F1C;
static const uint32_t FLASH_TIMING_SET_BYTES = 20;

// ---- Flash loader stub (firmware/motor-mcu/flash_stub.c)
static const uint32_t PAGE_WORDS = 32; // 128-byte pages
static const uint32_t STUB_ADDR = RAM_BASE_ADDR;
static const uint32_t STUB_BUFFER_ADDR = RAM_BASE_ADDR + 0x400;
static const uint32_t STUB_BUFFER_PAGES = 8;
static const uint32_t XPSR_THUMB = 0x01000000;

static const size_t IMAGE_WORDS = sizeof(NOU3_MCU_FW_IMAGE) / sizeof(uint32_t);
static const size_t STUB_WORDS = sizeof(NOU3_MCU_FLASH_STUB) / sizeof(uint32_t);
static const size_t FW_HEADER_WORD = (NOU3_MCU_FW_HEADER_ADDR - FLASH_BASE_ADDR) / 4;

// ---- Link block addresses
static const uint32_t LINK_STATUS_INDEX = NOU3_MCU_LINK_ADDR + offsetof(NoU3_McuLink, statusIndex);
static const uint32_t LINK_COMMAND = NOU3_MCU_LINK_ADDR + offsetof(NoU3_McuLink, command);
static const uint32_t LINK_CONFIG = NOU3_MCU_LINK_ADDR + offsetof(NoU3_McuLink, config);
static const uint32_t LINK_STATUS = NOU3_MCU_LINK_ADDR + offsetof(NoU3_McuLink, status);

NoU3_MotorMCU::NoU3_MotorMCU(uint8_t pinSwclk, uint8_t pinSwdio)
    : _pinSwclk(pinSwclk), _pinSwdio(pinSwdio)
{
}

bool NoU3_MotorMCU::fail(const char *message)
{
    _error = message;
    _ready = false;
    return false;
}

bool NoU3_MotorMCU::begin()
{
    _ready = false;
    _flashed = false;
    _error = "";

    swd.begin(_pinSwclk, _pinSwdio);
    if (!swd.connect())
        return fail("no answer on SWD");

    bool current = firmwareIsCurrent();
    if (!current && !flashFirmware())
        return false;

    if (start())
        return true;

    // The header matched but the firmware did not come up - the flash
    // contents are not what the header claims. Program it once and retry.
    if (current && flashFirmware())
        return start();
    return false;
}

bool NoU3_MotorMCU::firmwareIsCurrent()
{
    uint32_t header[NOU3_MCU_WORDS(NoU3_McuFwHeader)];
    if (!swd.readBlock32(NOU3_MCU_FW_HEADER_ADDR, header, NOU3_MCU_WORDS(NoU3_McuFwHeader)))
        return false;
    for (size_t i = 0; i < NOU3_MCU_WORDS(NoU3_McuFwHeader); i++)
        if (header[i] != NOU3_MCU_FW_IMAGE[FW_HEADER_WORD + i])
            return false;
    return true;
}

// Unlock the flash and load the erase/program timing for the clock the chip
// is running from. Core must be halted.
bool NoU3_MotorMCU::prepareFlash()
{
    uint32_t cr = 0;
    if (!swd.readMem32(FLASH_CR, cr))
        return fail("flash: cannot read control register");
    if (cr & FLASH_CR_LOCK)
    {
        swd.writeMem32(FLASH_KEYR, FLASH_KEY1);
        swd.writeMem32(FLASH_KEYR, FLASH_KEY2);
        if (!swd.readMem32(FLASH_CR, cr) || (cr & FLASH_CR_LOCK))
            return fail("flash: unlock failed");
    }

    uint32_t icscr = 0;
    if (!swd.readMem32(RCC_ICSCR, icscr))
        return fail("flash: cannot read clock setting");
    uint32_t frequencySetting = (icscr >> 13) & 0x7;
    if (frequencySetting > 4)
        frequencySetting = 0;

    uint32_t t[5];
    if (!swd.readBlock32(FLASH_TIMING_TABLE + frequencySetting * FLASH_TIMING_SET_BYTES, t, 5))
        return fail("flash: cannot read timing calibration");
    if (t[0] == 0xFFFFFFFF || t[0] == 0)
        return fail("flash: timing calibration is blank");

    bool ok = swd.writeMem32(FLASH_TS0, t[0] & 0xFF) &&
              swd.writeMem32(FLASH_TS1, (t[0] >> 16) & 0x1FF) &&
              swd.writeMem32(FLASH_TS3, (t[0] >> 8) & 0xFF) &&
              swd.writeMem32(FLASH_TS2P, t[1] & 0xFF) &&
              swd.writeMem32(FLASH_TPS3, (t[1] >> 16) & 0x7FF) &&
              swd.writeMem32(FLASH_PERTPE, t[2] & 0x1FFFF) &&
              swd.writeMem32(FLASH_SMERTPE, t[3] & 0x1FFFF) &&
              swd.writeMem32(FLASH_PRGTPE, t[4] & 0xFFFF) &&
              swd.writeMem32(FLASH_PRETPE, (t[4] >> 16) & 0x3FFF);
    if (!ok)
        return fail("flash: cannot write timing registers");
    return true;
}

bool NoU3_MotorMCU::flashFirmware()
{
    _ready = false;

    if (!swd.resetAndHalt())
        return fail("flash: cannot halt the core");
    if (!prepareFlash())
        return false;
    if (!swd.writeBlock32(STUB_ADDR, NOU3_MCU_FLASH_STUB, STUB_WORDS))
        return fail("flash: cannot load the flash stub");

    // Hand the image to the stub a few pages at a time, last pages first, so
    // the firmware header is the final thing written (see flash_stub.c).
    size_t page = IMAGE_WORDS / PAGE_WORDS;
    while (page > 0)
    {
        size_t count = page < STUB_BUFFER_PAGES ? page : STUB_BUFFER_PAGES;
        page -= count;

        if (!swd.writeBlock32(STUB_BUFFER_ADDR, &NOU3_MCU_FW_IMAGE[page * PAGE_WORDS], count * PAGE_WORDS))
            return fail("flash: cannot load page data");

        bool ok = swd.writeCoreRegister(0, FLASH_BASE_ADDR + page * PAGE_WORDS * 4) &&
                  swd.writeCoreRegister(1, STUB_BUFFER_ADDR) &&
                  swd.writeCoreRegister(2, count) &&
                  swd.writeCoreRegister(13, RAM_TOP_ADDR) &&
                  swd.writeCoreRegister(15, STUB_ADDR) &&
                  swd.writeCoreRegister(16, XPSR_THUMB) &&
                  swd.resume();
        if (!ok)
            return fail("flash: cannot start the flash stub");

        // A page takes a few ms to erase and a few more to program.
        if (!swd.waitHalted(2000))
            return fail("flash: stub did not finish");
        uint32_t result = 0;
        if (!swd.readCoreRegister(0, result))
            return fail("flash: cannot read the stub result");
        if (result != 0)
            return fail("flash: erase/program error (write protected?)");
    }

    // Read everything back.
    uint32_t readback[PAGE_WORDS];
    for (size_t word = 0; word < IMAGE_WORDS; word += PAGE_WORDS)
    {
        if (!swd.readBlock32(FLASH_BASE_ADDR + word * 4, readback, PAGE_WORDS))
            return fail("flash: cannot read back");
        for (size_t i = 0; i < PAGE_WORDS; i++)
            if (readback[i] != NOU3_MCU_FW_IMAGE[word + i])
                return fail("flash: verify mismatch");
    }

    swd.writeMem32(FLASH_CR, FLASH_CR_LOCK);
    _flashed = true;
    return true;
}

bool NoU3_MotorMCU::start()
{
    _ready = false;

    if (!swd.resetAndRun())
        return fail("cannot reset the core");

    // The firmware writes the magic once its link block is initialised.
    uint32_t head[3] = {0, 0, 0}; // magic, linkVersion, fwVersion
    uint32_t startMs = millis();
    while (true)
    {
        if (swd.readBlock32(NOU3_MCU_LINK_ADDR, head, 3) && head[0] == NOU3_MCU_LINK_MAGIC)
            break;
        if (millis() - startMs > 200)
            return fail("firmware did not start");
        delay(2);
    }
    if (head[1] != NOU3_MCU_LINK_VERSION)
        return fail("firmware link version mismatch");

    _fwVersion = head[2];
    _seq = 0; // the firmware starts from 0 after every reset
    _configSeq = 0;
    _lastCommandMs = millis() - COMMAND_REFRESH_MS; // send the first command right away
    _lastStatusMs = millis() - _statusIntervalMs;
    portENTER_CRITICAL(&_lock);
    _haveStatus = false;
    for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++)
    {
        _status.position[i] = 0;
        _positionBase[i] = 0;
        _positionZero[i] = 0;
    }
    // The firmware has just restarted with no gains and no targets.
    _configChanged = true;
    portEXIT_CRITICAL(&_lock);
    _failuresInARow = 0;
    _error = "";
    _ready = true;
    return true;
}

// Write the whole command block. The first write makes seq odd ("being
// written", so the firmware ignores the block), the last makes it even.
bool NoU3_MotorMCU::writeCommand(NoU3_McuCommand &command)
{
    _seq += 2;
    command.seq = _seq - 1;

    swd.setAutoCheck(false);
    bool ok = swd.writeBlock32(LINK_COMMAND, (const uint32_t *)&command, NOU3_MCU_WORDS(NoU3_McuCommand)) &&
              swd.writeMem32(LINK_COMMAND, _seq) &&
              swd.checkErrors();
    swd.setAutoCheck(true);
    return ok;
}

bool NoU3_MotorMCU::writeConfig(NoU3_McuConfig &config)
{
    _configSeq += 2;
    config.seq = _configSeq - 1;

    swd.setAutoCheck(false);
    bool ok = swd.writeBlock32(LINK_CONFIG, (const uint32_t *)&config, NOU3_MCU_WORDS(NoU3_McuConfig)) &&
              swd.writeMem32(LINK_CONFIG, _configSeq) &&
              swd.checkErrors();
    swd.setAutoCheck(true);
    return ok;
}

bool NoU3_MotorMCU::readStatus(NoU3_McuStatus &status)
{
    bool ok = false;
    swd.setAutoCheck(false);
    for (int attempt = 0; attempt < 3 && !ok; attempt++)
    {
        uint32_t index = 0;
        if (!swd.readMem32(LINK_STATUS_INDEX, index))
            break;
        uint32_t addr = LINK_STATUS + (index & 1) * sizeof(NoU3_McuStatus);

        NoU3_McuStatus snapshot;
        uint32_t seqAfter = 0;
        if (!swd.readBlock32(addr, (uint32_t *)&snapshot, NOU3_MCU_WORDS(NoU3_McuStatus)))
            break;
        if (!swd.readMem32(addr, seqAfter) || !swd.checkErrors())
            break;

        // Unchanged, even seq = the firmware did not touch it while we read.
        if (seqAfter == snapshot.seq && (snapshot.seq & 1) == 0)
        {
            status = snapshot;
            ok = true;
        }
    }
    swd.setAutoCheck(true);
    return ok;
}

bool NoU3_MotorMCU::service()
{
    if (!_ready)
        return false;

    bool ok = true;
    uint32_t now = millis();

    // ---- gains: only when they change (or the PY32 restarted). Sent before
    // the command so a new mode never runs on old gains.
    portENTER_CRITICAL(&_lock);
    bool sendConfig = _configChanged;
    NoU3_McuConfig config = _config;
    _configChanged = false;
    portEXIT_CRITICAL(&_lock);

    if (sendConfig && !writeConfig(config))
    {
        ok = false;
        portENTER_CRITICAL(&_lock);
        _configChanged = true;
        portEXIT_CRITICAL(&_lock);
    }

    // ---- command: on change, and periodically as the heartbeat that keeps
    // the firmware's motor failsafe from tripping
    portENTER_CRITICAL(&_lock);
    bool send = _commandChanged || (now - _lastCommandMs) >= COMMAND_REFRESH_MS;
    NoU3_McuCommand command = _command;
    _commandChanged = false;
    portEXIT_CRITICAL(&_lock);

    if (send)
    {
        if (writeCommand(command))
        {
            _lastCommandMs = now;
        }
        else
        {
            ok = false;
            // Try again on the next call.
            portENTER_CRITICAL(&_lock);
            _commandChanged = true;
            portEXIT_CRITICAL(&_lock);
        }
    }

    // ---- status
    if ((now - _lastStatusMs) >= _statusIntervalMs)
    {
        NoU3_McuStatus status;
        if (readStatus(status))
        {
            _lastStatusMs = now;
            portENTER_CRITICAL(&_lock);
            // Uptime going backwards means the PY32 restarted by itself.
            // Its encoder counts restart from zero, so fold the old ones
            // into the base and positions carry on from where they were.
            bool restarted = _haveStatus && status.uptimeMs < _status.uptimeMs;
            if (restarted)
            {
                _mcuResets++;
                for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++)
                    _positionBase[i] += _status.position[i];
            }
            _status = status;
            _haveStatus = true;
            if (restarted)
            {
                // It also lost its gains, and position targets have to be
                // re-expressed against the restarted count.
                _configChanged = true;
                for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++)
                    refreshPositionTarget(i);
                _commandChanged = true;
            }
            portEXIT_CRITICAL(&_lock);
        }
        else
        {
            ok = false;
        }
    }

    if (ok)
    {
        _failuresInARow = 0;
    }
    else
    {
        _linkErrors++;
        // A burst of failures usually means the debug port lost its state
        // (for example the PY32 browned out). Bring it back up.
        if (++_failuresInARow >= 5)
        {
            _failuresInARow = 0;
            swd.connect();
        }
    }
    return ok;
}

// Lock must be held. Changes one motor's two mode bits.
void NoU3_MotorMCU::setMode(uint8_t index, uint32_t mode)
{
    uint32_t shift = index * 2u;
    uint32_t modes = (_command.modes & ~(3u << shift)) | (mode << shift);
    if (modes != _command.modes)
    {
        _command.modes = modes;
        _commandChanged = true;
    }
}

// Lock must be held. The firmware counts from its own boot; the sketch's
// positions are relative to resetPosition() and continue across PY32
// restarts. Convert the sketch's target into the firmware's scale.
void NoU3_MotorMCU::refreshPositionTarget(uint8_t index)
{
    if (((_command.modes >> (index * 2u)) & 3u) != NOU3_MCU_MODE_POSITION)
        return;
    int32_t raw = _positionTarget[index] + _positionZero[index] - _positionBase[index];
    if (_command.motor[index] != raw)
    {
        _command.motor[index] = raw;
        _commandChanged = true;
    }
}

// A gain in "output (-1..1) per count" to the firmware's 16.16 fixed point
// in "output units (full = NOU3_MCU_MOTOR_FULL) per count".
static int32_t gainToFixed(float gain)
{
    float fixed = gain * NOU3_MCU_MOTOR_FULL * 65536.0f;
    if (!(fixed > -2147483000.0f)) // also catches NaN
        return -2147483000;
    if (fixed > 2147483000.0f)
        return 2147483000;
    return (int32_t)lroundf(fixed);
}

void NoU3_MotorMCU::setVelocityGains(uint8_t index, float kP, float kI, float kF)
{
    if (index >= NOU3_MCU_MOTORS)
        return;
    portENTER_CRITICAL(&_lock);
    _config.gains[index].velocityP = gainToFixed(kP);
    _config.gains[index].velocityI = gainToFixed(kI / 1000.0f); // per 1 ms step
    _config.gains[index].velocityF = gainToFixed(kF);
    _configChanged = true;
    portEXIT_CRITICAL(&_lock);
}

void NoU3_MotorMCU::setPositionGains(uint8_t index, float kP, float kI, float kD)
{
    if (index >= NOU3_MCU_MOTORS)
        return;
    portENTER_CRITICAL(&_lock);
    _config.gains[index].positionP = gainToFixed(kP);
    _config.gains[index].positionI = gainToFixed(kI / 1000.0f); // per 1 ms step
    _config.gains[index].positionD = gainToFixed(kD);
    _configChanged = true;
    portEXIT_CRITICAL(&_lock);
}

void NoU3_MotorMCU::setVelocity(uint8_t index, float countsPerSecond)
{
    if (index >= NOU3_MCU_MOTORS || isnan(countsPerSecond))
        return;
    int32_t target = (int32_t)lroundf(constrain(countsPerSecond, -1000000.0f, 1000000.0f));
    portENTER_CRITICAL(&_lock);
    setMode(index, NOU3_MCU_MODE_VELOCITY);
    if (_command.motor[index] != target)
    {
        _command.motor[index] = target;
        _commandChanged = true;
    }
    portEXIT_CRITICAL(&_lock);
}

void NoU3_MotorMCU::setPosition(uint8_t index, int32_t counts)
{
    if (index >= NOU3_MCU_MOTORS)
        return;
    portENTER_CRITICAL(&_lock);
    _positionTarget[index] = counts;
    setMode(index, NOU3_MCU_MODE_POSITION);
    refreshPositionTarget(index);
    portEXIT_CRITICAL(&_lock);
}

float NoU3_MotorMCU::getVelocity(uint8_t index)
{
    if (index >= NOU3_MCU_MOTORS)
        return 0;
    portENTER_CRITICAL(&_lock);
    int32_t velocity = _status.velocity[index];
    portEXIT_CRITICAL(&_lock);
    return (float)velocity;
}

// Changes one NOU3_MCU_INVERT_* bit.
void NoU3_MotorMCU::setInvertBit(uint32_t bit, bool on)
{
    portENTER_CRITICAL(&_lock);
    uint32_t invert = on ? (_config.invert | bit) : (_config.invert & ~bit);
    if (invert != _config.invert)
    {
        _config.invert = invert;
        _configChanged = true;
    }
    portEXIT_CRITICAL(&_lock);
}

void NoU3_MotorMCU::setMotorInverted(uint8_t index, bool inverted)
{
    if (index < NOU3_MCU_MOTORS)
        setInvertBit(NOU3_MCU_INVERT_MOTOR(index), inverted);
}

void NoU3_MotorMCU::setEncoderInverted(uint8_t index, bool inverted)
{
    if (index < NOU3_MCU_MOTORS)
        setInvertBit(NOU3_MCU_INVERT_ENCODER(index), inverted);
}

bool NoU3_MotorMCU::controlFault(uint8_t index)
{
    if (index >= NOU3_MCU_MOTORS)
        return false;
    portENTER_CRITICAL(&_lock);
    uint32_t flags = _status.flags;
    portEXIT_CRITICAL(&_lock);
    return (flags & NOU3_MCU_FLAG_FAULT(index)) != 0;
}

void NoU3_MotorMCU::setMotor(uint8_t index, float output, bool brake)
{
    if (index >= NOU3_MCU_MOTORS)
        return;
    if (!(output >= -1.0f)) // also catches NaN
        output = -1.0f;
    if (output > 1.0f)
        output = 1.0f;
    int32_t value = (int32_t)lroundf(output * NOU3_MCU_MOTOR_FULL);

    portENTER_CRITICAL(&_lock);
    setMode(index, NOU3_MCU_MODE_OUTPUT);
    uint32_t brakeMask = brake ? (_command.brakeMask | (1u << index)) : (_command.brakeMask & ~(1u << index));
    if (_command.motor[index] != value || _command.brakeMask != brakeMask)
    {
        _command.motor[index] = value;
        _command.brakeMask = brakeMask;
        _commandChanged = true;
    }
    portEXIT_CRITICAL(&_lock);
}

void NoU3_MotorMCU::stopMotors()
{
    portENTER_CRITICAL(&_lock);
    for (uint32_t i = 0; i < NOU3_MCU_MOTORS; i++)
        _command.motor[i] = 0;
    _command.brakeMask = 0;
    _command.modes = 0;
    _commandChanged = true;
    portEXIT_CRITICAL(&_lock);
}

void NoU3_MotorMCU::setLed(uint32_t ledMode, uint32_t blinkPeriodMs)
{
    portENTER_CRITICAL(&_lock);
    _command.ledMode = ledMode;
    _command.blinkPeriodMs = blinkPeriodMs;
    _commandChanged = true;
    portEXIT_CRITICAL(&_lock);
}

void NoU3_MotorMCU::setEcho(uint32_t value)
{
    portENTER_CRITICAL(&_lock);
    _command.echo = value;
    _commandChanged = true;
    portEXIT_CRITICAL(&_lock);
}

int32_t NoU3_MotorMCU::getPosition(uint8_t index)
{
    if (index >= NOU3_MCU_MOTORS)
        return 0;
    portENTER_CRITICAL(&_lock);
    int32_t position = _positionBase[index] + _status.position[index] - _positionZero[index];
    portEXIT_CRITICAL(&_lock);
    return position;
}

void NoU3_MotorMCU::resetPosition(uint8_t index)
{
    if (index >= NOU3_MCU_MOTORS)
        return;
    portENTER_CRITICAL(&_lock);
    _positionZero[index] = _positionBase[index] + _status.position[index];
    refreshPositionTarget(index); // a position target keeps its meaning
    portEXIT_CRITICAL(&_lock);
}

float NoU3_MotorMCU::getShuntCurrent(uint8_t index)
{
    if (index >= NOU3_MCU_MOTORS)
        return 0;
    portENTER_CRITICAL(&_lock);
    uint32_t shunt = _status.shunt[index];
    portEXIT_CRITICAL(&_lock);
    return shunt * NOU3_MCU_SHUNT_AMPS_PER_COUNT;
}

float NoU3_MotorMCU::getMotorCurrent(uint8_t index)
{
    if (index >= NOU3_MCU_MOTORS)
        return 0;
    portENTER_CRITICAL(&_lock);
    uint32_t shunt = _status.shunt[index];
    int32_t output = _status.output[index]; // what the firmware is applying
    portEXIT_CRITICAL(&_lock);

    // The shunt only carries current for the driven fraction of each PWM
    // cycle, so scale the average back up by that fraction. Below a few
    // percent output there is too little to measure.
    float fraction = fabsf((float)output) / NOU3_MCU_MOTOR_FULL;
    if (fraction < 0.03f)
        return 0;
    return shunt * NOU3_MCU_SHUNT_AMPS_PER_COUNT / fraction;
}

bool NoU3_MotorMCU::getStatus(NoU3_McuStatus &status)
{
    portENTER_CRITICAL(&_lock);
    bool have = _haveStatus;
    status = _status;
    portEXIT_CRITICAL(&_lock);
    return have && _ready;
}
