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
    _command.seq = 0; // the firmware starts from 0 after every reset
    _error = "";
    _ready = true;
    return true;
}

bool NoU3_MotorMCU::writeCommand(const NoU3_McuCommand &command)
{
    if (!_ready)
        return false;

    uint32_t seq = _command.seq + 2; // always even when complete
    _command = command;
    _command.seq = seq;

    // Odd seq = "being written": the firmware ignores the block until the
    // final even seq lands.
    const uint32_t *words = (const uint32_t *)&_command;
    bool ok = swd.writeMem32(LINK_COMMAND, seq - 1) &&
              swd.writeBlock32(LINK_COMMAND + 4, words + 1, NOU3_MCU_WORDS(NoU3_McuCommand) - 1) &&
              swd.writeMem32(LINK_COMMAND, seq);
    if (!ok)
        _error = "command write failed";
    return ok;
}

bool NoU3_MotorMCU::readStatus(NoU3_McuStatus &status)
{
    if (!_ready)
        return false;

    for (int attempt = 0; attempt < 4; attempt++)
    {
        uint32_t index = 0;
        if (!swd.readMem32(LINK_STATUS_INDEX, index))
            break;
        uint32_t addr = LINK_STATUS + (index & 1) * sizeof(NoU3_McuStatus);

        NoU3_McuStatus snapshot;
        uint32_t seqAfter = 0;
        if (!swd.readBlock32(addr, (uint32_t *)&snapshot, NOU3_MCU_WORDS(NoU3_McuStatus)))
            break;
        if (!swd.readMem32(addr, seqAfter))
            break;

        // Unchanged, even seq = the firmware did not touch it while we read.
        if (seqAfter == snapshot.seq && (snapshot.seq & 1) == 0)
        {
            status = snapshot;
            return true;
        }
    }
    _error = "status read failed";
    return false;
}

bool NoU3_MotorMCU::setLed(uint32_t ledMode, uint32_t blinkPeriodMs)
{
    NoU3_McuCommand command = _command;
    command.ledMode = ledMode;
    command.blinkPeriodMs = blinkPeriodMs;
    return writeCommand(command);
}

bool NoU3_MotorMCU::setData(uint32_t d0, uint32_t d1, uint32_t d2, uint32_t d3)
{
    NoU3_McuCommand command = _command;
    command.data[0] = d0;
    command.data[1] = d1;
    command.data[2] = d2;
    command.data[3] = d3;
    return writeCommand(command);
}
