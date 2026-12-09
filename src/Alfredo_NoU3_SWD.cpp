#include "Alfredo_NoU3_SWD.h"

#include "driver/gpio.h"
#include "soc/gpio_reg.h"
#include "soc/soc.h"

// Cortex-M debug registers
static const uint32_t REG_AIRCR = 0xE000ED0C;
static const uint32_t REG_DHCSR = 0xE000EDF0;
static const uint32_t REG_DCRSR = 0xE000EDF4;
static const uint32_t REG_DCRDR = 0xE000EDF8;
static const uint32_t REG_DEMCR = 0xE000EDFC;

static const uint32_t AIRCR_SYSRESETREQ = 0x05FA0004;
static const uint32_t DHCSR_KEY = 0xA05F0000;
static const uint32_t DHCSR_C_DEBUGEN = 1u << 0;
static const uint32_t DHCSR_C_HALT = 1u << 1;
static const uint32_t DHCSR_S_REGRDY = 1u << 16;
static const uint32_t DHCSR_S_HALT = 1u << 17;
static const uint32_t DCRSR_WRITE = 1u << 16;
static const uint32_t DEMCR_VC_CORERESET = 1u << 0;

// Debug port bits
static const uint32_t ABORT_CLEAR_ERRORS = 0x1E;        // ORUNERR, WDERR, STKERR, STKCMP
static const uint32_t CTRLSTAT_POWERUP_REQ = 0x50000000; // CSYSPWRUPREQ | CDBGPWRUPREQ
static const uint32_t CTRLSTAT_POWERUP_ACK = 0xA0000000;
static const uint32_t CTRLSTAT_ERRORS = 0xA2;            // WDATAERR, STICKYERR, STICKYORUN
// 32-bit accesses, address auto-increment, debug master
static const uint32_t CSW_VALUE = 0x23000012;

// The address auto-increment is only guaranteed within a 1 KB window.
static const uint32_t TAR_WINDOW = 0x400;

static const uint32_t WAIT_TIMEOUT_US = 200000;

static const uint8_t ACK_PARITY_ERROR = 0x08; // not a wire value; see transferOnce()

#define SWD_CLK_HIGH() REG_WRITE(GPIO_OUT_W1TS_REG, _clkMask)
#define SWD_CLK_LOW()  REG_WRITE(GPIO_OUT_W1TC_REG, _clkMask)
#define SWD_DIO_HIGH() REG_WRITE(GPIO_OUT_W1TS_REG, _dioMask)
#define SWD_DIO_LOW()  REG_WRITE(GPIO_OUT_W1TC_REG, _dioMask)
#define SWD_DIO_DRIVE()   REG_WRITE(GPIO_ENABLE_W1TS_REG, _dioMask)
#define SWD_DIO_RELEASE() REG_WRITE(GPIO_ENABLE_W1TC_REG, _dioMask)
#define SWD_DIO_READ() ((REG_READ(GPIO_IN_REG) & _dioMask) != 0)

void NoU3_SWD::begin(uint8_t pinClk, uint8_t pinDio)
{
    _pinClk = pinClk;
    _pinDio = pinDio;
    _clkMask = 1u << pinClk;
    _dioMask = 1u << pinDio;

    pinMode(pinClk, OUTPUT);
    pinMode(pinDio, OUTPUT);
    // The data line is bidirectional: keep its input buffer on and switch
    // only the output driver. The pull-up holds it high during turnarounds.
    gpio_set_direction((gpio_num_t)pinDio, GPIO_MODE_INPUT_OUTPUT);
    gpio_pullup_en((gpio_num_t)pinDio);

    SWD_CLK_HIGH();
    SWD_DIO_HIGH();
}

void NoU3_SWD::end()
{
    pinMode(_pinClk, INPUT);
    pinMode(_pinDio, INPUT);
}

inline void NoU3_SWD::clockDelay()
{
    for (uint16_t i = 0; i < _delayLoops; i++)
        __asm__ __volatile__("nop");
}

// Host drives data; it changes while the clock is high->low and the target
// samples on the rising edge. LSB first.
void NoU3_SWD::writeBits(uint32_t value, uint8_t count)
{
    for (uint8_t i = 0; i < count; i++)
    {
        if (value & 1)
            SWD_DIO_HIGH();
        else
            SWD_DIO_LOW();
        SWD_CLK_LOW();
        clockDelay();
        SWD_CLK_HIGH();
        clockDelay();
        value >>= 1;
    }
}

// Target drives data on the rising edge; sample it just before the next one.
uint32_t NoU3_SWD::readBits(uint8_t count)
{
    uint32_t value = 0;
    for (uint8_t i = 0; i < count; i++)
    {
        SWD_CLK_LOW();
        clockDelay();
        if (SWD_DIO_READ())
            value |= 1u << i;
        SWD_CLK_HIGH();
        clockDelay();
    }
    return value;
}

void NoU3_SWD::lineReset()
{
    // At least 50 clocks with data high
    writeBits(0xFFFFFFFF, 32);
    writeBits(0x00FFFFFF, 24);
}

// One SWD transaction. Returns the 3-bit ACK from the target (ACK_OK,
// ACK_WAIT, ACK_FAULT), ACK_PARITY_ERROR for a corrupted read, or anything
// else (typically 7: the line just floated high) for no response.
uint8_t NoU3_SWD::transferOnce(uint8_t request, bool read, uint32_t &data)
{
    writeBits(request, 8);

    SWD_DIO_RELEASE();
    readBits(1); // turnaround
    uint8_t ack = readBits(3);

    if (ack == ACK_OK)
    {
        if (read)
        {
            uint32_t value = readBits(32);
            uint32_t parity = readBits(1);
            readBits(1); // turnaround
            SWD_DIO_DRIVE();
            if ((uint32_t)__builtin_parity(value) != parity)
                ack = ACK_PARITY_ERROR;
            else
                data = value;
        }
        else
        {
            readBits(1); // turnaround
            SWD_DIO_DRIVE();
            writeBits(data, 32);
            writeBits(__builtin_parity(data), 1);
        }
    }
    else if (ack == ACK_WAIT || ack == ACK_FAULT)
    {
        readBits(1); // turnaround
        SWD_DIO_DRIVE();
    }
    else
    {
        // No sensible answer. Clock through a whole data phase without
        // driving, so a target that is mid-transfer can finish it.
        readBits(33);
        SWD_DIO_DRIVE();
    }

    // Idle clocks: the target needs a few to complete the transaction.
    writeBits(0, 8);
    return ack;
}

bool NoU3_SWD::transfer(bool ap, bool read, uint8_t addr, uint32_t &data)
{
    // start(1) APnDP RnW A2 A3 parity stop(0) park(1), LSB first
    uint8_t fields = (ap ? 1 : 0) | (read ? 2 : 0) | ((addr >> 2) & 1) << 2 | ((addr >> 3) & 1) << 3;
    uint8_t request = 0x81 | (fields << 1) | (__builtin_parity(fields) << 5);

    // WAIT means "busy, ask again" - the target answers that for as long as
    // its bus is stalled, e.g. for the few ms a flash page takes to erase.
    // So the retry limit is a time, not a count.
    uint32_t start = micros();
    while (true)
    {
        uint8_t ack = transferOnce(request, read, data);
        if (ack == ACK_OK)
            return true;
        if (ack == ACK_WAIT)
        {
            if (micros() - start > WAIT_TIMEOUT_US)
                return false;
            continue;
        }
        if (ack == ACK_FAULT)
        {
            // A sticky error flag is set; clear it so the port works again.
            uint32_t clear = ABORT_CLEAR_ERRORS;
            transferOnce(0x81, false, clear); // write DP ABORT
        }
        return false;
    }
}

bool NoU3_SWD::connect()
{
    SWD_DIO_DRIVE();
    lineReset();
    writeBits(0xE79E, 16); // JTAG-to-SWD select sequence
    lineReset();
    writeBits(0, 8);

    // The ID register must be the first thing read after a line reset.
    uint32_t id = 0;
    if (!readDP(DP_IDCODE, id) || id == 0 || id == 0xFFFFFFFF)
        return false;
    _idcode = id;

    if (!writeDP(DP_ABORT, ABORT_CLEAR_ERRORS))
        return false;
    if (!writeDP(DP_SELECT, 0))
        return false;

    // Power up the debug domain and wait for the acknowledge bits.
    if (!writeDP(DP_CTRLSTAT, CTRLSTAT_POWERUP_REQ))
        return false;
    bool powered = false;
    for (int i = 0; i < 100 && !powered; i++)
    {
        uint32_t status = 0;
        if (!readDP(DP_CTRLSTAT, status))
            return false;
        powered = (status & CTRLSTAT_POWERUP_ACK) == CTRLSTAT_POWERUP_ACK;
        if (!powered)
            delay(1);
    }
    if (!powered)
        return false;

    return writeAP(AP_CSW, CSW_VALUE);
}

// Memory writes are buffered by the port, so a failed access only shows up
// as a sticky flag afterwards.
bool NoU3_SWD::checkErrors()
{
    uint32_t status = 0;
    if (!readDP(DP_CTRLSTAT, status))
        return false;
    if (status & CTRLSTAT_ERRORS)
    {
        writeDP(DP_ABORT, ABORT_CLEAR_ERRORS);
        return false;
    }
    return true;
}

bool NoU3_SWD::readBlock32(uint32_t addr, uint32_t *buffer, size_t words)
{
    while (words > 0)
    {
        size_t n = (TAR_WINDOW - (addr & (TAR_WINDOW - 1))) / 4;
        if (n > words)
            n = words;

        if (!writeAP(AP_TAR, addr))
            return false;
        // AP reads are posted: each read returns the result of the previous
        // one, and the last result is collected from RDBUFF.
        uint32_t discard;
        if (!readAP(AP_DRW, discard))
            return false;
        for (size_t i = 0; i + 1 < n; i++)
            if (!readAP(AP_DRW, buffer[i]))
                return false;
        if (!readDP(DP_RDBUFF, buffer[n - 1]))
            return false;

        buffer += n;
        addr += n * 4;
        words -= n;
    }
    return _autoCheck ? checkErrors() : true;
}

bool NoU3_SWD::writeBlock32(uint32_t addr, const uint32_t *buffer, size_t words)
{
    while (words > 0)
    {
        size_t n = (TAR_WINDOW - (addr & (TAR_WINDOW - 1))) / 4;
        if (n > words)
            n = words;

        if (!writeAP(AP_TAR, addr))
            return false;
        for (size_t i = 0; i < n; i++)
            if (!writeAP(AP_DRW, buffer[i]))
                return false;

        buffer += n;
        addr += n * 4;
        words -= n;
    }
    return _autoCheck ? checkErrors() : true;
}

bool NoU3_SWD::readMem32(uint32_t addr, uint32_t &value)
{
    return readBlock32(addr, &value, 1);
}

bool NoU3_SWD::writeMem32(uint32_t addr, uint32_t value)
{
    return writeBlock32(addr, &value, 1);
}

bool NoU3_SWD::halt()
{
    if (!writeMem32(REG_DHCSR, DHCSR_KEY | DHCSR_C_DEBUGEN | DHCSR_C_HALT))
        return false;
    return waitHalted(100);
}

bool NoU3_SWD::resume()
{
    return writeMem32(REG_DHCSR, DHCSR_KEY | DHCSR_C_DEBUGEN);
}

bool NoU3_SWD::isHalted(bool &halted)
{
    uint32_t dhcsr = 0;
    if (!readMem32(REG_DHCSR, dhcsr))
        return false;
    halted = (dhcsr & DHCSR_S_HALT) != 0;
    return true;
}

bool NoU3_SWD::waitHalted(uint32_t timeoutMs)
{
    uint32_t start = millis();
    while (true)
    {
        bool halted = false;
        if (!isHalted(halted))
            return false;
        if (halted)
            return true;
        if (millis() - start >= timeoutMs)
            return false;
        delay(1);
    }
}

bool NoU3_SWD::resetAndHalt()
{
    // Ask the core to stop on its reset vector, then reset it. This catches
    // it before a single instruction of the existing firmware has run.
    if (!writeMem32(REG_DHCSR, DHCSR_KEY | DHCSR_C_DEBUGEN | DHCSR_C_HALT))
        return false;
    if (!writeMem32(REG_DEMCR, DEMCR_VC_CORERESET))
        return false;
    writeMem32(REG_AIRCR, AIRCR_SYSRESETREQ); // the reset may eat the reply
    delay(10);

    bool halted = false;
    if (!isHalted(halted))
    {
        // The reset disturbed the debug port; bring it back up.
        if (!connect() || !isHalted(halted))
            return false;
    }
    if (!halted && !halt())
        return false;

    return writeMem32(REG_DEMCR, 0);
}

bool NoU3_SWD::resetAndRun()
{
    writeMem32(REG_DEMCR, 0);
    writeMem32(REG_AIRCR, AIRCR_SYSRESETREQ); // the reset may eat the reply
    delay(10);

    // If the halt request survived the reset, release it, then turn halting
    // debug off so the firmware runs exactly as it would with nothing attached.
    if (!writeMem32(REG_DHCSR, DHCSR_KEY | DHCSR_C_DEBUGEN))
    {
        if (!connect() || !writeMem32(REG_DHCSR, DHCSR_KEY | DHCSR_C_DEBUGEN))
            return false;
    }
    return writeMem32(REG_DHCSR, DHCSR_KEY);
}

bool NoU3_SWD::readCoreRegister(uint8_t reg, uint32_t &value)
{
    if (!writeMem32(REG_DCRSR, reg))
        return false;
    for (int i = 0; i < 100; i++)
    {
        uint32_t dhcsr = 0;
        if (!readMem32(REG_DHCSR, dhcsr))
            return false;
        if (dhcsr & DHCSR_S_REGRDY)
            return readMem32(REG_DCRDR, value);
    }
    return false;
}

bool NoU3_SWD::writeCoreRegister(uint8_t reg, uint32_t value)
{
    if (!writeMem32(REG_DCRDR, value))
        return false;
    if (!writeMem32(REG_DCRSR, reg | DCRSR_WRITE))
        return false;
    for (int i = 0; i < 100; i++)
    {
        uint32_t dhcsr = 0;
        if (!readMem32(REG_DHCSR, dhcsr))
            return false;
        if (dhcsr & DHCSR_S_REGRDY)
            return true;
    }
    return false;
}
