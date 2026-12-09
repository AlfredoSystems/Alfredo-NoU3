# NoU3.7 support roadmap

Working branch: `nou3.7`. It merges to `main` once the library drives a NoU3.7
as well as it drives a NoU3.6, with every older commercially sold NoU3 still
working from the same release.

Source for everything hardware-related below: the KiCad project in
`NoU3-Hardware` at commit `9392392` (the 2026-12 prototype order), read through
an exported netlist, plus the Puya PY32F030 datasheet V2.5 and
`py32f030x8.h`.

## What changed from the NoU3.6

| Area | NoU3.6 and earlier | NoU3.7 |
|---|---|---|
| Motor PWM | PCA9685 on the IMU I2C bus (0x40), output-enable on GPIO12 | Two PY32F030K28 MCUs: **A** (U10) drives ports 1-4, **B** (U14) drives 5-8 |
| Motor drivers | 4 dual H-bridges | 4 x HR8833, now with 100 mΩ current-sense shunts. nSLEEP tied to 3V3, nFAULT not connected |
| Encoders | 6 ports (E2-E7) on ESP32 GPIOs | 8 ports (E1-E8), wired to the PY32s, not to the ESP32 |
| Current sense | none | One per motor port, RC filtered (1 kΩ / 1 nF) into a PY32 ADC pin |
| ESP32 to motor hardware | I2C | **SWD only**: SWCLK + SWDIO per PY32, and one shared NRST. No UART/I2C/SPI |
| IMU | LSM6 + MMC5983 magnetometer | LSM6DS3TR-C only (INT1 on GPIO48). No magnetometer |
| Board version sense | Divider on GPIO1 | Removed. GPIO1 is not connected |
| ESP32 | ESP32-S3 | ESP32-S3-MINI-1 module |
| Status LEDs | RSL on GPIO45 | RSL on GPIO45 (green), power (blue), one yellow LED per PY32 on its PA4 |
| Unchanged | | Servos S1-S4 on GPIO4-7, G8/G9 on GPIO8/9, Qwiic on GPIO33/34, IMU bus on GPIO35/36, VIN sense on GPIO2 (15k/2.2k, same 7.818 ratio) |

### ESP32-S3 pins that changed meaning

| GPIO | NoU3.6 | NoU3.7 |
|---|---|---|
| 10 | Encoder | MCU A SWCLK |
| 11 | Encoder | MCU A SWDIO |
| 12 | PCA9685 output enable | MCU B SWCLK |
| 13 | - | MCU B SWDIO |
| 14 | - | NRST of both PY32s (shared, 2 x 100 nF on the net) |
| 15-18, 37-42 | Encoders | not connected |
| 1 | Version sense | not connected |
| 47 | MMC5983 interrupt | not connected |

### PY32 pin map (identical on A and B)

Port numbers and polarity are confirmed against the PCB layout: the back-silk
`Mn+` / `Mn-` labels sit on the screw terminals listed below, and the encoder
connector that shares each terminal's nets is the schematic's `En` (the
encoder connectors themselves carry no silk number). "M+ pin" is the PY32 pin
that, driven high, makes the terminal marked `+` positive.

| Port (A / B) | Driver channel | M+ pin | M- pin | Current sense | Encoder A / B |
|---|---|---|---|---|---|
| M1 / M5 | U1 / U5, B | PF3 (TIM3_CH3) | PA2 (TIM3_CH1) | PA1 (ADC1) | PF0 / PF1 |
| M2 / M6 | U1 / U5, A | PB3 (TIM1_CH2) | PB6 (TIM1_CH3) | PA0 (ADC0) | PA15 / PB7 |
| M3 / M7 | U4 / U6, B | PA8 (TIM1_CH1) | PA11 (TIM1_CH4) | PB0 (ADC8) | PA10 / PA12 |
| M4 / M8 | U4 / U6, A | PA5 (TIM3_CH2) | PB1 (TIM3_CH4) | PA7 (ADC7) | PB2 / PA9 |

Screw terminals: M1 J5, M2 J6, M3 J8, M4 J9, M5 J11, M6 J12, M7 J2, M8 J3.
Encoder connectors: E1 J19, E2 J4, E3 J7, E4 J13, E5 J10, E6 J17, E7 J1, E8 J20.
On each encoder connector pin 6 is M+ and pin 5 is M-.

All eight motor inputs are timer outputs: TIM1 CH1-4 (PA8, PB3, PB6, PA11) and
TIM3 CH1-4 (PA2, PA5, PF3 on AF13, PB1), so each PY32 runs its four motors
from two timers.

Also: LED on PA4 (TIM14_CH1 on AF4, so it can be dimmed), SWDIO PA13, SWCLK
PA14, NRST PF2. Unused: PA3, PA6, PB4, PB5,
PB8, PF4/BOOT0 (internal pull-down by default, so leaving it open is fine).

## Hardware findings to act on

1. **No encoder pin has a timer encoder input.** All eight encoders are decoded
   in software (pin-change interrupts or fast polling). Fine for N20 motors;
   the edge-rate ceiling needs measuring in Phase 3.
2. **SWD is the only link.** Chosen design: keep SWD as the runtime link too
   (see Phase 1). Fallback if that proves unreliable next to running motors:
   PA13/PA14 can be remapped to USART1 RX/TX (AF8 / AF1) and reprogramming then
   needs connect-under-reset.
3. **NRST is shared**, so one PY32 cannot be reset without the other. The
   library always resets and starts them as a pair.
4. **There is no way to read the board revision electrically.** The library
   tells the generations apart by probing for the PCA9685.
5. **nFAULT is not connected**: driver over-temperature/over-current shutdowns
   are invisible. Current sensing is the only fault signal.
6. E1/E5 are on PF0/PF1 (the crystal pins). Fine as long as the firmware stays
   on the internal oscillator.

## Design decisions

- **One library, runtime detection.** `NoU3.begin()` probes I2C address 0x40 on
  the IMU bus. A PCA9685 answering means a 3.6-or-earlier board and the
  existing code path runs untouched. No answer means it tries the PY32s.
  `NoU3.getHardware()` reports the result. Sketches do not change.
- **The PY32 firmware ships inside the library** as a generated header
  (`src/Alfredo_NoU3_MotorMCU_firmware.h`). `begin()` compares its header
  (version, size, CRC) with the chip's flash and re-programs on a mismatch.
  Updating the library updates the PY32s on the next boot; factory boards with
  blank PY32s program themselves the first time any sketch runs. Users never
  need an ARM toolchain.
- **Runtime data goes over SWD as shared memory.** The firmware keeps a block at
  the start of RAM (`src/Alfredo_NoU3_MotorMCU_link.h`, compiled into both
  sides). The ESP32 reads and writes it through the debug port while the PY32
  runs. No PY32 peripheral or pin mux is involved, the ESP32 keeps all its
  UARTs, and baud rate / oscillator accuracy do not matter. Sequence counters
  make multi-word updates consistent in both directions.
- **PY32 firmware is bare metal C**, no vendor HAL, built by
  `firmware/motor-mcu/build.py` with any `arm-none-eabi-gcc`.

## Phases

### Phase 0 - branch and hardware survey - done

### Phase 1 - talk to the PY32s - working on the first prototype (2026-12-09)

Goal: program both PY32s, blink their LEDs, exchange data while they run.

In place on this branch:

- `src/Alfredo_NoU3_SWD.*`: bit-banged SWD host (debug port, memory access,
  halt / run / reset, core registers).
- `src/Alfredo_NoU3_MotorMCU.*`: per-chip firmware check, flash programming
  through a RAM loader stub, verify, start, `writeCommand()` / `readStatus()`.
- `firmware/motor-mcu/`: firmware v1 (24 MHz internal clock, 1 kHz tick, LED on
  PA4, link block) and the flash loader stub.
- `NoU3.begin()`: board detection; on a 3.7 it resets, updates and starts both
  MCUs. `beginEncoder()` with default pins is blocked on a 3.7 because those
  GPIOs are now the SWD link.
- `examples/NoU3_7_MotorMCU_Link`: prints both MCUs' status, sends a counter
  and reads it back, sets the blink period from the Serial Monitor. It never
  moves a motor.

Bring-up checklist for the first board:

- [x] Both blank PY32s were programmed by `NoU3.begin()` on the first boot and
      came up running (status readable from both).
- [x] `echo` tracks the counter, `loops` keeps climbing, PY32 uptime advances
      in step with the ESP32's clock (so the 24 MHz trim is right).
- [x] LED on / off / blink commands are reflected in the reported LED state.
- [ ] Look at the two yellow LEDs: 1 Hz blink by default, follows commands.
- [x] Debug port ID is `0x0BC11477` on both; a second boot does not re-program.
- [x] Core reset works, and reset-and-halt stops the core exactly on its reset
      vector (PC = `Reset_Handler`), so the flash path never runs old firmware.
- [x] Forced re-flash + verify of a running chip succeeds.
- [x] Link sped up in Phase 2: about 0.7 ms per command + status exchange.
- [x] Timings: `NoU3.begin()` 65 ms with nothing to flash; flashing one chip
      adds about 120 ms; one `writeCommand()` + `readStatus()` pair takes
      4.3 ms, which works out to an SWD clock near 400 kHz.
- [ ] Pull power mid-flash; confirm the next boot recovers.
- [ ] Run the existing examples on a NoU3.6 to confirm nothing regressed.

Note for testing: after an upload over the ROM USB port the ESP32-S3 stays in
download mode; press RESET (or use esptool `--after watchdog-reset`) to start
the sketch.

### Phase 2 - motors - working on port 1; frequency and direction to decide

In place on this branch:

- Firmware v3: 24 kHz hardware PWM on all eight motor inputs (TIM1 CH1-4 and
  TIM3 CH1-4, 1000 duty steps). Coast (fast decay) and brake (slow decay)
  drive, matching what the PCA9685 boards do.
- Link v2: four signed motor values and a brake mask per MCU.
- **Failsafe**: the firmware coasts all four motors when no command has
  arrived for 250 ms. The independent watchdog (0.5 s) resets a hung PY32,
  which also releases the motors. The ESP32 restarting resets both PY32s
  through NRST.
- Library: `NoU_Motor::set()` goes to MCU A (ports 1-4) or MCU B (ports 5-8)
  on a 3.7 and to the PCA9685 otherwise. Inversion, curves, brake mode,
  `NoU3.stopMotors()` and `NoU_Drivetrain` sit on top unchanged. Positive
  output makes the terminal marked `+` positive.
- A background task on the ESP32 (every 5 ms) sends the command when it
  changes, re-sends it every 50 ms as the heartbeat, and refreshes each MCU's
  status every 20 ms. `set()` itself never touches the wire, so it is safe
  from any task and returns immediately.

Verified on the prototype without driving anything:

- [x] Both timers running at the right period, all eight pins in timer mode
      and low at zero output.
- [x] Failsafe flag drops when commands stop and returns when they resume.
- [x] Watchdog restarts a stalled PY32; the library notices and carries on.
- [x] Link: no errors at any clock setting tried; a command + status exchange
      takes about 0.7 ms at the default.
- [x] Re-flashing a running, watchdog-armed chip works (about 110 ms).

Verified with an encodered motor on port 1 at 7.9 V (2026-12-09), watching the
encoder pins over SWD:

- [x] Forward and reverse both run, at matching speeds; full scale reaches the
      same speed in coast and brake mode.
- [x] Brake mode stops the motor about ten times sooner than coast mode.
- [x] Failsafe: with commands stopped the motor is released at 250 ms and
      picks up again when commands resume.
- [x] No link errors and no MCU restarts with the motor running.
- [x] MotorParty runs on the board.

Measured speed (encoder edges in 700 ms) against commanded output:

| Output | Brake, 20 kHz | Coast, 20 kHz | Coast, 1.5 kHz |
|---|---|---|---|
| 0.15 | 0 | 0 | 0 |
| 0.30 | 532 | 0 | 0 |
| 0.50 | 944 | 377 | 764 |
| 0.75 | 1480 | 1243 | 1377 |
| 1.00 | 1964 | 1913 | 2011 |

Brake mode is close to linear. Coast mode has a dead zone up to roughly 0.3-0.4
at any frequency - that is how fast-decay PWM behaves, and the PCA9685 boards
have it too - but 20 kHz makes it weaker in the middle of the range than the
1.5 kHz the older boards run at.

Decided: **the motors must not whine.** PWM stays ultrasonic - 24 kHz, a margin
above 20 kHz for young ears - and is not user-lowerable. The cost is the weaker
coast-mode mid-range shown above (the 24 kHz numbers match the 20 kHz column:
0.50 gives 434 edges, 0.75 gives 1270). If that needs fixing, fix it in how
coast mode is driven, not by lowering the frequency.

Open questions:

- [ ] **Direction.** A positive output makes the `+` terminal positive. Compare
      the spin direction with a 3.6 running the same sketch.
- [ ] Ports 2-8 have only been checked at zero output.
- [ ] Listen to it: confirm by ear that nothing whines at any output, in coast
      and brake mode. (Timer registers read back as 24 kHz on both timers;
      nobody has listened yet.)
- [ ] Scope one output: frequency, edges, link behaviour at stall current.

Lesson worth keeping: on this PY32 the watchdog does not start its own
oscillator. `RCC_CSR.LSION` has to be set first, or the firmware hangs waiting
on the watchdog's status register.

### Phase 3 - encoders - working on port 1 (2026-12-09)

In place on this branch:

- Firmware v4: four quadrature decoders per MCU, driven by pin-change
  interrupts on both channels (4 counts per encoder cycle), with pull-ups on
  all eight encoder pins. 32-bit counts go out in the status block.
- Sign: a positive motor output counts up. Fixed in the firmware from the
  measurement on port 1; the wiring is the same on all eight ports.
- Library: on a 3.7, `beginEncoder()` with no arguments works on every port
  1-8 and reads from the motor MCU; `getPosition()` / `resetPosition()` are
  unchanged for sketches. `beginEncoder(pinA, pinB)` and the standalone
  `Encoder` class still read ESP32 GPIOs as before.
- Calling `beginEncoder()` raises that MCU's status refresh from every 50 ms
  to every 10 ms. Reported positions are therefore up to ~10 ms old.
- Positions survive a PY32 watchdog restart: the library carries the old
  count forward (counts during the ~0.5 s outage are lost).

Verified with the encodered motor on port 1 at 7.9 V:

- [x] Counts up for positive output, down for negative, at matching rates
      (about 3200 counts/s at full output).
- [x] Equal runs out and back return to within 7 counts of 2070.
- [x] `resetPosition()` zeroes it; counting carries on from there.
- [x] About 92 position updates per second reach the sketch.
- [x] No link errors or MCU restarts.

Still to do:

- [ ] Ports 2-8: only port 1 has had an encoder plugged in. The other seven
      use different pins and two more interrupt vectors.
- [ ] Find the edge-rate ceiling. This motor peaks at 3.2k counts/s; a fast
      N20 can produce several times that, on four ports at once.
- [x] Velocity: `getVelocity()`, added in Phase 5.
- [ ] Confirm the count direction matches a NoU3.6 running the same sketch.

### Phase 4 - current sensing - working on port 1 (2026-12-09)

How it works: each H-bridge returns its motor current to ground through a
0.1 ohm shunt, but only during the driven part of each PWM cycle, so the shunt
voltage is a 24 kHz pulse train. The PY32's ADC free-runs over the four shunt
pins with DMA into a ring buffer. One four-channel scan takes 256 CPU clocks
against a PWM cycle of 1000, so the sample point walks through the cycle and
repeats exactly every 125 scans. Adding up 125 scans averages each shunt
evenly over the whole PWM cycle (1.3 ms) with no synchronisation.

In place on this branch:

- Firmware v5: the sampling above, a zero reading taken at boot while the
  motors are off, and automatic realignment if the DMA ever misses a sample.
- Link v4: one shunt reading per motor in the status block.
- Library: `NoU_Motor::getCurrent()` returns amps through the motor while it
  is being driven (shunt average divided by commanded output), which is the
  figure that follows torque and shows a stall. `beginCurrentSense()` (or
  `beginEncoder()`) raises the refresh to every 10 ms. Boards before the 3.7
  return 0. `NoU3_MotorMCU::getShuntCurrent()` gives the undivided
  battery-side average.

Verified with the motor on port 1 at 7.8 V:

- [x] 0 A with the output at 0, on all four ports of the MCU.
- [x] Free-running at full output: about 0.025 A, same in both directions.
- [x] Spin-up from rest peaks at about 0.43 A; a full-speed reversal peaks at
      about 0.97 A and settles back to the free-running figure.
- [x] Not moving at coast 0.30 (inside the dead zone): 0.136 A.
- [x] Starts correctly after every kind of reset (8 core resets, a pin reset
      and a re-flash in a row).
- [x] No link errors or MCU restarts.

Still to do:

- [ ] Check the absolute reading against a bench meter, ideally with a
      stalled motor. Nothing here has been compared with a reference.
- [ ] Ports 2-8 (read 0 with nothing attached; never loaded).
- [ ] Resolution is about 6 mA per ADC step at full output, so readings
      below ~50 mA are coarse. Fine for stall detection, not for metering a
      free-running N20.
- [ ] Optional: current limit and stall detection run on the PY32 itself.
- [ ] `getCurrent()` reads 0 while the output is 0, including while braking
      to a stop. Braking current does not pass through the shunt.

Lesson worth keeping: on this PY32 a warm (core) reset can leave the ADC still
converting with its old settings, and it then ignores new configuration. The
firmware pulses the ADC and DMA reset bits in RCC before setting them up. Also,
route the ADC's DMA request explicitly in `SYSCFG_CFGR3`.

### Phase 5 - closed loop on the MCU - working on port 1 (2026-12-09)

In place on this branch:

- Firmware v7: a 1 kHz control loop per motor, in integer maths.
  - Speed estimate: counts per millisecond, low-pass filtered (32 ms).
  - Velocity mode: `kF * target + kP * error + integral`.
  - Position mode: `kP * error + integral - kD * speed`.
  - Anti-wind-up: the integral freezes while the other terms already demand
    full output, and is cleared on a mode change.
  - Closed-loop modes always drive with slow decay (brake-mode PWM), which
    responds in proportion; coast-mode PWM has a dead zone.
  - The failsafe drops every motor back to plain output, coasting.
- Link v6: a mode per motor (the command value means output, target speed or
  target position); gains in their own block, sent only when they change or
  after a PY32 restart; measured speed and the output actually applied in the
  status block.
- Library, `NoU_Motor`: `setVelocityPID()`, `setPositionPID()`,
  `setVelocity()`, `setPosition()`, `getVelocity()`. `set()` returns to plain
  output. Position targets use the same zero as `getPosition()`, so
  `resetPosition()` and PY32 restarts are handled. On older boards these do
  nothing and `getVelocity()` returns 0.
- `getCurrent()` now divides by the output the firmware is applying, so it is
  right in closed-loop modes too.
- `examples/NoU3_7_ClosedLoop`: speed and position from the Serial Monitor.

Verified with the motor on port 1, unloaded, at 7.1 V (full output is about
2900 counts/s):

- [x] No gains set: no movement.
- [x] Velocity (kP 0.0006, kI 0.006, kF 1/2932): settles on 200, 500, 1500,
      2500 and -1500 counts/s, holding within about +-20 counts/s. Roughly
      200 ms to get there.
- [x] Position (kP 0.008, kI 0.05, kD 0.0004): moves of 100 to 4000 counts
      end within 7 counts, with 45-110 counts of overshoot, in 0.5-1.9 s.
      Without kI the same moves stop about 20 counts off.
- [x] `resetPosition()` while holding, then a new target, goes to the right place.
- [x] Returning to `set(0)` releases the motor.
- [x] No link errors or MCU restarts.

Still to do:

- [ ] Everything above is one unloaded motor. Tune and test on a real
      mechanism (an arm, a drivetrain); expect different gains.
- [ ] The position loop has no speed or acceleration limit: a far-away target
      means full output until it gets close.
- [ ] `getVelocity()` and the closed-loop calls ignore `setInverted()`, like
      `getPosition()` always has. Decide whether inversion should apply.
- [ ] Ports 2-8.
- [ ] Drivetrain-level use (e.g. velocity-controlled `NoU_Drivetrain`).

### Phase 6 - the rest of the board - done except photos (2026-12-09)

- [x] ESP32-S3-MINI-1 against the `alfredo-nou3` board definition: the module
      on the prototype has 8 MB of flash, which is what the definition and its
      partition tables assume, and the definition does not turn PSRAM on, so
      the PSRAM-less module boots as is. No board-definition change needed.
- [x] Magnetometer: the library already skips it when absent; the hardware
      page now says the 3.7 has none.
- [x] MotorParty: detects the board, checks both motor MCUs at startup
      (flashing the service light fast and refusing to drive if one failed),
      and on a 3.7 prints each port's encoder position, peak current and the
      link error count after every sweep. Runs on the prototype; the FVT
      build compiles. Behaviour on PCA9685 boards is unchanged apart from
      one line naming the board.
- [x] `tools/README.md`: what a NoU3.7 looks like on the production flasher
      (self-programming motor MCUs, the two yellow LEDs, the fail indication,
      the per-sweep report).
- [x] Docs, hardware page: a NoU3.7 section (8 encoder ports, current
      sensing, closed-loop control, silent PWM, polarity, motor MCUs
      programming themselves, the failsafe).
- [x] Docs, API reference: `NoU_Motor` gains the encoder, current-sense and
      closed-loop functions and `setBrakeMode` / `setMotorCurve`; `NoU_Agent`
      gains `getHardware` and `stopMotors`. The motor page also listed four
      functions the library does not have (`setPower`, `setState`,
      `isInverted`, `getOutput`); those entries are removed. Sphinx builds
      with no new warnings.

Still to do:

- [ ] Photos / pinout images of the NoU3.7 for the hardware page (the page
      still shows the older board), including where E1-E8 and the yellow
      LEDs are.
- [ ] The encoder-port pinout on the hardware page is written for the older
      boards; check its pin numbering against the 3.7 connector.
- [ ] Run the FVT build through `flash_motorparty.py` on a fresh 3.7 on the
      real fixture, with motors on all eight ports.
- [ ] Force a motor-MCU failure once (e.g. hold a PY32 in reset) to see the
      fail indication for real.

### Phase 7 - merge and release

- Regression pass on real NoU3.6 (and the oldest sold revision on hand).
- CI: compile every example for `esp32:esp32:alfredo-nou3`, and check the
  generated firmware header is in sync with `firmware/motor-mcu/`.
- Version bump, changelog, merge `nou3.7` into `main`.
