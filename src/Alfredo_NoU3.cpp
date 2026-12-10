#include "esp32-hal-ledc.h"
#include "Arduino.h"

#include "Alfredo_NoU3_PCA9.h"
#include "Alfredo_NoU3_encoder.h"

#include "Alfredo_NoU3.h"

PCA9685 pca9685;

NoU3_MotorMCU MotorMCU_A(PIN_MCU_A_SWCLK, PIN_MCU_A_SWDIO);
NoU3_MotorMCU MotorMCU_B(PIN_MCU_B_SWCLK, PIN_MCU_B_SWDIO);

// IMU drivers from the AlfredoFusion library. They output chip axes; the
// NoU3 board convention is applied in updateLSM6() / updateMMC5().
AlfredoLSM6 LSM6;
AlfredoMMC5983 MMC5;

NoU_Agent NoU3;

// Task handles for stack analysis
TaskHandle_t lsm6_task_handle = NULL;
TaskHandle_t mmc5_task_handle = NULL;
TaskHandle_t service_light_task_handle = NULL;
TaskHandle_t monitor_task_handle = NULL;
TaskHandle_t motor_mcu_task_handle = NULL;

// Spinlock protecting all public IMU data fields (acceleration, gyroscope,
// magnetometer, roll, pitch, yaw). Writers use portENTER_CRITICAL; readers
// that need a consistent multi-field snapshot should do the same.
static portMUX_TYPE imu_mux = portMUX_INITIALIZER_UNLOCKED;

float fmap(float val, float in_min, float in_max, float out_min, float out_max)
{
    if (in_max == in_min) return out_min;
    return (val - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// Timestamp of the most recent LSM6 data-ready edge, captured in the ISR.
// The measured interval between edges corrects the IMU oscillator error.
static volatile uint32_t lsm6EdgeMicros = 0;

// The ISRs wake their sensor task directly (no polling): each data-ready
// edge sends a task notification, and the task blocks until it arrives.
void interruptRoutineLSM6()
{
    lsm6EdgeMicros = micros();
    if (lsm6_task_handle != NULL)
    {
        BaseType_t higherPriorityWoken = pdFALSE;
        vTaskNotifyGiveFromISR(lsm6_task_handle, &higherPriorityWoken);
        portYIELD_FROM_ISR(higherPriorityWoken);
    }
}
void interruptRoutineMMC5()
{
    if (mmc5_task_handle != NULL)
    {
        BaseType_t higherPriorityWoken = pdFALSE;
        vTaskNotifyGiveFromISR(mmc5_task_handle, &higherPriorityWoken);
        portYIELD_FROM_ISR(higherPriorityWoken);
    }
}

void taskUpdateLSM6(void *pvParameters)
{
    while (true)
    {
        // Block until the data-ready edge (~104 Hz, i.e. every ~9.6 ms).
        // The timeout is a fallback: if edges stop arriving (or one is
        // missed), polling at 5 ms keeps samples flowing at close to the
        // nominal rate, and the read clears data-ready, which re-arms INT1.
        // (5 ms is shorter than the sample period, so in normal operation
        // it fires once mid-period and costs one no-op STATUS read - a
        // deliberate trade for a full-rate degraded mode.)
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
        NoU3.updateLSM6();
    }
}

void taskUpdateMMC5(void *pvParameters)
{
    while (true)
    {
        // Block until the data-ready edge (100 Hz), with a fallback poll.
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        NoU3.updateMMC5();
    }
}

// NoU3.7: keeps both motor MCUs supplied with the current command (which is
// also the heartbeat their motor failsafe watches for) and refreshes their
// status. All SWD traffic after begin() happens here.
void taskMotorMCULink(void *pvParameters)
{
    while (true)
    {
        MotorMCU_A.service();
        MotorMCU_B.service();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void taskUpdateServiceLight(void *pvParameters)
{
    while (true)
    {
        NoU3.updateServiceLight();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// void taskMonitor(void *pvParameters)
// {
//     while (true)
//     {
//         // Periodically check the stack usage for all tasks
//         UBaseType_t lsm6_hwm = uxTaskGetStackHighWaterMark(lsm6_task_handle);
//         UBaseType_t mmc5_hwm = uxTaskGetStackHighWaterMark(mmc5_task_handle);
//         UBaseType_t sl_hwm = uxTaskGetStackHighWaterMark(service_light_task_handle);
//         Serial.printf("Stack HWM (words) - LSM6: %u, MMC5: %u, ServiceLight: %u\n", lsm6_hwm, mmc5_hwm, sl_hwm);
//         vTaskDelay(pdMS_TO_TICKS(2000)); // Check every 2 seconds
//     }
// }

// A warm reset can interrupt an I2C transaction, leaving a device holding SDA
// low. Clock SCL until it releases the line, then send a STOP.
static void recoverI2cBus(uint8_t sdaPin, uint8_t sclPin)
{
    pinMode(sdaPin, INPUT_PULLUP);
    pinMode(sclPin, OUTPUT_OPEN_DRAIN);
    digitalWrite(sclPin, HIGH);
    delayMicroseconds(5);
    for (int i = 0; i < 9 && digitalRead(sdaPin) == LOW; i++)
    {
        digitalWrite(sclPin, LOW);
        delayMicroseconds(5);
        digitalWrite(sclPin, HIGH);
        delayMicroseconds(5);
    }
    // STOP condition: SDA rising while SCL is high
    pinMode(sdaPin, OUTPUT_OPEN_DRAIN);
    digitalWrite(sdaPin, LOW);
    delayMicroseconds(5);
    digitalWrite(sdaPin, HIGH);
}

void NoU_Agent::begin()
{
    recoverI2cBus(PIN_I2C_SDA_QWIIC, PIN_I2C_SCL_QWIIC);
    recoverI2cBus(PIN_I2C_SDA_IMU, PIN_I2C_SCL_IMU);

    Wire.begin(PIN_I2C_SDA_QWIIC, PIN_I2C_SCL_QWIIC, 400000);

    Wire1.begin(PIN_I2C_SDA_IMU, PIN_I2C_SCL_IMU, 400000);
    beginMotors();
    beginIMUs();

    beginServiceLight();

    // Create a low-priority monitoring task to check stack usage
    // xTaskCreatePinnedToCore(taskMonitor, "taskMonitor", 2048, NULL, 1, &monitor_task_handle, 1);
}

void NoU_Agent::beginMotors()
{
    // Boards up to the NoU3.6 drive their motors from a PCA9685 on the IMU
    // I2C bus. The NoU3.7 has two PY32 motor MCUs instead, and reuses the
    // PCA9685's output-enable GPIO as an SWD pin - so find out which board
    // this is before touching any motor pins.
    Wire1.beginTransmission(0x40);
    if (Wire1.endTransmission() == 0)
    {
        hardware = NOU3_HARDWARE_PCA9685;
        pca9685.setupSingleDevice(Wire1, 0x40);
        pca9685.setupOutputEnablePin(12);
        pca9685.enableOutputs(12);
        pca9685.setToFrequency(1526);
        return;
    }

    // Still a NoU3.7 if only one MCU came up; its four ports keep working.
    beginMotorMCUs();
    hardware = (MotorMCU_A.isReady() || MotorMCU_B.isReady()) ? NOU3_HARDWARE_MOTOR_MCU : NOU3_HARDWARE_UNKNOWN;
}

bool NoU_Agent::beginMotorMCUs()
{
    // One reset line is shared by both MCUs. Pulse it so they start from a
    // known state (motors off) no matter what the ESP32 was doing before,
    // then let go: the line has pull-ups and ~200 nF, so give it time to rise.
    pinMode(PIN_MCU_NRST, OUTPUT);
    digitalWrite(PIN_MCU_NRST, LOW);
    delay(2);
    pinMode(PIN_MCU_NRST, INPUT_PULLUP);
    delay(30);

    bool okA = MotorMCU_A.begin();
    bool okB = MotorMCU_B.begin();

    if (!okA && !okB)
    {
        // Nothing there (not a NoU3.7): stop driving the pins.
        MotorMCU_A.swd.end();
        MotorMCU_B.swd.end();
        pinMode(PIN_MCU_NRST, INPUT);
        return false;
    }

    // Created once and never deleted; service() does nothing for an MCU
    // that did not come up.
    if (motor_mcu_task_handle == NULL)
        xTaskCreatePinnedToCore(taskMotorMCULink, "taskMotorMCULink", 4096, NULL, 2, &motor_mcu_task_handle, 1);
    return okA && okB;
}

void NoU_Agent::beginIMUs()
{
    // Restore saved calibration (accel cal, gyro scale). The namespace is
    // the one NoU3 releases have always used, so existing calibrations
    // survive the move to AlfredoFusion.
    fusion.setFlashNamespace("nou3imu");
    fusion.loadCalibrationFromFlash();

    // begin() resets the chip and configures the defaults this library
    // expects: 104 Hz (LSM6_SAMPLE_RATE_HZ), +/-4 g, +/-500 dps.
    if (LSM6.begin(Wire1) == false)
    {
        //Serial.println("LSM6 did not respond.");
    }
    else
    {
        // Tasks are created once and never deleted (deleting a task that is
        // mid-I2C-transaction would leak the Wire1 bus mutex); re-calling
        // beginIMUs() re-initializes the sensor and reuses the task. The
        // task must exist before the interrupt that notifies it is attached.
        if (lsm6_task_handle == NULL)
            xTaskCreatePinnedToCore(taskUpdateLSM6, "taskUpdateLSM6", 4096, NULL, 2, &lsm6_task_handle, 1);
        pinMode(PIN_INTERRUPT_LSM6, INPUT);
        attachInterrupt(digitalPinToInterrupt(PIN_INTERRUPT_LSM6), interruptRoutineLSM6, RISING);
        LSM6.enableInterrupt(); // INT1 pulses on every sample
    }

    // begin() resets the chip and configures the defaults this library
    // expects: continuous mode at 100 Hz (MMC5_SAMPLE_RATE_HZ), 800 Hz
    // bandwidth, auto set/reset.
    if (MMC5.begin(Wire1) == false)
    {
        //Serial.println("MMC5 did not respond.");
    }
    else
    {
        if (mmc5_task_handle == NULL)
            xTaskCreatePinnedToCore(taskUpdateMMC5, "taskUpdateMMC5", 2048, NULL, 2, &mmc5_task_handle, 1);
        pinMode(PIN_INTERRUPT_MMC5, INPUT);
        attachInterrupt(digitalPinToInterrupt(PIN_INTERRUPT_MMC5), interruptRoutineMMC5, RISING);
        MMC5.enableInterrupt();
    }
}

bool NoU_Agent::updateLSM6()
{
    // Snapshot the data-ready timestamp before touching the bus: the I2C
    // reads take a few hundred microseconds, and if the next edge were to
    // land during them it must not get paired with this sample.
    uint32_t edgeUs = lsm6EdgeMicros;

    // One STATUS check, then one 12-byte burst of both sensors.
    float cax, cay, caz, cgx, cgy, cgz;  // chip axes
    if (!LSM6.available() || !LSM6.read(cax, cay, caz, cgx, cgy, cgz))
        return false; // no fresh sample (or bus error); nothing to publish

    // NoU3 board convention: X/Y swapped, Y negated. Accel in g, gyro in rad/s.
    float ax = cay, ay = -cax, az = caz;
    float gx = cgy, gy = -cgx, gz = cgz;

    portENTER_CRITICAL(&imu_mux);
    acceleration_x = ax;
    acceleration_y = ay;
    acceleration_z = az;
    gyroscope_x = gx;
    gyroscope_y = gy;
    gyroscope_z = gz;
    portEXIT_CRITICAL(&imu_mux);

    // Feed the fusion filter (outside the spinlock: it is a few hundred
    // microseconds of math, far too long to hold interrupts off). The
    // measured time between data-ready edges corrects the IMU oscillator
    // error; on a fallback poll the edge timestamp hasn't changed, so dt
    // is 0 and gets gated out by the wrapper.
    if (fusionLastEdgeUs == 0)
        fusion.updateGyro(gx, gy, gz);
    else
        fusion.updateGyro(gx, gy, gz, (uint32_t)(edgeUs - fusionLastEdgeUs) * 1e-6f);
    fusionLastEdgeUs = edgeUs;

    fusion.updateAccel(ax, ay, az);

    updateAngles();

    return true;
}

// Publishes the filter orientation into the roll/pitch/yaw fields. Called
// automatically after every sensor update.
void NoU_Agent::updateAngles()
{
    // NoU3 angle convention (matching what the old gyro integration
    // produced): pitch is rotation about the board X axis, roll about Y,
    // yaw about Z. In standard ZYX terms that swaps the first two names,
    // hence pitch from getRoll() and roll from getPitch(). All in radians.
    // Roll and pitch are absolute (gravity referenced); yaw is relative to
    // the startup heading.
    float yawRaw = fusion.getYaw();
    float rollOut = fusion.getPitch();
    float pitchOut = fusion.getRoll();

    portENTER_CRITICAL(&imu_mux);
    float yawOut = yawRaw - yawReference;
    if (yawOut > (float)PI)
        yawOut -= 2.0f * (float)PI;
    else if (yawOut < -(float)PI)
        yawOut += 2.0f * (float)PI;
    roll = rollOut;
    pitch = pitchOut;
    yaw = yawOut;
    portEXIT_CRITICAL(&imu_mux);
}

bool NoU_Agent::updateMMC5()
{
    // available() checks the measurement-done flag, so the 50 ms fallback
    // poll can't republish a stale sample as fresh. read() clears the flag
    // (re-arming the INT pin) and returns the field in microteslas.
    float mx, my, mz;
    if (!MMC5.available() || !MMC5.read(mx, my, mz))
        return false; // no fresh sample (or bus error); nothing to publish

    // NoU3 board convention: all axes negated
    portENTER_CRITICAL(&imu_mux);
    magnetometer_x = -mx;
    magnetometer_y = -my;
    magnetometer_z = -mz;
    portEXIT_CRITICAL(&imu_mux);

    return true;
}

void NoU_Agent::calibrateIMUs()
{
    // Setting up a robot means putting it down and leaving it alone for a
    // moment anyway - so tie the yaw zero to that: block until the fusion
    // filter detects rest (~1.5 s of stillness), which is also the moment
    // it measures and removes the gyro bias. Yaw is then zeroed at the
    // current heading and starts out drift-free. Roll and pitch are
    // gravity-referenced and are never reset - they always show true tilt.
    if (lsm6_task_handle == NULL)
        return; // no IMU detected; don't wait for a rest that can't come

    while (!fusion.isResting())
        vTaskDelay(pdMS_TO_TICKS(10));

    float yawNow = fusion.getYaw();
    portENTER_CRITICAL(&imu_mux);
    yawReference = yawNow;
    yaw = 0;
    portEXIT_CRITICAL(&imu_mux);
}

void NoU_Agent::stopMotors()
{
    if (hardware == NOU3_HARDWARE_MOTOR_MCU)
    {
        MotorMCU_A.stopMotors();
        MotorMCU_B.stopMotors();
        return;
    }
    pca9685.setAllChannelsDutyCycle(0);
}

void NoU_Agent::beginServiceLight()
{
    if (service_light_task_handle != NULL)
    {
        vTaskDelete(service_light_task_handle);
        service_light_task_handle = NULL;
    }

    ledcAttachChannel(RSL_PIN, RSL_PWM_FREQ, RSL_PWM_RES, RSL_CHANNEL);
    setServiceLight(LIGHT_DISABLED);
    updateServiceLight();

    xTaskCreatePinnedToCore(taskUpdateServiceLight, "taskUpdateServiceLight", 1024, NULL, 2, &service_light_task_handle, 1);
}

void NoU_Agent::setServiceLight(serviceLightState state)
{
    stateServiceLight = state;
}

void NoU_Agent::updateServiceLight()
{
    int dutyLED = 0;

    switch (stateServiceLight)
    {
    case LIGHT_OFF:
        dutyLED = 1;
        break;
    case LIGHT_ON:
        dutyLED = (1 << RSL_PWM_RES) - 1;
        break;
    case LIGHT_ENABLED: {
        unsigned long t = millis() % 1000;
        dutyLED = (t < 500) ? (int)(t * 2) : (int)((1000 - t) * 2);
        break;
    }
    case LIGHT_DISABLED:
        dutyLED = (1 << RSL_PWM_RES) - 1;
        break;
    case LIGHT_CALIBRATING:
        dutyLED = (millis() % 100 < 40) ? (1 << RSL_PWM_RES) - 1 : 1;
        break;
    }
    // Serial.println(dutyLED);
    ledcWrite(RSL_PIN, dutyLED);
}

NoU_Motor::NoU_Motor(uint8_t motorPort)
{
    this->motorPort = motorPort;
    set(0);
}

void NoU_Motor::beginEncoder(int8_t pinA, int8_t pinB)
{
    // the 6 pin pairs are for M2-M7. M1 and M8 do not have encoders
    const uint8_t encoderPinMap[6][2] = {
        {17, 18}, // M2, E2
        {15, 16}, // M3, E3
        {10, 11}, // M4, E5
        {41, 42}, // M5, E4
        {40, 39}, // M6, E6
        {38, 37}  // M7, E1
    };

    if (pinA == -1 || pinB == -1)
    {
        // On the NoU3.7 every motor port has an encoder port, and they are
        // read by the motor MCUs (the old default GPIOs are now the SWD
        // link). Ask for frequent status reads so positions stay fresh.
        if (NoU3.getHardware() == NOU3_HARDWARE_MOTOR_MCU)
        {
            if (this->motorPort < 1 || this->motorPort > 8)
                return;
            mcuEncoder = true;
            mcuForPort().setStatusInterval(NoU3_MotorMCU::STATUS_INTERVAL_ENCODER_MS);
            return;
        }

        if (this->motorPort < 2 || this->motorPort > 7)
            return;

        if (pinA == -1) pinA = encoderPinMap[this->motorPort - 2][0];
        if (pinB == -1) pinB = encoderPinMap[this->motorPort - 2][1];
    }

    this->_encoder.begin(pinA, pinB);
}

int32_t NoU_Motor::getPosition()
{
    if (mcuEncoder)
        return mcuForPort().getPosition((this->motorPort - 1) % 4);
    // Encoders on ESP32 pins: the count itself cannot be turned around, so
    // the reading is.
    int32_t position = this->_encoder.getPosition();
    return encoderInverted ? -position : position;
}

void NoU_Motor::setEncoderInverted(bool isInverted)
{
    this->encoderInverted = isInverted;
    // Only a note for the motor MCU until there is one to send it to, so
    // this is safe on every board and before NoU3.begin().
    if (this->motorPort >= 1 && this->motorPort <= 8)
        mcuForPort().setEncoderInverted((this->motorPort - 1) % 4, isInverted);
}

bool NoU_Motor::getControlFault()
{
    if (!onMotorMCU())
        return false;
    return mcuForPort().controlFault((this->motorPort - 1) % 4);
}

void NoU_Motor::resetPosition()
{
    if (mcuEncoder)
    {
        mcuForPort().resetPosition((this->motorPort - 1) % 4);
        return;
    }
    this->_encoder.resetPosition();
}

void NoU_Motor::beginCurrentSense()
{
    if (NoU3.getHardware() != NOU3_HARDWARE_MOTOR_MCU || this->motorPort < 1 || this->motorPort > 8)
        return;
    mcuForPort().setStatusInterval(NoU3_MotorMCU::STATUS_INTERVAL_ENCODER_MS);
}

float NoU_Motor::getCurrent()
{
    if (NoU3.getHardware() != NOU3_HARDWARE_MOTOR_MCU || this->motorPort < 1 || this->motorPort > 8)
        return 0;
    return mcuForPort().getMotorCurrent((this->motorPort - 1) % 4);
}

bool NoU_Motor::onMotorMCU() const
{
    return NoU3.getHardware() == NOU3_HARDWARE_MOTOR_MCU && this->motorPort >= 1 && this->motorPort <= 8;
}

void NoU_Motor::setVelocityPID(float kP, float kI, float kF)
{
    if (onMotorMCU())
        mcuForPort().setVelocityGains((this->motorPort - 1) % 4, kP, kI, kF);
}

void NoU_Motor::setPositionPID(float kP, float kI, float kD)
{
    if (onMotorMCU())
        mcuForPort().setPositionGains((this->motorPort - 1) % 4, kP, kI, kD);
}

void NoU_Motor::setVelocity(float countsPerSecond)
{
    if (onMotorMCU())
        mcuForPort().setVelocity((this->motorPort - 1) % 4, countsPerSecond);
}

void NoU_Motor::setPosition(int32_t counts)
{
    if (onMotorMCU())
        mcuForPort().setPosition((this->motorPort - 1) % 4, counts);
}

float NoU_Motor::getVelocity()
{
    if (!onMotorMCU())
        return 0;
    return mcuForPort().getVelocity((this->motorPort - 1) % 4);
}

// NoU3.7: ports 1-4 are on motor MCU A, 5-8 on MCU B.
NoU3_MotorMCU &NoU_Motor::mcuForPort()
{
    return (this->motorPort <= 4) ? MotorMCU_A : MotorMCU_B;
}

void NoU_Motor::set(float output)
{
    if (this->motorPort < 1 || this->motorPort > 8) return;

    uint8_t portMap[8][2] = {{4, 5}, {6, 7}, {8, 9}, {10, 11}, {14, 15}, {12, 13}, {2, 3}, {0, 1}};
    // needs to be changed to this at some point
    // uint8_t portMap[8][2] = {{5, 4}, {7, 6}, {9, 8}, {11, 10}, {14, 15}, {12, 13}, {2, 3}, {0, 1}};

    float motorPower = applyCurve(output);

    // NoU3.7: the MCU firmware turns the signed power into PWM, coasting
    // or braking as asked. It also applies setInverted() itself, so that the
    // closed-loop modes turn the same way round as set().
    if (NoU3.getHardware() == NOU3_HARDWARE_MOTOR_MCU)
    {
        mcuForPort().setMotor((this->motorPort - 1) % 4, motorPower, brakeMode);
        return;
    }

    if (inverted)
        motorPower = motorPower * -1;

    float pinZeroDuty = 0;
    float pinOneDuty = 0;

    if (brakeMode)
    {
        if (motorPower <= 0)
        {
            pinZeroDuty = ((abs(motorPower) * -1) + 1) * 100;
            pinOneDuty = 100;
        }
        else
        {
            pinZeroDuty = 100;
            pinOneDuty = ((abs(motorPower) * -1) + 1) * 100;
        }
    }
    else
    {
        if (motorPower >= 0)
        {
            pinZeroDuty = abs(motorPower * 100);
            pinOneDuty = 0;
        }
        else
        {
            pinZeroDuty = 0;
            pinOneDuty = abs(motorPower * 100);
        }
    }

    pca9685.setChannelDutyCycle(portMap[this->motorPort - 1][0], pinZeroDuty);
    pca9685.setChannelDutyCycle(portMap[this->motorPort - 1][1], pinOneDuty);
}

float NoU_Motor::applyCurve(float input) const
{
    float sign = (input == 0) ? 0 : (input > 0 ? 1 : -1);
    float x = fabs(input);

    float range = 1.0f - deadband;
    if (x < deadband || range <= 0.0f)
        return 0;

    float curved = pow(max(fmap(constrain(x, 0, 1), deadband, 1, 0, 1), 0.0f), exponent);
    float output = fmap(curved, 0, 1, minimumOutput, maximumOutput);

    return output * sign;
}

void NoU_Motor::setMotorCurve(float minimumOutput, float maximumOutput, float deadband, float exponent)
{
    setMinimumOutput(minimumOutput);
    setMaximumOutput(maximumOutput);
    setDeadband(deadband);
    setExponent(exponent);
}

void NoU_Motor::setMinimumOutput(float minimumOutput)
{
    this->minimumOutput = constrain(minimumOutput, 0, maximumOutput);
}

void NoU_Motor::setMaximumOutput(float maximumOutput)
{
    this->maximumOutput = constrain(maximumOutput, minimumOutput, 1);
}

void NoU_Motor::setDeadband(float deadband)
{
    deadband = constrain(deadband, 0, 1);
    this->deadband = deadband;
}

void NoU_Motor::setExponent(float exponent)
{
    exponent = max(0.0f, exponent);
    this->exponent = exponent;
}

void NoU_Motor::setInverted(bool isInverted)
{
    this->inverted = isInverted;
    // See setEncoderInverted(): harmless when there is no motor MCU.
    if (this->motorPort >= 1 && this->motorPort <= 8)
        mcuForPort().setMotorInverted((this->motorPort - 1) % 4, isInverted);
}

void NoU_Motor::setBrakeMode(bool isBrakeMode)
{
    this->brakeMode = isBrakeMode;
}

NoU_Servo::NoU_Servo(uint8_t servoPort, uint16_t minPulse, uint16_t maxPulse)
{
    this->minPulse = minPulse;
    this->maxPulse = maxPulse;

    if (servoPort < 1 || servoPort > 6) return;

    switch (servoPort)
    {
    case 1: pin = PIN_SERVO_1; channel = SERVO_1_CHANNEL; break;
    case 2: pin = PIN_SERVO_2; channel = SERVO_2_CHANNEL; break;
    case 3: pin = PIN_SERVO_3; channel = SERVO_3_CHANNEL; break;
    case 4: pin = PIN_SERVO_4; channel = SERVO_4_CHANNEL; break;
    case 5: pin = PIN_SERVO_5; channel = SERVO_5_CHANNEL; break;
    case 6: pin = PIN_SERVO_6; channel = SERVO_6_CHANNEL; break;
    }
    ledcAttachChannel(pin, SERVO_PWM_FREQ, SERVO_PWM_RES, channel);
}

void NoU_Servo::write(float degrees)
{
    writeMicroseconds(fmap(degrees, 0, 180, minPulse, maxPulse));
}

void NoU_Servo::writeMicroseconds(uint16_t pulseLength)
{
    this->pulse = pulseLength;
    ledcWrite(pin, fmap(pulseLength, 0, 20000, 0, (1 << SERVO_PWM_RES) - 1));
}

void NoU_Servo::setMinimumPulse(uint16_t minPulse)
{
    this->minPulse = minPulse;
}

void NoU_Servo::setMaximumPulse(uint16_t maxPulse)
{
    this->maxPulse = maxPulse;
}

uint16_t NoU_Servo::getMicroseconds()
{
    return pulse;
}

float NoU_Servo::getDegrees()
{
    return fmap(pulse, minPulse, maxPulse, 0, 180);
}

NoU_Drivetrain::NoU_Drivetrain(NoU_Motor *leftMotor, NoU_Motor *rightMotor)
    : frontLeftMotor(leftMotor), frontRightMotor(rightMotor),
      rearLeftMotor(nullptr), rearRightMotor(nullptr), drivetrainType(DRIVE_TWO_MOTORS)
{
}

NoU_Drivetrain::NoU_Drivetrain(NoU_Motor *frontLeftMotor, NoU_Motor *frontRightMotor,
                               NoU_Motor *rearLeftMotor, NoU_Motor *rearRightMotor)
    : frontLeftMotor(frontLeftMotor), frontRightMotor(frontRightMotor),
      rearLeftMotor(rearLeftMotor), rearRightMotor(rearRightMotor), drivetrainType(DRIVE_FOUR_MOTORS)
{
}

void NoU_Drivetrain::setMotors(float frontLeftPower, float frontRightPower, float rearLeftPower, float rearRightPower)
{
    if (drivetrainType == DRIVE_FOUR_MOTORS)
    {
        rearLeftMotor->set(rearLeftPower);
        rearRightMotor->set(rearRightPower);
    }
    frontLeftMotor->set(frontLeftPower);
    frontRightMotor->set(frontRightPower);
}

void NoU_Drivetrain::tankDrive(float leftPower, float rightPower)
{
    setMotors(leftPower, rightPower, leftPower, rightPower);
}

void NoU_Drivetrain::arcadeDrive(float throttle, float rotation, bool invertedReverse)
{
    float leftPower = 0;
    float rightPower = 0;
    float maxInput = (throttle > 0 ? 1 : -1) * max(fabs(throttle), fabs(rotation));
    if (throttle > 0)
    {
        if (rotation > 0)
        {
            leftPower = maxInput;
            rightPower = throttle - rotation;
        }
        else
        {
            leftPower = throttle + rotation;
            rightPower = maxInput;
        }
    }
    else
    {
        if (rotation > 0)
        {
            leftPower = invertedReverse ? maxInput : throttle + rotation;
            rightPower = invertedReverse ? throttle + rotation : maxInput;
        }
        else
        {
            leftPower = invertedReverse ? throttle - rotation : maxInput;
            rightPower = invertedReverse ? maxInput : throttle - rotation;
        }
    }
    setMotors(leftPower, rightPower, leftPower, rightPower);
}

void NoU_Drivetrain::curvatureDrive(float throttle, float rotation, bool isQuickTurn)
{
    float angularPower;
    bool overPower;

    if (isQuickTurn)
    {
        if (fabs(throttle) < quickStopThreshold)
        {
            quickStopAccumulator = (1 - quickStopAlpha) * quickStopAccumulator + quickStopAlpha * rotation * 2;
        }
        overPower = true;
        angularPower = rotation;
    }
    else
    {
        overPower = false;
        angularPower = fabs(throttle) * rotation - quickStopAccumulator;

        if (quickStopAccumulator > 1)
            quickStopAccumulator--;
        else if (quickStopAccumulator < -1)
            quickStopAccumulator++;
        else
            quickStopAccumulator = 0;
    }

    float leftPower;
    float rightPower;

    leftPower = throttle + angularPower;
    rightPower = throttle - angularPower;

    if (overPower)
    {
        if (leftPower > 1)
        {
            rightPower -= leftPower - 1;
            leftPower = 1;
        }
        else if (rightPower > 1)
        {
            leftPower -= rightPower - 1;
            rightPower = 1;
        }
        else if (leftPower < -1)
        {
            rightPower -= leftPower + 1;
            leftPower = -1;
        }
        else if (rightPower < -1)
        {
            leftPower -= rightPower + 1;
            rightPower = -1;
        }
    }
    float maxMagnitude = max(fabs(leftPower), fabs(rightPower));
    if (maxMagnitude > 1)
    {
        leftPower /= maxMagnitude;
        rightPower /= maxMagnitude;
    }
    setMotors(leftPower, rightPower, leftPower, rightPower);
}

void NoU_Drivetrain::holonomicDrive(float latest_xVelocity, float latest_yVelocity, float latest_rotation, bool plusConfig)
{
    static float xVelocity = 0;
    static float yVelocity = 0;
    static float rotation = 0;

    if (!isnan(latest_xVelocity)) xVelocity = latest_xVelocity;
    if (!isnan(latest_yVelocity)) yVelocity = latest_yVelocity;
    if (!isnan(latest_rotation)) rotation = latest_rotation;

    if (drivetrainType == DRIVE_TWO_MOTORS)
        return;

    float frontLeftPower = 0;
    float frontRightPower = 0;
    float rearLeftPower = 0;
    float rearRightPower = 0;

    if (plusConfig)
    {
        frontLeftPower = yVelocity - rotation;
        frontRightPower = xVelocity - rotation;
        rearLeftPower = -xVelocity - rotation;
        rearRightPower = -yVelocity - rotation;
    }
    else
    { // X config
        frontLeftPower = xVelocity + yVelocity - rotation;
        frontRightPower = xVelocity - yVelocity - rotation;
        rearLeftPower = -xVelocity + yVelocity - rotation;
        rearRightPower = -xVelocity - yVelocity - rotation;
    }

    float maxMagnitude = max(fabs(frontLeftPower), max(fabs(frontRightPower), max(fabs(rearLeftPower), fabs(rearRightPower))));
    if (maxMagnitude > 1)
    {
        frontLeftPower /= maxMagnitude;
        frontRightPower /= maxMagnitude;
        rearLeftPower /= maxMagnitude;
        rearRightPower /= maxMagnitude;
    }

    setMotors(frontLeftPower, frontRightPower, rearLeftPower, rearRightPower);
}

void NoU_Drivetrain::setMotorCurves(float minimumOutput, float maximumOutput, float deadband, float exponent)
{
    setMinimumOutput(minimumOutput);
    setMaximumOutput(maximumOutput);
    setDeadband(deadband);
    setExponent(exponent);
}

void NoU_Drivetrain::setMinimumOutput(float minimumOutput)
{
    if (drivetrainType == DRIVE_FOUR_MOTORS)
    {
        rearLeftMotor->setMinimumOutput(minimumOutput);
        rearRightMotor->setMinimumOutput(minimumOutput);
    }
    frontLeftMotor->setMinimumOutput(minimumOutput);
    frontRightMotor->setMinimumOutput(minimumOutput);
}

void NoU_Drivetrain::setMaximumOutput(float maximumOutput)
{
    if (drivetrainType == DRIVE_FOUR_MOTORS)
    {
        rearLeftMotor->setMaximumOutput(maximumOutput);
        rearRightMotor->setMaximumOutput(maximumOutput);
    }
    frontLeftMotor->setMaximumOutput(maximumOutput);
    frontRightMotor->setMaximumOutput(maximumOutput);
}

void NoU_Drivetrain::setExponent(float exponent)
{
    if (drivetrainType == DRIVE_FOUR_MOTORS)
    {
        rearLeftMotor->setExponent(exponent);
        rearRightMotor->setExponent(exponent);
    }
    frontLeftMotor->setExponent(exponent);
    frontRightMotor->setExponent(exponent);
}

void NoU_Drivetrain::setDeadband(float deadband)
{
    if (drivetrainType == DRIVE_FOUR_MOTORS)
    {
        rearLeftMotor->setDeadband(deadband);
        rearRightMotor->setDeadband(deadband);
    }
    frontLeftMotor->setDeadband(deadband);
    frontRightMotor->setDeadband(deadband);
}
