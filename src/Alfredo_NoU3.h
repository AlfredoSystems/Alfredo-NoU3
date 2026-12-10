#pragma once

#include <inttypes.h>

// Installing through the Library Manager pulls AlfredoFusion in
// automatically, but a ZIP or git install does not - fail with instructions
// instead of a bare missing-include error.
#if !__has_include(<AlfredoFusion.h>)
#error "Alfredo-NoU3 needs the AlfredoFusion library. In the Arduino IDE: Sketch > Include Library > Manage Libraries, search 'AlfredoFusion' and install it."
#endif
#include <AlfredoFusion.h>

#include "Alfredo_NoU3_PCA9.h"
#include "Alfredo_NoU3_encoder.h"
#include "Alfredo_NoU3_MotorMCU.h"

// The IMU sensor fusion class now lives in the AlfredoFusion library.
typedef AlfredoVQF NoU3_VQF;

const int PIN_SNS_VERSION = 1;
const int PIN_SNS_VIN = 2;

const int PIN_SERVO_1 = 4;
const int PIN_SERVO_2 = 5;
const int PIN_SERVO_3 = 6;
const int PIN_SERVO_4 = 7;
const int PIN_SERVO_5 = 8;
const int PIN_SERVO_6 = 9;

const int PIN_I2C_SDA_QWIIC = 33;
const int PIN_I2C_SCL_QWIIC = 34;
const int PIN_I2C_SDA_IMU = 35;
const int PIN_I2C_SCL_IMU = 36;

const int RSL_PIN = 45;

const int PIN_INTERRUPT_LSM6 = 48;
const int PIN_INTERRUPT_MMC5 = 47;

// NoU3.7 only: SWD pins of the two PY32F030 motor MCUs, and their shared
// reset line. On older boards these GPIOs are encoder / PCA9685 pins.
const int PIN_MCU_A_SWCLK = 10;
const int PIN_MCU_A_SWDIO = 11;
const int PIN_MCU_B_SWCLK = 12;
const int PIN_MCU_B_SWDIO = 13;
const int PIN_MCU_NRST = 14;

// IMU configuration (see beginIMUs)
const float LSM6_SAMPLE_RATE_HZ = 104;  // accel + gyro ODR
const int MMC5_SAMPLE_RATE_HZ = 100;    // magnetometer continuous mode rate

// PWM Configuration
const int SERVO_PWM_RES = 12; // bits
const int SERVO_PWM_FREQ = 50; // Hz
const int RSL_PWM_RES = 10; // bits
const int RSL_PWM_FREQ = 1000; // Hz

const int RSL_CHANNEL = 1;
const int SERVO_1_CHANNEL = 2;
const int SERVO_2_CHANNEL = 3;
const int SERVO_3_CHANNEL = 4;
const int SERVO_4_CHANNEL = 5;
const int SERVO_5_CHANNEL = 6;
const int SERVO_6_CHANNEL = 7;

typedef enum {
    LIGHT_OFF,
    LIGHT_ON,
    LIGHT_DISABLED,
    LIGHT_ENABLED,
    LIGHT_CALIBRATING
} serviceLightState;

// Which motor hardware NoU3.begin() found.
typedef enum {
    NOU3_HARDWARE_UNKNOWN = 0,  // nothing answered (or begin() not called yet)
    NOU3_HARDWARE_PCA9685,      // NoU3.6 and earlier: PCA9685 PWM chip
    NOU3_HARDWARE_MOTOR_MCU     // NoU3.7: two PY32F030 motor MCUs
} NoU3_Hardware;

typedef enum {
    DRIVE_TWO_MOTORS = 0,
    DRIVE_FOUR_MOTORS = 1
} DrivetrainType;

class NoU_Agent {
    public:
		void begin();

		void beginMotors();

        // NoU3.7: reset both PY32 motor MCUs, update their firmware if it
        // differs from the copy in this library, and start them. Called by
        // beginMotors() when no PCA9685 is found. Returns true if both are up.
        bool beginMotorMCUs();

        // Which generation of board this is, detected in beginMotors().
        NoU3_Hardware getHardware() { return hardware; }
		void beginIMUs();
        bool updateIMUs() __attribute__((unavailable("Delete this function call, this function is obsolete and removed. IMU updates are now automatic.")));
        bool updateLSM6();
        bool updateMMC5();

        void updateAngles();

        // Blocks until the robot has been still long enough for the fusion
        // filter to detect rest and measure the gyro bias (~1.5 s), then
        // zeroes yaw at the current heading. Call it in setup() with the
        // robot sitting in its starting orientation. Returns immediately if
        // no IMU was detected.
        void calibrateIMUs();

        // IMU sensor fusion (VQF, 6DOF - the magnetometer is never used):
        // quaternion, rest detection, automatic gyro bias calibration,
        // optional calibration hooks, and flash persistence. The library
        // feeds it sensor samples automatically; sketches call it directly,
        // e.g. NoU3.fusion.getQuaternion(w, x, y, z). See AlfredoFusion's
        // AlfredoFusion_VQF.h.
        AlfredoVQF fusion{LSM6_SAMPLE_RATE_HZ};

		float getBatteryVoltage(){ return analogReadMilliVolts(PIN_SNS_VIN) * 0.001 * 7.818; };
		float getVersionVoltage(){ return analogReadMilliVolts(PIN_SNS_VERSION) * 0.001 ; };

        void stopMotors();

        void beginServiceLight();
        void setServiceLight(serviceLightState state);
        void updateServiceLight();

        // Raw sensor data: accel in g, gyro in rad/s (bias not removed -
        // the fusion filter handles bias internally; its estimate is
        // available via NoU3.fusion.getGyroBias()).
        float acceleration_x=0, acceleration_y=0, acceleration_z=0;
        float gyroscope_x=0, gyroscope_y=0, gyroscope_z=0;
        // Raw magnetometer data, for legacy boards only: the latest NoU3
        // has no magnetometer, and it is never used in sensor fusion.
        float magnetometer_x=0, magnetometer_y=0, magnetometer_z=0;

        float roll = 0, pitch = 0, yaw = 0;

        volatile serviceLightState stateServiceLight;

    private:
        NoU3_Hardware hardware = NOU3_HARDWARE_UNKNOWN;
        float yawReference = 0;  // published yaw = filter yaw - this (guarded by the IMU spinlock)
        uint32_t fusionLastEdgeUs = 0;  // previous data-ready edge timestamp
};

class NoU_Motor {
    public:
        NoU_Motor(uint8_t motorPort);
        void set(float output);
        void setInverted(bool isInverted);
        void setBrakeMode(bool isBrakeMode);
        void setMotorCurve(float minimumOutput, float maximumOutput, float deadband, float exponent);
        void setMinimumOutput(float minimumOutput);
        void setMaximumOutput(float maximumOutput);
        void setExponent(float exponent);
        void setDeadband(float deadband);

        // Start reading this motor's encoder. With no arguments it uses the
        // encoder port that belongs to this motor port: 2-7 on boards up to
        // the NoU3.6, all of 1-8 on the NoU3.7. Call it after NoU3.begin().
        // Pass two ESP32 GPIO numbers to read an encoder wired elsewhere.
        void beginEncoder(int8_t pinA = -1, int8_t pinB = -1);
        int32_t getPosition();
        void resetPosition();
        // Makes the encoder count the other way. Use it when a positive
        // set() makes getPosition() go down: the closed-loop functions
        // below need it to go up. On the NoU3.7 the position does not jump
        // when this changes; on older boards its sign flips, so call it
        // before using the position.
        void setEncoderInverted(bool isInverted);

        // NoU3.7 only (0 on older boards, which cannot measure it): current
        // through this motor in amps while it is being driven. It rises
        // with load and peaks when the motor is stalled; it reads 0 while
        // the output is 0. Call beginCurrentSense() once first so readings
        // are refreshed often (beginEncoder() has the same effect).
        void beginCurrentSense();
        float getCurrent();

        // NoU3.7 only: closed-loop control, run on the motor MCU 1000 times
        // a second so it does not depend on how fast loop() runs. The motor
        // needs an encoder: call beginEncoder() first, then set gains (they
        // start at 0, which does nothing). Speeds are encoder counts/second
        // and positions are encoder counts, the same as getPosition().
        // Calling set() goes back to plain output. On older boards these do
        // nothing and getVelocity() returns 0.
        //
        // Directions: setInverted() turns the closed-loop modes around the
        // same way it turns set() around. The loops only work if a positive
        // set() makes getPosition() count up; if it counts down, call
        // setEncoderInverted(true). Get that wrong and the motor would run
        // away at full speed, so the motor MCU watches for it, brakes the
        // motor and raises getControlFault().
        //
        //   velocity: output = kF * target + kP * error + kI * (error over time)
        //   position: output = kP * error + kI * (error over time) - kD * speed
        void setVelocityPID(float kP, float kI, float kF);
        void setPositionPID(float kP, float kI, float kD);
        void setVelocity(float countsPerSecond);
        void setPosition(int32_t counts);
        float getVelocity();
        // True after the motor MCU stopped a closed-loop runaway on this
        // motor (see above). Fix the encoder direction; the fault clears
        // when you do, or on the next set().
        bool getControlFault();

    private:
        float applyCurve(float output) const;
        NoU3_MotorMCU &mcuForPort();
        bool onMotorMCU() const;
        uint8_t motorPort;
        bool inverted = false;
        bool brakeMode = false;
        float minimumOutput = 0;
        float maximumOutput = 1;
        float exponent = 1;
        float deadband = 0;

        Encoder _encoder;
        // NoU3.7: this port's encoder is read by its motor MCU, not by
        // the ESP32-side Encoder above.
        bool mcuEncoder = false;
        bool encoderInverted = false;
};

class NoU_Servo {
    public:
        NoU_Servo(uint8_t servoPort, uint16_t minPulse = 540, uint16_t maxPulse = 2300);
        void write(float degrees);
        void writeMicroseconds(uint16_t pulseLength);
        void setMinimumPulse(uint16_t minPulse);
        void setMaximumPulse(uint16_t maxPulse);
        uint16_t getMicroseconds();
        float getDegrees();
    private:
        uint8_t pin = 0;
        uint8_t channel = 0;
        uint16_t minPulse;
        uint16_t maxPulse;
        uint16_t pulse = 0;
};

class NoU_Drivetrain {
    public:
        NoU_Drivetrain(NoU_Motor* leftMotor, NoU_Motor* rightMotor);
        NoU_Drivetrain(NoU_Motor* frontLeftMotor, NoU_Motor* frontRightMotor,
                        NoU_Motor* rearLeftMotor, NoU_Motor* rearRightMotor);
        void tankDrive(float leftPower, float rightPower);
        void arcadeDrive(float throttle, float rotation, bool invertedReverse = false);
        void curvatureDrive(float throttle, float rotation, bool isQuickTurn = true);
        void holonomicDrive(float xVelocity, float yVelocity, float rotation, bool plusConfig = false);
        void setMotorCurves(float minimumOutput, float maximumOutput, float deadband, float exponent);
        void setMinimumOutput(float minimumOutput);
        void setMaximumOutput(float maximumOutput);
        void setExponent(float Exponent);
        void setDeadband(float Deadband);
    private:
        void setMotors(float frontLeftPower, float frontRightPower, float rearLeftPower, float rearRightPower);
        NoU_Motor *frontLeftMotor;
        NoU_Motor *frontRightMotor;
        NoU_Motor *rearLeftMotor;
        NoU_Motor *rearRightMotor;
        DrivetrainType drivetrainType;
        float quickStopThreshold = 0.2;
        float quickStopAlpha = 0.1;
        float quickStopAccumulator = 0;
};

extern NoU_Agent NoU3;
extern AlfredoLSM6 LSM6;
extern AlfredoMMC5983 MMC5;

extern PCA9685 pca9685;

// NoU3.7 motor MCUs: A drives motor ports 1-4, B drives 5-8.
extern NoU3_MotorMCU MotorMCU_A;
extern NoU3_MotorMCU MotorMCU_B;
