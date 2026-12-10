/**
 * NoU3.7 closed-loop motor control: hold a speed, or go to a position.
 *
 * Needs a NoU3.7 and a motor with an encoder plugged into the encoder port
 * for motor 1. The control loop runs on the NoU3.7's motor MCU 1000 times a
 * second, so it keeps working no matter how busy loop() is.
 *
 * Open the Serial Monitor at 115200 baud and type:
 *     v1500     hold 1500 encoder counts per second (negative = other way)
 *     p2000     go to position 2000 counts and hold it
 *     z         call the current position zero
 *     s         stop (back to plain output, 0)
 *     f / r     plain output forwards / in reverse at half power
 *
 * CHECK THE DIRECTION FIRST. Type f: the position must count UP. If it
 * counts down, change setEncoderInverted(false) below to true. With the
 * wrong direction the motor would run away; the NoU3.7 notices, brakes it and
 * this sketch prints FAULT. Type s to clear the fault.
 *
 * THE GAINS BELOW ARE A STARTING POINT. They were tuned on one small geared
 * motor with nothing attached to it. Every motor and mechanism is different:
 *
 *   Velocity: set kF to 1 / (counts per second at full output) first. That
 *     alone gets close. Then raise kP until the speed holds under load
 *     without buzzing, and add kI to remove what error is left.
 *   Position: raise kP until it gets there briskly, add kD to stop it
 *     overshooting, and only then add a little kI if it stops short.
 */

#include <Alfredo_NoU3.h>

NoU_Motor motor(1);

void setup() {
    Serial.begin(115200);
    NoU3.begin();

    if (NoU3.getHardware() != NOU3_HARDWARE_MOTOR_MCU) {
        delay(2000);
        Serial.println("Closed-loop control needs a NoU3.7.");
    }

    motor.beginEncoder();
    motor.setEncoderInverted(false);  // true if "f" makes the position count down

    //                     kP       kI      kF
    motor.setVelocityPID(0.0006, 0.006, 0.00034);
    //                     kP      kI     kD
    motor.setPositionPID(0.008, 0.05, 0.0004);
}

void loop() {
    if (Serial.available()) {
        char command = Serial.read();
        float value = Serial.parseFloat();
        while (Serial.available()) Serial.read();

        if (command == 'v') motor.setVelocity(value);
        else if (command == 'p') motor.setPosition((int32_t)value);
        else if (command == 'z') motor.resetPosition();
        else if (command == 's') motor.set(0);
        else if (command == 'f') motor.set(0.5);
        else if (command == 'r') motor.set(-0.5);
    }

    Serial.printf("position %ld   speed %.0f counts/s   current %.2f A%s\n",
                  (long)motor.getPosition(), motor.getVelocity(), motor.getCurrent(),
                  motor.getControlFault() ? "   FAULT: stopped, encoder counts the wrong way (see the top of this sketch)" : "");
    delay(100);
}
