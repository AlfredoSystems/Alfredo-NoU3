/**
 * Example code for a robot using a NoU3, meant to test every motor and servo.
 * The NoU3 documentation and tutorials can be found at https://alfredo-nou3.readthedocs.io/
 *
 * On a NoU3.7 it also checks the two motor MCUs at startup, and after every
 * sweep it prints each port's encoder position and peak motor current to the
 * Serial Monitor (115200 baud). If a motor MCU is not running, the service
 * light flashes quickly and the motors are not driven.
 */

#include <Alfredo_NoU3.h>

NoU_Motor motor1(1);
NoU_Motor motor2(2);
NoU_Motor motor3(3);
NoU_Motor motor4(4);
NoU_Motor motor5(5);
NoU_Motor motor6(6);
NoU_Motor motor7(7);
NoU_Motor motor8(8);

NoU_Motor* motors[8] = {&motor1, &motor2, &motor3, &motor4, &motor5, &motor6, &motor7, &motor8};

NoU_Servo servo1(1);
NoU_Servo servo2(2);
NoU_Servo servo3(3);
NoU_Servo servo4(4);

// FVT mode is used for "Functional Verification Testing".
// This is used internally by Alfredo to test all NoU3s before they pass QA testing.
// FVT_MODE is NOT enabled for normal uploads. It is turned on only by the
// production flasher (tools/flash_motorparty.py), which injects -DFVT_MODE at
// compile time. To force it on manually, uncomment the line below.

//#define FVT_MODE

#ifdef FVT_MODE
bool startTest = false;
float motorPeriod = 0.05;
#else
bool startTest = true;
float motorPeriod = 0.2;
#endif

// NoU3.7 only
bool hasMotorMCUs = false;   // this board drives its motors from motor MCUs
bool motorMCUsOk = true;     // ...and both of them are running
float peakCurrent[8];

// NoU3.7: say what the two motor MCUs are doing. Returns true if both are running.
bool reportMotorMCUs() {
    NoU3_MotorMCU* mcus[2] = {&MotorMCU_A, &MotorMCU_B};
    const char* names[2] = {"A (ports 1-4)", "B (ports 5-8)"};
    bool ok = true;
    for (int i = 0; i < 2; i++) {
        if (mcus[i]->isReady()) {
            Serial.printf("Motor MCU %s: OK, firmware v%lu%s\n", names[i],
                          (unsigned long)mcus[i]->firmwareVersion(),
                          mcus[i]->wasFlashed() ? " (programmed just now)" : "");
        } else {
            Serial.printf("Motor MCU %s: FAILED - %s\n", names[i], mcus[i]->lastError());
            ok = false;
        }
    }
    return ok;
}

// NoU3.7: one line per sweep with what the motor MCUs measured.
void reportSweep() {
    Serial.print("positions:");
    for (int i = 0; i < 8; i++) Serial.printf(" %ld", (long)motors[i]->getPosition());
    Serial.print("   peak amps:");
    for (int i = 0; i < 8; i++) {
        Serial.printf(" %.2f", peakCurrent[i]);
        peakCurrent[i] = 0;
    }
    Serial.printf("   link errors: %lu\n",
                  (unsigned long)(MotorMCU_A.linkErrorCount() + MotorMCU_B.linkErrorCount()));
}

void setAll(float i) {
    for (int m = 0; m < 8; m++) motors[m]->set(i);

    servo1.write(map(i*100.0, -100, 100, 0, 180));
    servo2.write(map(i*100.0, -100, 100, 0, 180));
    servo3.write(map(i*100.0, -100, 100, 0, 180));
    servo4.write(map(i*100.0, -100, 100, 0, 180));

    delay(5);
    Serial.println(i);

    if (hasMotorMCUs) {
        for (int m = 0; m < 8; m++) peakCurrent[m] = max(peakCurrent[m], motors[m]->getCurrent());
    }
}

void setup() {
    NoU3.begin();
    Serial.begin(115200);

    pinMode(0, INPUT_PULLUP);
    delay(1000);

    hasMotorMCUs = (NoU3.getHardware() == NOU3_HARDWARE_MOTOR_MCU);
    if (hasMotorMCUs) {
        Serial.println("NoU3.7 detected");
        motorMCUsOk = reportMotorMCUs();
        // Every motor port on a NoU3.7 has an encoder port and current sensing.
        for (int m = 0; m < 8; m++) motors[m]->beginEncoder();
    } else if (NoU3.getHardware() == NOU3_HARDWARE_PCA9685) {
        Serial.println("NoU3.6 or earlier detected");
    } else {
        // Neither a PCA9685 nor a motor MCU answered: the motors cannot work.
        Serial.println("No motor hardware detected");
        reportMotorMCUs();
        motorMCUsOk = false;
    }
}

void loop() {
  if(!motorMCUsOk){
    // Do not pretend to test motors that cannot run. Fast flashing = failed.
    NoU3.setServiceLight(LIGHT_CALIBRATING);
    NoU3.stopMotors();
    reportMotorMCUs();
    delay(1000);
    return;
  }

  if(digitalRead(0) != 1){
    startTest = true;
  }

  if(!startTest){
    NoU3.stopMotors();
  } else {
    NoU3.setServiceLight(LIGHT_ENABLED);

    for (float i = -1; i < 1; i += motorPeriod) {
        setAll(i);
    }
    for (float i = 1; i > -1; i -= motorPeriod) {
        setAll(i);
    }

    if (hasMotorMCUs) reportSweep();
  }
}
