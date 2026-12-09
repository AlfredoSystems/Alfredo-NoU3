/**
 * NoU3.7 motor MCU link monitor.
 *
 * The NoU3.7 drives its motors from two PY32F030 chips ("MCU A" for ports
 * 1-4, "MCU B" for ports 5-8). NoU3.begin() programs them with the firmware
 * built into this library when needed, and from then on the library keeps
 * talking to them in the background.
 *
 * This sketch does not move any motors. It shows whether both MCUs are
 * running and what they report. Open the Serial Monitor at 115200 baud.
 * Type a number and press enter to change the blink period of the two yellow
 * MCU LEDs in milliseconds; 0 turns them off and 1 turns them solid on.
 */

#include <Alfredo_NoU3.h>

NoU3_MotorMCU *mcus[2] = {&MotorMCU_A, &MotorMCU_B};
const char *names[2] = {"A", "B"};

uint32_t counter = 0;

void setup() {
    Serial.begin(115200);
    delay(2000); // time to open the Serial Monitor

    NoU3.begin();

    if (NoU3.getHardware() == NOU3_HARDWARE_PCA9685) {
        Serial.println("This board has a PCA9685 (NoU3.6 or earlier) - it has no motor MCUs.");
    }
    for (int i = 0; i < 2; i++) {
        Serial.printf("MCU %s: ", names[i]);
        if (mcus[i]->isReady()) {
            Serial.printf("running firmware v%lu%s\n",
                          (unsigned long)mcus[i]->firmwareVersion(),
                          mcus[i]->wasFlashed() ? " (just programmed)" : "");
        } else {
            Serial.printf("NOT running - %s\n", mcus[i]->lastError());
        }
    }
}

void loop() {
    // Type a number to change how the LEDs behave
    if (Serial.available()) {
        long value = Serial.parseInt();
        while (Serial.available()) Serial.read();
        for (int i = 0; i < 2; i++) {
            if (value == 0) mcus[i]->setLed(NOU3_MCU_LED_OFF);
            else if (value == 1) mcus[i]->setLed(NOU3_MCU_LED_ON);
            else mcus[i]->setLed(NOU3_MCU_LED_BLINK, value);
        }
        Serial.printf("LED setting: %ld\n", value);
    }

    counter++;
    for (int i = 0; i < 2; i++) {
        if (!mcus[i]->isReady()) continue;

        // Send a word; the MCU hands it back in its status
        mcus[i]->setEcho(counter);

        NoU3_McuStatus status;
        if (mcus[i]->getStatus(status)) {
            Serial.printf("MCU %s  uptime %lu ms  commands %lu  motors %s  led %s  echo %lu  link errors %lu  restarts %lu\n",
                          names[i],
                          (unsigned long)status.uptimeMs,
                          (unsigned long)status.commandCount,
                          (status.flags & NOU3_MCU_FLAG_HOST_ALIVE) ? "enabled" : "failsafe",
                          (status.flags & NOU3_MCU_FLAG_LED_ON) ? "on" : "off",
                          (unsigned long)status.echo,
                          (unsigned long)mcus[i]->linkErrorCount(),
                          (unsigned long)mcus[i]->mcuResetCount());
        }
    }
    delay(500);
}
