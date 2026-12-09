/**
 * NoU3.7 motor MCU bring-up: program the two PY32F030 chips, blink their
 * LEDs, and exchange data with them while they run.
 *
 * NoU3.begin() does the programming: it compares the PY32 firmware built into
 * this library with what is in each chip and re-flashes it if they differ.
 * After that the two yellow LEDs next to the PY32s blink on their own.
 *
 * Open the Serial Monitor at 115200 baud. Five times a second this sketch sends
 * each MCU a counter and reads back its status (uptime, loop count, and the
 * counter echoed back). Type a number and press enter to change the blink
 * period in milliseconds; 0 turns the LEDs off and 1 turns them solid on.
 */

#include <Alfredo_NoU3.h>

NoU3_MotorMCU *mcus[2] = {&MotorMCU_A, &MotorMCU_B};
const char *names[2] = {"A", "B"};

uint32_t counter = 0;

void printBeginReport() {
    for (int i = 0; i < 2; i++) {
        Serial.printf("MCU %s: ", names[i]);
        if (mcus[i]->isReady()) {
            Serial.printf("running firmware v%lu%s, debug port ID 0x%08lX\n",
                          (unsigned long)mcus[i]->firmwareVersion(),
                          mcus[i]->wasFlashed() ? " (just programmed)" : "",
                          (unsigned long)mcus[i]->swd.idcode());
        } else {
            Serial.printf("NOT running - %s\n", mcus[i]->lastError());
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(2000); // time to open the Serial Monitor

    NoU3.begin();

    if (NoU3.getHardware() == NOU3_HARDWARE_PCA9685) {
        Serial.println("This board has a PCA9685 (NoU3.6 or earlier) - it has no motor MCUs.");
    }
    printBeginReport();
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

        // Send: four words of our choosing
        mcus[i]->setData(counter, millis(), 0xC0FFEE00 + i, 0);

        // Receive: a snapshot of what the PY32 is doing
        NoU3_McuStatus status;
        if (mcus[i]->readStatus(status)) {
            Serial.printf("MCU %s  uptime %lu ms  loops %lu  commands %lu  host %s  led %s  echo %lu\n",
                          names[i],
                          (unsigned long)status.uptimeMs,
                          (unsigned long)status.loopCount,
                          (unsigned long)status.commandCount,
                          (status.flags & NOU3_MCU_FLAG_HOST_ALIVE) ? "alive" : "lost",
                          (status.flags & NOU3_MCU_FLAG_LED_ON) ? "on" : "off",
                          (unsigned long)status.echo[0]);
        } else {
            Serial.printf("MCU %s  read failed: %s\n", names[i], mcus[i]->lastError());
        }
    }
    delay(200); // well inside the MCU's 500 ms "host alive" timeout
}
