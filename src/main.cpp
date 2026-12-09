#include <Arduino.h>
#include "pins.h"
#include "config.h"
#include "radio_input.h"

namespace {
RadioInput radioInput;
uint32_t lastDiagnosticMs = 0;

void releasePowerStagePins() {
    // Keep outputs high-impedance during the receiver-input development stage.
    // The PCB/module hardware must provide external biasing to its verified safe state.
    pinMode(Pins::RELAY_LEFT_REVERSE, INPUT);
    pinMode(Pins::RELAY_RIGHT_REVERSE, INPUT);
    pinMode(Pins::RELAY_BRUSH_REVERSE, INPUT);
    pinMode(Pins::ACTUATOR_RPWM, INPUT);
    pinMode(Pins::ACTUATOR_LPWM, INPUT);
    pinMode(Pins::ACTUATOR_ENABLE, INPUT);
}

void printChannel(const char* name, const RadioChannelReading& channel) {
    Serial.print(name);
    Serial.print('=');
    if (channel.valid) {
        Serial.print(channel.pulseUs);
        Serial.print("us (");
        Serial.print(channel.ageMs);
        Serial.print("ms)");
    } else {
        Serial.print("INVALID");
        if (channel.pulseUs != 0) {
            Serial.print(" last=");
            Serial.print(channel.pulseUs);
            Serial.print("us age=");
            Serial.print(channel.ageMs);
            Serial.print("ms");
        }
    }
}
}

void setup() {
    releasePowerStagePins();
    Serial.begin(Config::SERIAL_BAUD);
    delay(150);

    radioInput.begin();

    Serial.println();
    Serial.println("Гусеничная платформа: диагностика PWM-входов MC8RE-V2");
    Serial.println("CH1 GPIO34 | CH2 GPIO35 | CH3 GPIO32 | CH4 GPIO33");
    Serial.println("ВНИМАНИЕ: это проверка импульсов, не подтверждение RF-связи.");
    Serial.println("Выходы приводов, реле и актуатора не активируются.");
}

void loop() {
    const uint32_t nowMs = millis();
    if (nowMs - lastDiagnosticMs >= 250) {
        lastDiagnosticMs = nowMs;
        const RadioSnapshot snapshot = radioInput.read();

        printChannel("CH1", snapshot.ch1);
        Serial.print(" | ");
        printChannel("CH2", snapshot.ch2);
        Serial.print(" | ");
        printChannel("CH3", snapshot.ch3);
        Serial.print(" | ");
        printChannel("CH4", snapshot.ch4);
        Serial.print(" | all PWM valid: ");
        Serial.println(snapshot.allChannelsValid ? "YES" : "NO");
    }
    delay(1);
}
