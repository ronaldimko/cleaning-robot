#include <Arduino.h>
#include "pins.h"
#include "config.h"

static void initializeSafeOutputs() {
    pinMode(Pins::RELAY_LEFT_REVERSE, OUTPUT);
    pinMode(Pins::RELAY_RIGHT_REVERSE, OUTPUT);
    pinMode(Pins::RELAY_BRUSH_REVERSE, OUTPUT);
    digitalWrite(Pins::RELAY_LEFT_REVERSE, LOW);
    digitalWrite(Pins::RELAY_RIGHT_REVERSE, LOW);
    digitalWrite(Pins::RELAY_BRUSH_REVERSE, LOW);

    pinMode(Pins::ACTUATOR_RPWM, OUTPUT);
    pinMode(Pins::ACTUATOR_LPWM, OUTPUT);
    pinMode(Pins::ACTUATOR_ENABLE, OUTPUT);
    digitalWrite(Pins::ACTUATOR_RPWM, LOW);
    digitalWrite(Pins::ACTUATOR_LPWM, LOW);
    digitalWrite(Pins::ACTUATOR_ENABLE, LOW);
}

void setup() {
    initializeSafeOutputs();
    Serial.begin(Config::SERIAL_BAUD);
    delay(100);
    Serial.println("Tracked platform controller: safe startup");
    Serial.println("Motor and actuator outputs are disabled in this scaffold.");
}

void loop() {
    // Пока только безопасный запуск. Реальные алгоритмы добавляются после
    // подтверждения аппаратных интерфейсов и калибровки радиоканалов.
    delay(100);
}
