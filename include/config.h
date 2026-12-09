#pragma once
#include <Arduino.h>

namespace Config {
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint8_t DAC_LEFT_ADDRESS = 0x60;
constexpr uint8_t DAC_RIGHT_ADDRESS = 0x61;
constexpr uint8_t DAC_BRUSH_ADDRESS = 0x60;
constexpr uint32_t RADIO_SIGNAL_TIMEOUT_MS = 100; // Предварительно; откалибровать по приёмнику.
// Выходы силового управления остаются отключёнными, пока интерфейсы не подтверждены.
constexpr bool DRIVE_OUTPUTS_ENABLED = false;
constexpr bool ACTUATOR_OUTPUTS_ENABLED = false;
}
