#pragma once
#include <Arduino.h>

namespace SafetyConfig {
constexpr uint32_t REVERSE_STOP_DWELL_MS = 1000; // Заглушка, не подтверждённое значение.
constexpr uint32_t REVERSE_CONTACT_SETTLE_MS = 250; // Заглушка, проверить по компонентам.
}
