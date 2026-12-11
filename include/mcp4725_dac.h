#pragma once

#include <stdint.h>
#include <Wire.h>

// Низкоуровневый драйвер MCP4725.
// Запись выполняется только в volatile DAC register (команда 0x40),
// EEPROM микросхемы не перезаписывается.
class Mcp4725Dac {
public:
    bool begin(TwoWire& bus, uint8_t address);
    bool probe();
    bool writeRaw(uint16_t code);

    uint8_t address() const;
    bool isReady() const;

private:
    TwoWire* bus_ = nullptr;
    uint8_t address_ = 0;
    bool ready_ = false;
};
