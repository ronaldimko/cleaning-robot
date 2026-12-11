#include "mcp4725_dac.h"

bool Mcp4725Dac::begin(TwoWire& bus, uint8_t address) {
    if (address < 0x08 || address > 0x77) {
        bus_ = nullptr;
        address_ = 0;
        ready_ = false;
        return false;
    }

    bus_ = &bus;
    address_ = address;
    ready_ = probe();
    return ready_;
}

bool Mcp4725Dac::probe() {
    if (bus_ == nullptr || address_ == 0) {
        ready_ = false;
        return false;
    }

    bus_->beginTransmission(address_);
    ready_ = (bus_->endTransmission() == 0);
    return ready_;
}

bool Mcp4725Dac::writeRaw(uint16_t code) {
    if (code > 4095 || !probe()) {
        return false;
    }

    // MCP4725 Write DAC Register command 0x40:
    // command, D11..D8, D7..D0. EEPROM write is intentionally not used.
    bus_->beginTransmission(address_);
    bus_->write(static_cast<uint8_t>(0x40));
    bus_->write(static_cast<uint8_t>((code >> 8) & 0x0F));
    bus_->write(static_cast<uint8_t>(code & 0xFF));

    ready_ = (bus_->endTransmission() == 0);
    return ready_;
}

uint8_t Mcp4725Dac::address() const {
    return address_;
}

bool Mcp4725Dac::isReady() const {
    return ready_;
}
