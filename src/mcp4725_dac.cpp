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

    // MCP4725 Write DAC Register command (C2,C1,C0) = 010.
    // Packet after the I2C address:
    // 0x40 = command, code[11:4], code[3:0] in bits 7:4.
    // EEPROM is intentionally not written.
    bus_->beginTransmission(address_);
    bus_->write(static_cast<uint8_t>(0x40));
    bus_->write(static_cast<uint8_t>((code >> 4) & 0xFF));
    bus_->write(static_cast<uint8_t>((code & 0x0F) << 4));

    ready_ = (bus_->endTransmission() == 0);
    return ready_;
}

uint8_t Mcp4725Dac::address() const {
    return address_;
}

bool Mcp4725Dac::isReady() const {
    return ready_;
}
