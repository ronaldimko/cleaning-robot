#pragma once

#include <Arduino.h>

// Глушитель текстового вывода в Serial Monitor.
// Приём последовательных команд сохранён для совместимости,
// но ни print(), ни println(), ни printf() ничего не передают в терминал.
class TerminalOutputDisabled {
public:
    void begin(unsigned long baudRate) const {
        Serial.begin(baudRate);
    }

    int available() const {
        return Serial.available();
    }

    int read() const {
        return Serial.read();
    }

    template <typename... Args>
    size_t print(Args&&...) const {
        return 0;
    }

    template <typename... Args>
    size_t println(Args&&...) const {
        return 0;
    }

    template <typename... Args>
    size_t printf(Args&&...) const {
        return 0;
    }

    template <typename... Args>
    size_t write(Args&&...) const {
        return 0;
    }

    void flush() const {
        Serial.flush();
    }
};

extern TerminalOutputDisabled terminal;
