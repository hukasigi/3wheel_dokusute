#pragma once

#include <Arduino.h>

using pin_t = uint8_t;

class LimitSwitch {
    public:
        LimitSwitch(pin_t pin);
        bool active();

    private:
        pin_t pin;
};

LimitSwitch::LimitSwitch(pin_t pin) : pin(pin) {
    pinMode(pin, INPUT);
}

bool LimitSwitch::active() {
    return digitalRead(pin);
}