// Host-side stand-in for the Bounce button library, used only by `make test`.
// A test sets fake::button_press[pin]; the next update() reports one falling edge.
#ifndef FAKE_BOUNCE_H
#define FAKE_BOUNCE_H

#include "Arduino.h"

class Bounce {
public:
    Bounce(int pin, unsigned long) : pin_(pin) {}

    bool update() {
        edge_ = fake::button_press[pin_];
        fake::button_press[pin_] = false;
        return edge_;
    }
    bool fallingEdge() { return edge_; }
    bool risingEdge() { return false; }

private:
    int pin_;
    bool edge_ = false;
};

#endif  // FAKE_BOUNCE_H
