// Host-side stand-in for the Arduino/Teensy core, used only by `make test`.
// It gives the firmware sources the calls they use (time, pins, Serial) with
// behaviour a test can control. The firmware build never sees this file.
#ifndef FAKE_ARDUINO_H
#define FAKE_ARDUINO_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <type_traits>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define DEC 10
#define HEX 16

namespace fake {

inline uint32_t now_ms = 0;          // what millis() returns
inline int analog_raw[32] = {0};     // what analogRead(pin) returns (0..1023)
inline uint8_t pin_level[64] = {0};  // last digitalWrite() per pin
inline bool button_press[64] = {0};  // one pending press per pin, read by Bounce
inline long random_offset = 0;       // random(low, high) returns low + this (at most high - 1)

}  // namespace fake

inline uint32_t millis() { return fake::now_ms; }
inline void delay(uint32_t ms) { fake::now_ms += ms; }

inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int level) { fake::pin_level[pin] = (uint8_t)level; }
inline void digitalToggle(int pin) { fake::pin_level[pin] ^= 1; }
inline int analogRead(int pin) { return fake::analog_raw[pin]; }

// Deterministic: the low end of the range, so replies are repeatable. A test
// picks another value with fake::random_offset, e.g. the driving state that
// random(0, 5) selects.
inline long random(long low, long high) {
    long value = low + fake::random_offset;
    return value < high ? value : high - 1;
}

inline long map(long x, long in_min, long in_max, long out_min, long out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

template <class A, class B>
constexpr typename std::common_type<A, B>::type min(A a, B b) { return a < b ? a : b; }

struct FakeSerial {
    template <class T> void print(T) {}
    template <class T> void print(T, int) {}
    template <class T> void println(T) {}
    template <class T> void println(T, int) {}
    void println() {}
};
inline FakeSerial Serial;

#endif  // FAKE_ARDUINO_H
