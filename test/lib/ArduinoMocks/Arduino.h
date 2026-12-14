#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1

inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return HIGH; }
inline void delay(unsigned long) {}

template <typename T, typename Lower, typename Upper>
inline auto constrain(T value, Lower lower, Upper upper) {
    return value < lower ? lower : (value > upper ? upper : value);
}

class String : public std::string {
  public:
    using std::string::string;
    using std::string::operator=;

    explicit String(unsigned int value) : std::string(std::to_string(value)) {}
};

class MockSerial {
  public:
    void println(const char *) {}
};

inline MockSerial Serial;

template <typename T1, typename T2, typename T3, typename T4, typename T5>
inline auto map(T1 x, T2 in_min, T3 in_max, T4 out_min, T5 out_max) -> decltype(x + out_min) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

