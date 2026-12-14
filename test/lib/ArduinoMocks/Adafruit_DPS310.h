#pragma once
#include <stdint.h>
#include "Wire.h"

struct sensors_event_t {
    union {
        float pressure;
        float temperature;
        float altitude;
    };
};

enum dps310_rate_t { DPS310_4HZ, DPS310_64HZ };
enum dps310_oversample_t { DPS310_4SAMPLES };

class Adafruit_DPS310 {
public:
    bool begin_I2C(uint8_t, TwoWire* = nullptr) { return true; }
    void configurePressure(dps310_rate_t, dps310_oversample_t) {}
    void configureTemperature(dps310_rate_t, dps310_oversample_t) {}
    bool pressureAvailable() { return true; }
    bool getEvents(sensors_event_t* temp, sensors_event_t* pressure) {
        if (temp) {
            temp->temperature = 20.0f;
        }
        if (pressure) {
            pressure->pressure = 1000.0f;
        }
        return true;
    }
    float readAltitude(float) { return 1.25f; }
};
