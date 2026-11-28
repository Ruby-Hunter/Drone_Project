#pragma once
#include <stdint.h>

#ifdef UNIT_TEST
#define MOTOR1 1
#define MOTOR2 2
#define MOTOR3 3
#define MOTOR4 4
#define LED_PIN 13
#define DRONE_POWER 5
#define I2C_SCL 6
#define I2C_SDA 7
#else
#define MOTOR1 PA0
#define MOTOR2 PA8
#define MOTOR3 PA9
#define MOTOR4 PA10
#define LED_PIN PC13
#define DRONE_POWER PA4
#define I2C_SCL PB6
#define I2C_SDA PB7
#endif

// Real Time Delays
constexpr uint32_t MAIN_DELAY_MS = 80;                                // Main loop delay
constexpr uint32_t IMU_DELAY_MS = 10;                                 // IMU read delay
constexpr float IMU_DT = 1.0f / static_cast<float>(IMU_DELAY_MS);     // IMU Time delta
constexpr uint32_t SENSOR_DELAY_MS = 20;                              // Sensor read delay
constexpr float SENS_DT = 1.0f / static_cast<float>(SENSOR_DELAY_MS); // Sens Time delta
constexpr uint32_t SERIAL_DELAY_MS = 250;                             // Serial output delay
constexpr uint32_t STARTUP_TIME_MS = 1500;

const uint8_t MAIN_AVERAGE_SAMPLES = MAIN_DELAY_MS / SENSOR_DELAY_MS;
const uint8_t SERIAL_AVERAGE_SAMPLES = SERIAL_DELAY_MS / SENSOR_DELAY_MS;
const uint8_t IMU_SAMPLES_FACTOR = SENSOR_DELAY_MS / IMU_DELAY_MS;

// Conversion factors
const float TWO_GS_FORCE = 16384.0f;
const float GYRO_DPS = 131.0f;                        // Divide raw data by this for Degrees Per Second (DPS)
const float PRESSURE_CHANGE_TO_ALTITUDE_MM = 0.0001f; // 1 hPa = 0.01 m altitude

// Thresholds
const float ALTITUDE_THRESHOLD_MM = 10.0f;  // in mm
const float MOTION_THRESHOLD = 0.03f;       // in G's
const float PRESSURE_THRESHOLD_HPA = 0.01f; // In hPa
const uint8_t MOVEMENT_THRESHOLD = 10;

// PID Constants
const long MAX_PWM_CHANGE = 8;
const uint8_t NUM_DATA_VALS = 60; // How many past sensor vals stored for I term

const float DESIRED_ROLL = 0.0f;
const float DESIRED_PITCH = 0.0f;
const float DESIRED_YAW = 0.0f;

const float P_PITCH = 3.2;
const float I_PITCH = 2;
const float D_PITCH = 0.5;

const float P_ROLL = 3.2;
const float I_ROLL = 2;
const float D_ROLL = 0.5;

const float P_ALTITUDE = 0.8;
const float I_ALTITUDE = 0.5;
const float D_ALTITUDE = 0.2;

const float P_YAW = 2;
const float I_YAW = 1;
const float D_YAW = 0.5;

// Sensor Constants
const float ALPHA = 0.46;
const float ACCEL_LP_MAX_G = 0.3; // LP = Low Pass
const float GYRO_LP_MAX_DPS = 25; // LP = Low Pass

// Take off Constants
const int16_t TAKEOFF_DELTA_MM = 20;

// Motor speed constants (in microseconds)
const uint16_t STOP_SPEED = 1000;
const uint16_t START_SPEED = 1150;
const uint16_t MIN_HOVER_SPEED = 1150;
const uint16_t MAX_HOVER_SPEED = 1600;
const uint16_t MAX_SPEED = 1650;

// Other constants
const int16_t TAKEOFF_HEIGHT_MM = 600;  // Target height for takeoff in mm
const int16_t LANDING_DISTANCE_MM = 60; // Distance from sensor that triggers landing sequence

// When the drone goes above this height, initiate landing sequence
const float HEIGHT_LIMIT_HPA = TAKEOFF_HEIGHT_MM * 3 * PRESSURE_CHANGE_TO_ALTITUDE_MM;