/*
Filename: main.cpp
Desc:     Runs the main program, setting everything up and then ticking a SyncSM
          every MAIN_DELAY_MS ms.
*/

#include "config.h"
#include "motor_control.hpp"
#include "remote_control.h"
#include "sensors.hpp"
#include "utils.h"
#include <Arduino.h>
#include <Servo.h>
#include <cmath>
#include <cstring>

SensorData sData{}; // Most recent sensor data
SensorData serialData{};
SensorDataHistory sDataHist{}; // History of sensor data for PID control

MotorControl motors;

float basePressure, hoverPressure;
float altitude;

float target_pitch = DESIRED_PITCH;
float target_roll = DESIRED_ROLL;
int16_t target_height_mm = LANDING_DISTANCE_MM * 2;

// For Sending to Saleae
int16_t pwmx, pwmy, pwmz, pwmdist, pwmpres;

// State Machine states
enum State { OFF, INIT, STARTING, TAKEOFF, HOVERING, FLYING, LANDING, TESTING };
uint8_t currentState = OFF;

struct Ticks {
    uint32_t main{0};
    uint32_t serial{0};
    uint32_t sensor{0};
};
Ticks ticks{};

struct Counts {
    uint32_t power_off = 0; // If read 10 consecutive power offs, switch to OFF state
    uint32_t starting = 0;  // If sensors are stable MAX_STARTUP_COUNT times, takeoff
    uint32_t landing = 0;   // If drone is below LANDING_DISTANCE_MM for MAX_LANDED_COUNT times, stop motors
};
Counts counts;

msgData msg;

/* ----- FUNCTION DECLARATIONS ----- */
void setupPins();
void setupRC();
void setupSerial();
void stateChanges();
void stateActions();
void stateMachine();
bool reachedTakeoffHeight();
bool outsideHoveringHeight();
bool landSignal();
bool reachedLandingDist();
void readSensorData();
void sendLogs(const SensorData &data);
void sendReadings(const SensorData &data);
SensorData averageHistory(const SensorDataHistory &history, uint8_t sampleCount);
void rcISR();
void tripleBlink();
void fiveBlink();

void setup() {
    setupPins();
    setupSerial();

    motors.motorInit();
    Serial.println("Servos initialized");

    setupSensors();
    // setupRC();
    Serial.println("Setup complete");
    tripleBlink();
    delay(1000);
}

void loop() { // Main loop runs every MAIN_DELAY_MS ms
    if (millis() - ticks.main >= MAIN_DELAY_MS) {
        ticks.main = millis();
        stateMachine();
        // Serial.println("Tick");
    }

    if (millis() - ticks.serial >= SERIAL_DELAY_MS) {
        ticks.serial = millis();
        serialData = averageHistory(sDataHist, SERIAL_AVERAGE_SAMPLES);
        sendReadings(serialData);
        // sendLogs(serialData);
    }

    if (currentState >= STARTING) {
        if (millis() - ticks.sensor >= SENSOR_DELAY_MS) { // TODO: Check how long reading sensors takes
            ticks.sensor = millis();
            readSensorData();
        }
    }
}

// MARK: SETUP FUNCS
void setupPins() {
    pinMode(DRONE_POWER, INPUT);
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(PC13, HIGH); // LED off
}

void setupRC() { remote_control_init(&msg); }

void setupSerial() {
    Serial.begin(115200);
    delay(3000);
    if (Serial) {
        Serial.println("USB CDC initialized");
        tripleBlink();
        delay(500);
        tripleBlink();
    }
    Serial.println("USB CDC setup complete");
}

// MARK: STATE MACH
void stateMachine() {                // State machine for drone
    if (!digitalRead(DRONE_POWER)) { // Failsafe
        counts.power_off++;
        if (counts.power_off > 10) {
            // Serial.println("=========== Power off detected ===========");
            if (currentState != OFF && currentState != TESTING) {
                currentState = OFF;
                motors.stopMotors();
            }
        }
    } else {
        counts.power_off = 0;
    }

    stateChanges();

    stateActions();
}

void stateChanges() {
    switch (currentState) {
    case OFF:
        if (digitalRead(DRONE_POWER)) {
            currentState = INIT;
        }
        break;

    case INIT:
        currentState = STARTING;
        break;

    case STARTING:
        if (1) {
            // Serial.println("+ Readings Stable, ready for takeoff");
            if (++counts.starting >= MAX_STARTUP_COUNT &&
                basePressure > 0.0f) { // If readings have been stable, takeoff
                Serial.println("+ Readings Stable, ready for takeoff");
                setBasePressure(basePressure);
                counts.starting = 0;
                currentState = TAKEOFF;
            }
        } else {
            counts.starting = 0;
        }
        break;

    case TAKEOFF:
        if (reachedTakeoffHeight()) {
            currentState = HOVERING;
        }
        break;

    case HOVERING:
        if (outsideHoveringHeight()) {
            // If drone is close to ground, too high, or pressure sensor is malfunctioning, land
            currentState = LANDING;
        }
        // else if(!isStable(msg)){
        //   currentState = FLYING;
        // }
        break;

    case FLYING:
        if (landSignal()) {
            currentState = LANDING;
        } else if (isStable(msg)) {
            currentState = HOVERING;
        }
        break;

    case LANDING:
        if (reachedLandingDist()) {
            if (++counts.landing >= MAX_LANDED_COUNT) {
                counts.landing = 0;
                motors.stopMotors();
                motors.writeESCs();
                currentState = TESTING;
                fiveBlink();
            }
        } else {
            counts.landing = 0;
        }

        break;
    }
}

void stateActions() {
    switch (currentState) {
    case OFF:
        // Serial.println("--- Motors off ---");
        digitalWrite(LED_PIN, HIGH);
        motors.stopMotors();
        break;

    case INIT:
        Serial.println("--- INIT ---");
        motors.stopMotors();
        fiveBlink();
        delay(STARTUP_TIME_MS); // Wait for ESCs to initialize
        break;

    case STARTING:
        // Serial.println("--- Starting ---");
        motors.setSpeed(START_SPEED);
        motors.writeESCs();
        readPressure(sData);
        if (sData.pressure.pressure > 0.0f) {
            alphaFilter(basePressure, sData.pressure.pressure);
        }
        break;

    case TAKEOFF:
        // Serial.println("--- Takeoff ---");

        // Balance pitch, roll, height
        motors.balancePitch(sDataHist, target_pitch);
        motors.balanceRoll(sDataHist, target_roll);
        motors.balanceAltitude(sDataHist, target_height_mm);

        // Increase takeoff target gradually up to target height, balance height
        if (target_height_mm < TAKEOFF_HEIGHT_MM) {
            target_height_mm += TAKEOFF_DELTA_MM;
        }

        // Limit PWM signals to general hover ranges
        motors.constrain_hover_pwm();
        motors.writeESCs();
        break;

    case HOVERING:
        // Serial.println("--- Hovering ---");

        // Balance pitch, roll, height
        motors.balancePitch(sDataHist, target_pitch);
        motors.balanceRoll(sDataHist, target_roll);
        motors.balanceAltitude(sDataHist, target_height_mm);

        // Limit PWM signals to general hover ranges
        motors.constrain_hover_pwm();
        motors.writeESCs();
        break;

    case FLYING:
        // Serial.println("--- Flying ---");

        // bool conn = receiveCommand();
        // if !conn for a set amount of time:
        // balance at DESIRED values, etc balance target values

        // Balance drone at target values
        motors.balancePitch(sDataHist, target_pitch); // Keep balanced if no move command, else move
        motors.balanceRoll(sDataHist, target_roll);
        motors.balanceAltitude(sDataHist, target_height_mm);

        motors.writeESCs();
        break;

    case LANDING:
        // Serial.println("--- Landing Sequence ---");
        digitalWrite(LED_PIN, HIGH);

        motors.balancePitch(sDataHist, target_pitch);
        motors.balanceRoll(sDataHist, target_roll);
        motors.balanceAltitude(sDataHist, target_height_mm);

        if (target_height_mm >= LANDING_DISTANCE_MM) {
            target_height_mm -= TAKEOFF_DELTA_MM;
        }

        motors.writeESCs();
        break;

    case TESTING: // Just read values and print them
        // Serial.println("--- Testing ---");
        digitalWrite(LED_PIN, HIGH);
        motors.stopMotors();
        motors.writeESCs();

        // delay(500 - MAIN_DELAY_MS);
        break;
    }
}

// MARK: LOGIC CHECKS

bool reachedTakeoffHeight() { // Returns true if drone is at or above takeoff height
    return {sDataHist.avgLidarDist - SENSOR_HEIGHT_MM >= TAKEOFF_HEIGHT_MM - ALTITUDE_THRESHOLD_MM};
}

bool outsideHoveringHeight() { // Returns true if drone is outside of its min/max height
    return {landSignal() || sData.altitude_mm > HEIGHT_LIMIT_MM};
}

bool landSignal() { // Returns true if signal to land has been recieved
    return {sDataHist.avgLidarDist < LANDING_DISTANCE_MM};
}

bool reachedLandingDist() {
    return (sDataHist.avgLidarDist - SENSOR_HEIGHT_MM) < LANDING_DIST_FLOAT_MM + ALTITUDE_THRESHOLD_MM;
}

// MARK: SENS READS
void readSensorData() {
    readSensors(sData);
    sDataHist.advanceIndex();
    sDataHist.updateHistory(sData);
}

void sendLogs(const SensorData &data) {
    Serial.print("DATA,");
    Serial.print(millis());
    Serial.print(",");
    Serial.print(data.imudata.accel_x_g, 4);
    Serial.print(",");
    Serial.print(data.imudata.accel_y_g, 4);
    Serial.print(",");
    Serial.print(data.imudata.accel_z_g, 4);
    Serial.print(",");
    Serial.print(data.imudata.gyro_x_dps, 3);
    Serial.print(",");
    Serial.print(data.imudata.gyro_y_dps, 3);
    Serial.print(",");
    Serial.print(data.imudata.gyro_z_dps, 3);
    Serial.print(",");
    Serial.print(data.lidar_distance_mm);
    Serial.print(",");
    Serial.println(data.pressure.pressure, 4);
}

void sendReadings(const SensorData &data) { // Send readings to Operator
    if (!Serial)
        return;

    static String out_string;
    out_string.reserve(512);
    out_string = "";

    out_string += motors.printSpeeds();

    out_string += "State: -- ";
    switch (currentState) {
    case OFF:
        out_string += "OFF";
        break;
    case INIT:
        out_string += "INIT";
        break;
    case STARTING:
        out_string += "STARTING";
        break;
    case TAKEOFF:
        out_string += "TAKEOFF";
        break;
    case HOVERING:
        out_string += "HOVERING";
        break;
    case FLYING:
        out_string += "FLYING";
        break;
    case LANDING:
        out_string += "LANDING";
        break;
    case TESTING:
        out_string += "TESTING";
        break;
    }
    out_string += " --\r\n";

    out_string += "   Acc X (g): ";
    out_string += String(data.imudata.accel_x_g);
    out_string += " | Acc Y (g): ";
    out_string += String(data.imudata.accel_y_g);
    out_string += " | Acc Z (g): ";
    out_string += String(data.imudata.accel_z_g);
    out_string += " | Gyro X (dps): ";
    out_string += String(data.imudata.gyro_x_dps);
    out_string += " | Gyro Y (dps): ";
    out_string += String(data.imudata.gyro_y_dps);
    out_string += " | Gyro Z (dps): ";
    out_string += String(data.imudata.gyro_z_dps);
    out_string += "\r\n";

    out_string += "   Dist (mm): ";
    out_string += String(data.lidar_distance_mm);
    out_string += " | DistCorr (mm): ";
    out_string += String(correctAltitude(data.lidar_distance_mm, data.imudata.accel_x_g, data.imudata.accel_y_g));
    out_string += " | BasPres (hPa): ";
    out_string += String(basePressure);
    out_string += " | Pres (hPa): ";
    out_string += String(data.pressure.pressure);
    out_string += " | Alt (mm): ";
    out_string += String((data.pressure.pressure - basePressure) / PRESSURE_CHANGE_TO_ALTITUDE_MM);
    out_string += "\r\n";

    Serial.print(out_string);
}

SensorData averageHistory(const SensorDataHistory &history, uint8_t sampleCount) {
    SensorData average{};

    if (sampleCount == 0) {
        return average; // Avoid division by zero
    }
    sampleCount = min(sampleCount, NUM_DATA_VALS);

    int32_t lidar_distance_mm_sum = 0;
    for (uint8_t i = 0; i < sampleCount; i++) {
        const auto &sample = history.data[(history.index + NUM_DATA_VALS - i) % NUM_DATA_VALS];
        lidar_distance_mm_sum += sample.lidar_distance_mm;
        average.pressure.pressure += sample.pressure.pressure;
        average.imudata.accel_x_g += sample.imudata.accel_x_g;
        average.imudata.accel_y_g += sample.imudata.accel_y_g;
        average.imudata.accel_z_g += sample.imudata.accel_z_g;
        average.imudata.gyro_x_dps += sample.imudata.gyro_x_dps;
        average.imudata.gyro_y_dps += sample.imudata.gyro_y_dps;
        average.imudata.gyro_z_dps += sample.imudata.gyro_z_dps;
    }

    average.imudata.accel_x_g /= sampleCount;
    average.imudata.accel_y_g /= sampleCount;
    average.imudata.accel_z_g /= sampleCount;

    average.imudata.gyro_x_dps /= sampleCount;
    average.imudata.gyro_y_dps /= sampleCount;
    average.imudata.gyro_z_dps /= sampleCount;

    average.lidar_distance_mm = lidar_distance_mm_sum / sampleCount;
    average.pressure.pressure /= sampleCount;

    return average;
}

/* ----- RC Functions ----- */
void rcISR() {
    motors.moveX(msg.x_change);
    motors.moveY(msg.y_change);
    hoverPressure += msg.z_change;
}

/* ----- Testing Functions ----- */

/* ----- Additional Functions -----*/
void tripleBlink() { // Blinks the onboard LED 3x
    for (int i = 0; i < 3; i++) {
        digitalWrite(PC13, LOW);
        delay(200);
        digitalWrite(PC13, HIGH);
        delay(200);
    }
}

void fiveBlink() { // Blinks the onboard LED 5x
    for (int i = 0; i < 5; i++) {
        digitalWrite(PC13, LOW);
        delay(150);
        digitalWrite(PC13, HIGH);
        delay(150);
    }
}
