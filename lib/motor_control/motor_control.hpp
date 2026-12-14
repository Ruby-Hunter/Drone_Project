#pragma once
#include <Servo.h>
#include <cstdint>

#include "sensors.hpp"
#include "utils.hpp"

enum AltitudeMode { LIDAR, PRESSURE };

class MotorControl {
  public:
    MotorControl();

    void motorInit(); // Set up motors

    /* ----- FLIGHT CONTROL FUNCTIONS ----- */
    void writeESCs(); // Writes new PWM values to motors
    void constrain_hover_pwm();

    void setSpeed(uint16_t newSpeed); // Sets speed of all motors to newSpeed
    void changeSpeed(int16_t change); // Adjusts all motor speeds by change
    void stopMotors();                // Sets all motors to 1000

    float getAvgAltErr();

    void moveX(int8_t x_movement); // Moves the drone to x_movement pos forwards/backwards
    void moveY(int8_t y_movement); // Moves the drone to y_movement pos right/left
    void moveZ(int8_t z_movement); // Moves the drone up/down z_movement distance

    void balancePitch(const SensorDataHistory &sHistory, const float &target_pitch); // Balances motors based on pitch
    void balanceRoll(const SensorDataHistory &sHistory, const float &target_roll);   // Balances motors based on roll
    void balanceAltitude(
        const SensorDataHistory &sHistory, const float &target_height_mm
    ); // Balances motors based on altitude

    // TODO: Move land and forceLand over here from main
    //  void land(); // Landing sequence
    void forceLand(); // Force the drone to land if pressure sensor isn't working

    /* ----- TESTING FUNCTIONS ----- */
    const String &printSpeeds();              // Prints out current motor speeds
    uint16_t getSpeed(int motorChoice = 4);   // Gets speed of motorChoice motor; default is 4
    bool motorSpeedsEqual(uint16_t speed);    // Checks if all motor speeds are equal to 'speed' value
    bool motorSpeedsLessThan(uint16_t speed); // Checks if all motor speeds are less than 'speed' value
    uint16_t getMotorSpeedAverage();          // Returns the average speed of all motors

  private:
    uint16_t motor_1_Speed; // Forward left
    uint16_t motor_2_Speed; // Forward right
    uint16_t motor_3_Speed; // Back right
    uint16_t motor_4_Speed; // Back left

    AltitudeMode altMode;

    ErrorHistory pitchErrs;
    ErrorHistory rollErrs;
    ErrorHistory altErrs;

    Servo esc1, esc2, esc3, esc4; // Motors

    void updateErrorHist(ErrorHistory &errs, const float newErr);
};
