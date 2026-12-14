#include <unity.h>
#include "sensors.hpp"
#include "test_motor_control.h"
#include "test_sensors.h"

/* ----- We need these 2 functions to exist for it to run ----- */
void setUp(void) {
    initDrivers();
    setBasePressure(-1.0f);
}
void tearDown(void) {
    // This is run after EACH TEST
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_motor_init);
    RUN_TEST(test_setSpeed);
    RUN_TEST(test_changeSpeed);
    RUN_TEST(test_over_max_speed);
    RUN_TEST(test_under_stop_speed);
    RUN_TEST(test_stopMotors);
    RUN_TEST(test_balancePitch);
    RUN_TEST(test_balanceRoll);
    RUN_TEST(test_balanceAltitude);
    RUN_TEST(test_altitude_error_history_wraps);
    RUN_TEST(test_readGyro);
    RUN_TEST(test_readLidar);
    RUN_TEST(test_readSensors_uses_altitude_driver);
    RUN_TEST(test_readAltPres_converts_to_mm);
    RUN_TEST(test_readAltPres_requires_baseline);
    RUN_TEST(test_sensor_history_wraps_and_carries_readings);
    return UNITY_END();
}
