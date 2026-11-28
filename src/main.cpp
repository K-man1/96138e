#include "main.h"
#include "rw-config.h"

// Where things live:
//   rw-config.cpp - ports, motors, sensors, RW drive settings + PID
//   rw-user.cpp   - pre-auton setup, auton selector, driver control
//   lift.cpp      - lift driver control (R1/L2/Y) + liftAutoHeight
//   clamp.cpp     - clamp driver control (X + stack sensor)
//   autons.cpp    - autonomous routines

void initialize() {
    runPreAutonomous();
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
    runAutonomous();
}

void opcontrol() {
    runDriver();
}
