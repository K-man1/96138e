#pragma once
#include "main.h"
#include "rw/api.h"

// build number: bump this every upload so you can check the robot has the new code
constexpr int BUILD_NUM = 4;

// Your own devices (besides the ones RW uses, which are in rw/devices.h), defined in src/rw-config.cpp
extern pros::MotorGroup liftmotors;
extern pros::Motor clamp;
extern pros::Rotation rotation_sensor; // lift angle
extern pros::Distance stackSensor;     // sees the stacks in front of the clamp (port 6)

// field measurements
constexpr double encoderUnitsPerInch = 100;
constexpr double alliance_goal_height = 3.25;
constexpr double neutral_goal_height = 5.8;
constexpr double pin_height = 6.5;
constexpr double cup_height = 6.5;
constexpr double buffer = 1.45;

// Your autonomous routines (src/rw-autons.cpp). Add each one to the selector in src/rw-user.cpp
void exampleAuton();
void exampleAuton2();
void pathExample();
void profiledExample();

// Called from src/main.cpp (src/rw-user.cpp)
void runPreAutonomous();
void runAutonomous();
void runDriver();
