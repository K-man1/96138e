#include "rw-config.h"
#include "autons.hpp"
#include "clamp.hpp"
#include "lift.hpp"
#include <cmath>

void runAutonomous() {
  // Runs the routine picked on the Brain screen (or with the controller arrows while disabled).
  // Add routines to the list in runPreAutonomous() below.
  runSelectedAuton();
}

// Controller sticks read -127 to 127; RW's driver functions take -100 to 100
double stick(pros::controller_analog_e_t axis) {
  return controller_1.get_analog(axis) * 100.0 / 127.0;
}

void runDriver() {
  // an async motion from auton keeps running after the auton task is stopped
  cancelMotion();
  stopChassis(pros::MotorBrake::coast);
  heading_correction = false;

  liftHold(); // holds if raised, rests passively if at the bottom

  while (true) {
    driverArcade(stick(pros::E_CONTROLLER_ANALOG_LEFT_Y), stick(pros::E_CONTROLLER_ANALOG_RIGHT_X));
    clampControl();
    liftControl();
    pros::delay(10);
  }
}

// X on controller row 2 (row 0 is the selector / errors, row 1 is "BOB").
// Every 150 ms: the controller drops prints sent <50 ms apart, so this
// leaves room for other controller prints.
// Trailing spaces clear leftover digits when the number gets shorter.
static void controllerPoseTask() {
  while (true) {
    controller_1.print(2, 0, "X: %.2f      ", x_pos);
    pros::delay(150);
  }
}

void runPreAutonomous() {
  // Calibrate the inertial sensor and wait for it (about 2 seconds)
  inertial_sensor.reset(true);
  if (!std::isfinite(inertial_sensor.get_rotation())) {
    controller_1.print(0, 0, "IMU NOT READY");
  }

  // odom tracking (picks the setup from using_horizontal_tracker / using_vertical_tracker)
  startOdometry();

  rotation_sensor.reset_position();
  liftmotors.tare_position_all();
  liftmotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

  double startX = 144 - right_sensor.get_distance() * 0.0393701 - 6; // convert mm to inches
  double startY = back_sensor.get_distance() * 0.0393701 + 3.6; // back wall is y = 0, convert mm to inches, +3 sensor-to-center
  setPose(startX, startY, 0);

  pros::delay(50); // controller ignores prints sent less than 50 ms apart
  controller_1.print(1, 0, "BOB");
  pros::Task poseTask(controllerPoseTask);

  // Autonomous routines for the selector, in the order they appear on the Brain screen
  addAuton("Auton 1", [] { auton1(false); });
  addAuton("Auton 1 Mirror", [] { auton1(true); });
  addAuton("Tuning Test", exampleAuton);
  addAuton("Odom Test", exampleAuton2);
  addAuton("Path Example", pathExample);
  addAuton("Profiled Example", profiledExample);
  addAuton("Drive Calibration", calibrateDrive);  // For the simulator (see the docs: Simulator > Calibrating)
  startAutonSelector();
}
