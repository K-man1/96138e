#include "autons.hpp"
#include "rw-config.h"
#include "rw/hardware.h"
#include "lift.hpp"
#include "clamp.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

// ---------------------------------------------------------------------------
// Wrist (not on the robot right now)
// ---------------------------------------------------------------------------

// wrist limit for auto
void raiseWristAuto() {
    const double ticks_per_degree = 0.6 * M_PI;
    double target_ticks = 630.0 * ticks_per_degree;
    // wrist.move_absolute(target_ticks,127);
}

void lowerWristAuto() {
    const double ticks_per_degree = 0.6 * M_PI;
    double target_ticks = 0.0 * ticks_per_degree;
    // wrist.move_absolute(target_ticks,127);
}

/*
// old wrist driver control
bool isWristManualMoving = false;

// Y = move wrist up
if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
        wrist.move(127);
        isManualMoving = true;
} else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
    wrist.move(-127);
    isManualMoving = true;
}

else if (isManualMoving) {
    wrist.move(0);
    isManualMoving = false;
}

else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
    wristIsUp = !wristIsUp;

    if (wristIsUp) {
        wrist.move_absolute(target_ticks, 127);
    } else {
        wrist.move_absolute(0,127);
    }
}
*/

// ---------------------------------------------------------------------------
// Odom check
// ---------------------------------------------------------------------------

// RW keeps the last good reading when a sensor errors, so odom no longer goes
// NaN, but a dead IMU or drive motor still freezes or skews the position and
// every move after that goes to the wrong place.
// This finds the bad device and shows it on the controller + brain row 6.
static bool allFinite(const std::vector<double>& values) {
    for (double v : values) {
        if (!std::isfinite(v)) return false;
    }
    return true;
}

static bool odomOk() {
    const char* problem = nullptr;

    if (!std::isfinite(inertial_sensor.get_rotation())) {
        problem = "IMU ERR port 4";
    } else if (!allFinite(left_chassis.get_position_all())) {
        problem = "L DRIVE MOTOR ERR";
    } else if (!allFinite(right_chassis.get_position_all())) {
        problem = "R DRIVE MOTOR ERR";
    } else if (!std::isfinite(x_pos) || !std::isfinite(y_pos)) {
        problem = "ODOM NaN";
    }

    if (problem == nullptr) return true;
    controller_1.print(0, 0, "%s", problem);
    hw::screenRow(6, "%s", problem);
    return false;
}

// ---------------------------------------------------------------------------
// Slow drive
// ---------------------------------------------------------------------------

// Drives forward at a steady `volts` the whole way, steering toward (x, y)
// with the odom heading, with no slowdown near the end. Written for LemLib,
// whose moveToPoint sped up near the target; RW's moveToPoint with a low
// max_output may make this unnecessary, but that hasn't been tried yet.
// Registered as an RW motion so it waits for a running runAsync() motion and
// cancelMotion() can stop it.
// Blocks until it reaches the point, drives past it, or timeoutMs runs out.
// Forwards only.
static void slowDriveTo(double x, double y, double volts, int timeoutMs) {
    constexpr double kTurnVoltsPerDeg = 0.1;
    constexpr double kStopIn = 0.5;     // done when this close (inches)
    constexpr double kNoSteerIn = 3.0;  // stop steering this close: the angle to the point gets jumpy

    beginMotion();
    const double startDx = x - x_pos;
    const double startDy = y - y_pos;
    const double startTime = pros::millis();

    while (motionActive(startTime, timeoutMs)) {
        double dx = x - x_pos;
        double dy = y - y_pos;
        double dist = std::hypot(dx, dy);
        if (dist < kStopIn) break;
        if (dx * startDx + dy * startDy < 0) break; // drove past it

        double turn = 0;
        if (dist > kNoSteerIn) {
            // RW heading: degrees, 0 = +Y, clockwise is positive
            double targetHeading = std::atan2(dx, dy) * 180.0 / M_PI;
            double error = std::remainder(targetHeading - getInertialHeading(), 360.0); // -180..180
            turn = std::clamp(error * kTurnVoltsPerDeg, -volts / 2, volts / 2);
        }

        driveChassis(volts + turn, volts - turn);
        pros::delay(10);
    }
    driveChassis(0, 0);
    correct_angle = getInertialHeading();
    endMotion();
}

// ---------------------------------------------------------------------------
// Routines
// ---------------------------------------------------------------------------

// Speeds are volts out of 12. The LemLib version used 0-127:
// 30 -> 2.8, 50 -> 4.7, 70 -> 6.6, 90 -> 8.5, 120 -> 11.3.
//
// LemLib moves ran in the background until the next move or waitUntilDone().
// RW moves block, so the places that ran the lift or clamp during a move use
// runAsync() + waitForMotion(). Always waitForMotion() before the next move:
// RW cuts drive power at the start of a move before it waits for the old one.

// mirror = false: the normal routine.
// mirror = true:  the same routine on the other alliance goal's side of the
//                 field, flipped over the center line x = 72.
// Every hard-coded field x goes through X() and every heading through H(),
// so tuning a number here tunes both sides. New moves: wrap them the same way.
//   X(x) = 144 - x when mirrored     H(h) = -h when mirrored
// y values don't change. turnToPoint/slowDriveTo just need X() on the x.
// These are file-level instead of lambdas because runAsync() only takes
// lambdas that capture nothing.
static bool mirrored = false;
static double X(double x) { return mirrored ? 144.0 - x : x; }
static double H(double h) { return mirrored ? -h : h; }

void auton1(bool mirror) {
    mirrored = mirror;

    setPose(0, 0, 0);

    clamp.move(127); //start intake
    pros::delay(500);
    driveChassis(0, 0);
    pros::delay(100);
    driveChassis(-11.3, -11.3);
    pros::delay(500);
    driveChassis(0, 0);
    driveChassis(8.5, 8.5);
    pros::delay(500);
    driveChassis(0, 0);
    pros::delay(100);
    driveChassis(-11.3, -11.3);
    pros::delay(500);
    driveChassis(0, 0);

    // finishes before the sensors are read; LemLib was still turning when
    // setPose ran and the new pose cut the turn short
    turnToAngle(H(0), 1000);
    //----------------TOGGLE---------------

    double start = 144 - right_sensor.get_distance() * 0.0393701 - 6; // convert mm to inches
    double startY = back_sensor.get_distance() * 0.0393701 + 3.4; // back sensor Y after the bump, mm to inches, +3 sensor-to-center
    hw::screenRow(6, "Start: %.2f, %.2f in", start, startY);
    setPose(start, startY, 0); //start
    pros::delay(30); // let odom update a couple times so a bad sensor shows up
    odomOk();        // if this prints an error, the moves below go to the wrong place

    moveToPoint(start, 25, 1, 5000); // align w goal (start is measured, already the real x: no X())

    runAsync([] { turnToAngle(H(90), 2000); }); //turn to alliance goal
    liftAutoHeight(19); //lift lift
    waitForMotion();

    moveToPoint(X(91), 25, 1, 2000, true, 4.7); //go into goal

    liftAutoHeight(5);
    pros::delay(100);
    runAsync([] { turnToAngle(H(90), 1000); });
    clamp.move(-60); //outtake
    pros::delay(300); //wait
    clamp.move(-0);
    waitForMotion();

    //-------------PRELOAD + TOGGLE-----------------

    moveToPoint(X(72), 24, -1, 2000); //back out of goal

    // 1st stack: same 45 deg line from (72,24) through (89,41), but keep going
    // stack1ExtraIn inches past (89,41). Want it deeper -> raise it, too far -> lower it.
    const double stack1ExtraIn = 3;
    const double stack1X = X(89 + stack1ExtraIn * 0.7071); // 0.7071 = cos(45) = sin(45)
    const double stack1Y = 41 + stack1ExtraIn * 0.7071;

    clamp.move(-127);
    turnToPoint(stack1X, stack1Y, 1, 1000);
    // slowDriveTo blocks, so this runs alongside it in the background:
    // reverse for the first 0.5 s of the drive, stop, then intake at 130 mm
    pros::Task([] {
        pros::delay(500);
        clamp.move(0);
        clampAtDistance(130);
    });
    slowDriveTo(stack1X, stack1Y, 2.8, 10000); //go to 1st stack (45 deg from 72,24), steady the whole way
    // timed intake (no sensor): this many ms after the drive starts.
    // late -> lower it, early -> raise it. try steps of 50.
    // from video: drive starts ~5.42s, stack hits the rollers ~6.37s (0.95s later).
    // minus ~0.2s so the clamp has reversed and is spinning in before it arrives.
    clamp.move(127);
    pros::delay(2000);

    runAsync([] { turnToAngle(H(180), 1000); });
    liftAutoHeight(34);
    waitForMotion();
    moveToPoint(X(96), 32, 1, 3000, true, 6.6); //go to alliance goal
    liftAutoHeight(16);
    clamp.move(-120);
    pros::delay(2000);
    runAsync([] { moveToPoint(X(96), 42, -1, 3000); });
    liftAutoHeight(0);
    waitForMotion();

    // stack sensor: intake once the stack is close (watches for 3 s)
    // clampWhenClose(5000, 55); // speed-adjusted version
    clamp.move(-127);
    turnToPoint(X(116), 32, 1, 1000); //turn to second stack
    clampAtDistance(150);    // must come BEFORE slowDriveTo: it runs in the background, slowDriveTo blocks
    slowDriveTo(X(116), 32, 2.8, 3000); //go into second stack, steady the whole way

    clamp.move(127);
    pros::delay(1000);
    runAsync([] { turnToAngle(H(-90), 1000); });
    liftAutoHeight(34);
    waitForMotion();
    moveToPoint(X(105), 25, 1, 3000, true, 6.6); //go to alliance goal
    liftAutoHeight(0);
    clamp.move(-127);

    pros::delay(1000);

    moveToPoint(X(131), y_pos, 1, 3000);
    turnToAngle(H(180), 1000);
    moveToPoint(X(131), 10, 1, 3000);
}

// Mechanical port of the LemLib version, not tested
void auton2() {
    cancelMotion();

    // wrist.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftmotors.tare_position_all();
    // wrist.tare_position();

    runAsync([] { moveToPoint(0.02, 3.38, 1, 1000); });
    setPose(0, 0, 0);

    liftAutoHeight(42);
    waitForMotion();
    runAsync([] { moveToPoint(0.33, -6, -1, 1000); });
    pros::delay(1000);

    liftAutoHeight(25);
    waitForMotion();
    turnToPoint(0.84, 4.0, 1, 800);
    // was minSpeed 127 + earlyExitRange 1: full speed, don't stop at the end
    moveToPoint(0.84, 4.0, 1, 1000, false, 12);
    pros::delay(200);

    /*

    chassis.moveToPose(-0.69, 8.27, 117.83, 1000);

    liftAutoHeight(25);
    pros::delay(200);

    intake.move(127);
    claw.move(127);
    pros::delay(2000);
    intake.move(0);
    claw.move(0);

    chassis.moveToPose(-0.43, 8.87, 123.15, 1000);
    raiseWristAuto();
    chassis.moveToPose(-2.92, 7.75, 63.77, 1000);
    chassis.moveToPoint(-4.38, 7.59, 1000);
    chassis.moveToPose(-9.09, 8.3, 133.51, 1000);
    chassis.moveToPoint(-14.65, 13.4, 1000);
    chassis.moveToPoint(-12.92, 13.72, 1000);
    chassis.moveToPose(-10.98, 9.77, 281,1000);
    chassis.moveToPoint(-14.65, 9.80, 1000);
    claw.move(-127);
    pros::delay(1000);
    claw.move(0);
    */

}

// ---------------------------------------------------------------------------
// Old routines (kept for reference)
// ---------------------------------------------------------------------------

// chassis.moveToPose(14.22, 10.79, 47.64, 1000);
/*
chassis.turnToHeading(88.71, 1000);
chassis.moveToPoint(6.23, 8.11, 1000);
chassis.turnToHeading(43.77, 1000);
chassis.moveToPoint(13.01, 13.90, 1000);
pros::delay(500);

claw.move(-127);
pros::delay(500);
claw.move(0);
chassis.moveToPoint(2.2, 7.58, 1000,
    {.forwards = false});
chassis.moveToPose(-1.13, 6.65, 89.65, 1000);
chassis.moveToPoint(52.01, 9.76, 1000);

chassis.moveToPose(56.13, 9.52, -3.21, 1000);
chassis.turnToHeading(1.34, 1000);
*/

/*
chassis.setPose(0.0, 0.0, 0.05);
liftAutoHeight(3.81);
intake.move(127);
claw.move(127);
pros::delay(500);
intake.move(0);
claw.move(0);
chassis.moveToPoint(-0.01, 3.83, 1000);
raiseWristAuto();
chassis.moveToPose(0.15, 6.80, 3.6, 1000);
pros::delay(500);
claw.move(-127);
pros::delay(500);
claw.move(0);
chassis.moveToPose(-0.03, -0.36, 0.52, 1000);
pros::delay(500);
lowerWristAuto();
chassis.turnToHeading(57.6, 1000);
chassis.moveToPose(28.88, 21.70, 57.17, 1000);
chassis.moveToPose(34.44, 25.76, 61.47, 1000);
chassis.turnToHeading(153.38, 1000);
*/

/*
claw.move(127);
pros::delay(500);
chassis.moveToPoint(-0.04, 0.23, 1000);
claw.move(0);
lowerWristAuto();
chassis.turnToHeading(-41.83, 1000);
chassis.moveToPoint(-9.95, 11.83, 1000);
chassis.moveToPose(-10.95, 14.77, 1.68, 1000);
raiseWristAuto();
chassis.moveToPoint(-10.33, 26.19, 1000);
claw.move(-127);
pros::delay(1000);
claw.move(0);
*/
