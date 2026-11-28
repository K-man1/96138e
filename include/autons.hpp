#pragma once

// Autonomous routines. Add them to the auton selector in runPreAutonomous() (rw-user.cpp).
// mirror = true runs it on the other alliance goal's side (flipped over x = 72)
void auton1(bool mirror = false);
void auton2();
