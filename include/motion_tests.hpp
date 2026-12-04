#pragma once
#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "motions.hpp"

// Motion test routine (blocking, call it from opcontrol).
//   1. drives a rectangle once: LemLib turns, our straightDriveTo for the sides
//   2. then waits: UP = drive the next distance forward and back and report the error
//                  LEFT = leave the test and go back to driver control
// It needs open floor: the rectangle goes forward and to the RIGHT of where the robot starts.
void runMotionTests(Motions& motions, lemlib::Chassis& chassis, pros::Controller& controller);

// Just step 1: drive the square once and return (no waiting for buttons).
void runSquareTest(Motions& motions, lemlib::Chassis& chassis);
