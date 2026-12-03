#pragma once
// ===========================================================================
// test_session.hpp  --  the test-day tools for the localizer (localizer.hpp)
//
// What it does:
//   1. Shows the EKF pose and what each distance sensor is doing on the brain screen.
//   2. Records EVERYTHING in the brain's memory (no SD card needed) and prints it
//      as CSV over the USB cable when you ask, so you can analyze it at home:
//        - raw distance sensor readings   (for the sensor noise test)
//        - IMU, tracking wheel, commanded drive values  (for the kS/kV/kA fit)
//        - what the EKF thought            (for tuning and replay)
//
// How to use it (3 steps):
//   A. In main.cpp:   #include "test_session.hpp"
//   B. In initialize(), BEFORE localizer::init(...):
//        test_session::init(left_motor_group, right_motor_group);
//   C. In opcontrol(), inside your while loop (which must end in pros::delay(10)):
//        test_session::setCommands(leftCmd, rightCmd);
//        test_session::debugTick(master);
//        leftCmd / rightCmd = the numbers you send to the drive each loop
//        (-127..127, or millivolts, just be consistent). They are only used for the recording.
//   The recording also logs the voltage the motors are ACTUALLY getting (voltL_mV / voltR_mV).
//   Use those, not cmdL / cmdR, for the kS/kV/kA fit: the sticks go through a drive curve first.
//
// Controller buttons while it runs:
//   A = start recording (clears whatever was recorded before)
//   X = bump the "tag" number (use it to mark a new test, see the day plan)
//   B = stop recording
//   Y = DUMP the recording over USB (plug the brain into the laptop first and
//       have `pros terminal` open). Copy the output into a .csv file.
//
// !! The recording lives only in memory. Turning the robot off or restarting
// !! the program loses it. DUMP IT BEFORE YOU POWER OFF. Max ~3 minutes per recording.
// ===========================================================================
#include "main.h"

namespace test_session {

// Call once in initialize(), before localizer::init. Hooks the recording into the localizer's 10 ms task.
// The motor groups are only used to read the voltage they are getting (they are not driven from here).
void init(pros::MotorGroup& leftMotors, pros::MotorGroup& rightMotors);

// What opcontrol is sending to the drive. Only used for the recording columns cmdL / cmdR.
void setCommands(double cmdLeft, double cmdRight);

// Buttons and the brain screen. Call this from opcontrol, once per 10 ms loop.
// It only reads what the localizer saved, so it does not slow the EKF down.
void debugTick(pros::Controller& ctrl);

// Just the brain screen lines 1-7 (EKF pose, uncertainty, recording status, sensors), no buttons.
// For code that blocks opcontrol, like a motion. Call it about 10-20 times a second.
void printScreen();

void startRecording();
void stopRecording();

// prints the whole recording as CSV over USB (shows up in `pros terminal`)
void dumpRecording();

}  // namespace test_session
