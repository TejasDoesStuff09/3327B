#pragma once
// ===========================================================================
// localizer.hpp  --  "where is the robot?"
//
// Runs the EKF (ekf.hpp) on the real robot: reads the tracking wheel, the IMU and the
// distance sensors, and keeps the best guess of the robot's pose. It runs in its own
// background task every 10 ms, so it keeps going in autonomous too.
//
// How to use it:
//   A. In initialize(), AFTER the IMU finished calibrating:
//        localizer::init(imu, vertical, {&distLeft, &distRight, &distFront}, startX, startY, startHeadingDeg);
//        (one pointer per distance sensor, same order as kSensorCfg in localizer.cpp)
//   B. Each autonomous routine can call localizer::reset(...) with its own start pose.
//   C. Anywhere (autonomous, a move function): localizer::pose() gives the current pose.
//
// The numbers you may need to change (wheel diameter, sensor positions, ...) are at the
// top of localizer.cpp.
//
// The test-day stuff (recording, buttons, brain screen) is in test_session.hpp.
// ===========================================================================
#include "main.h"
#include "ekf.hpp"
#include <cstdint>
#include <vector>

namespace localizer {

constexpr int kMaxSensors = 4;

// Everything that happened in the latest 10 ms step. test_session records it and prints it.
struct Snapshot {
    uint32_t ms;                 // pros::millis() when the step ran
    int tickCount;               // number of steps so far (sensor updates happen every 5th)
    int32_t mm[kMaxSensors];     // raw distance sensor readings, in mm
    double imuHeadingDeg;        // IMU heading, clockwise, 0 = facing the 0-degree wall
    double imuRotationDeg;       // IMU rotation, keeps counting past 360
    int32_t vertCentideg;        // vertical tracking wheel, centidegrees
    Pose ekf;                    // EKF pose: x, y in inches, theta in radians (counter-clockwise from +x)
    Pose odom;                   // odometry ONLY (no wall sensors), to compare against the EKF
    // straight from the tracking wheel (turning removed), no wall corrections, so it never jumps. For the velocity controller.
    double distance;             // inches the robot center has driven forward since init/reset (backward counts down)
    double velocity;             // forward speed in in/s, averaged over the last 50 ms (negative = backward)
    Matrix3 P;                   // EKF covariance
    int accepted;                // bit i is 1 if sensor i's reading was used this step
    // what each sensor did on its last update
    //   state 0 = no valid reading, 1 = no expected reading at our pose, 2 = rejected, 3 = used
    double raw[kMaxSensors];     // raw reading in inches (-1 = none)
    double expected[kMaxSensors];// reading the EKF expected in inches (-1 = none)
    int state[kMaxSensors];
};

// Call this once in initialize(), after the IMU has finished calibrating. Starts the task.
//   startX, startY:       inches, field frame (origin at field center)
//   startHeadingDeg:      IMU style, 0 = facing the 0-degree wall, clockwise positive
//   startPosSigma:        how precisely you can place the robot, in inches
//   startHeadingSigmaDeg: same, for the heading, in degrees
void init(pros::Imu& imu, pros::Rotation& vert, std::vector<pros::Distance*> sensors,
          double startX, double startY, double startHeadingDeg,
          double startPosSigma = 0.5, double startHeadingSigmaDeg = 1.0);

// Puts the filter at a new start pose (same arguments as init). For an autonomous routine's own start.
void reset(double startX, double startY, double startHeadingDeg,
           double startPosSigma = 0.5, double startHeadingSigmaDeg = 1.0);

// Copy of the current EKF pose, safe to call from any task.
//   x, y: inches, field frame (origin at field center, x right, y up)
//   theta: radians, counter-clockwise from +x
Pose pose();

// Copy of the latest step's Snapshot, safe to call from any task.
Snapshot latest();

// How many distance sensors are in use.
size_t sensorCount();

// Registers a function that gets the EKF pose after every step (main.cpp uses it for LemLib).
// Runs inside the localizer task, so keep it short and don't call localizer functions from it.
void setPoseListener(void (*listener)(const Pose&));

// Registers a function that gets the whole Snapshot after every step (test_session uses it to record).
// Same rules: it runs inside the localizer task, keep it short and don't call localizer functions from it.
void setStepListener(void (*listener)(const Snapshot&));

}  // namespace localizer
