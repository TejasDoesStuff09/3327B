#include "motion_tests.hpp"
#include "localizer.hpp"
#include "test_session.hpp"
#include <cmath>
#include <cstdio>

namespace {

// ---- numbers you may want to change ----
constexpr double kRectLength = 24;      // inches, forward side
constexpr double kRectWidth = 24;       // inches, side to the right
constexpr double kTestDistances[] = {12, 24, 36, 50};   // inches, nothing above 50
constexpr double kMaxVel = 40;          // in/s
constexpr double kMaxAccel = 60;        // in/s^2
constexpr double kDriveTimeout = 4000;  // ms
constexpr double kTolerance = 0.3;      // inches
constexpr int kTurnTimeout = 1500;      // ms
constexpr double kFieldLimit = 60;      // inches from field center: don't drive the robot center past this (walls at 70.2)

// refuses a target that the EKF thinks is too close to a wall (or outside the field)
bool insideField(double x, double y) {
    return std::fabs(x) <= kFieldLimit && std::fabs(y) <= kFieldLimit;
}

// turn toward a field point with LemLib, and wait until it is done
void face(lemlib::Chassis& chassis, double x, double y) {
    chassis.turnToPoint(x, y, kTurnTimeout, {}, false);   // false = blocking
    pros::delay(200);   // let it stop rocking
}

void driveTo(Motions& motions, double x, double y) {
    motions.straightDriveTo(x, y, kMaxVel, kMaxAccel, kDriveTimeout, kTolerance);
    pros::delay(200);
}

// how far the EKF thinks we are from a point, in inches
double distanceFrom(double x, double y) {
    Pose p = localizer::pose();
    return std::hypot(x - p.x, y - p.y);
}

void driveRectangle(Motions& motions, lemlib::Chassis& chassis) {
    Pose start = localizer::pose();
    // unit arrows for "forward" and "right" as the robot sits now (field frame)
    double fx = std::cos(start.theta), fy = std::sin(start.theta);
    double rx = std::sin(start.theta), ry = -std::cos(start.theta);

    // corners as FIELD points, all worked out from the start, so errors don't pile up corner to corner
    const double corners[4][2] = {
        {start.x + kRectLength * fx,                   start.y + kRectLength * fy},
        {start.x + kRectLength * fx + kRectWidth * rx, start.y + kRectLength * fy + kRectWidth * ry},
        {start.x + kRectWidth * rx,                    start.y + kRectWidth * ry},
        {start.x,                                      start.y},
    };
    for (const auto& c : corners) {
        if (!insideField(c[0], c[1])) {
            printf("rectangle: corner (%.1f, %.1f) is too close to a wall, not driving\n", c[0], c[1]);
            return;
        }
    }

    for (int i = 0; i < 4; i++) {
        face(chassis, corners[i][0], corners[i][1]);
        driveTo(motions, corners[i][0], corners[i][1]);
        printf("corner %d: EKF is %.2f in from the target\n", i + 1, distanceFrom(corners[i][0], corners[i][1]));
    }

    // face the way we started
    chassis.turnToHeading(thetaToHeading(start.theta), kTurnTimeout, {}, false);
    printf("rectangle done: %.2f in from the start\n", distanceFrom(start.x, start.y));
}

void outAndBack(Motions& motions, pros::Controller& controller, double distance) {
    Pose start = localizer::pose();
    double startWheel = localizer::latest().distance;
    double x = start.x + distance * std::cos(start.theta);
    double y = start.y + distance * std::sin(start.theta);
    if (!insideField(x, y)) {
        printf("%.0f in: target (%.1f, %.1f) is too close to a wall, not driving\n", distance, x, y);
        controller.print(1, 0, "%.0f: no room     ", distance);
        return;
    }

    driveTo(motions, x, y);                 // forward
    double out = localizer::latest().distance - startWheel;
    pros::delay(1500);                      // time to read the tape
    driveTo(motions, start.x, start.y);     // backward to where we began
    double back = localizer::latest().distance - startWheel;

    // wheel: what the tracking wheel says. EKF: distance from the start point according to the filter.
    printf("test %.0f in: out %.2f (err %.2f), back to %.2f from start (wheel), EKF %.2f in from start\n",
           distance, out, out - distance, back, distanceFrom(start.x, start.y));
    controller.print(1, 0, "%.0f o%.1f b%.1f   ", distance, out, back);
}

}  // namespace

void runSquareTest(Motions& motions, lemlib::Chassis& chassis) {
    driveRectangle(motions, chassis);
}

void runMotionTests(Motions& motions, lemlib::Chassis& chassis, pros::Controller& controller) {
    driveRectangle(motions, chassis);

    int next = 0;
    const int count = sizeof(kTestDistances) / sizeof(kTestDistances[0]);
    pros::delay(100);
    controller.print(0, 0, "UP:%.0fin LEFT:exit ", kTestDistances[next]);
    while (true) {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) break;
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
            outAndBack(motions, controller, kTestDistances[next]);
            next = (next + 1) % count;
            pros::delay(100);   // the controller screen needs a gap between prints
            controller.print(0, 0, "UP:%.0fin LEFT:exit ", kTestDistances[next]);
        }
        test_session::debugTick(controller);   // keep the screen and the record buttons working while we wait
        pros::delay(10);
    }
    pros::delay(100);
    controller.print(0, 0, "driver control     ");
}
