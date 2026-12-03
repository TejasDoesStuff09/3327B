#include "test_session.hpp"
#include "localizer.hpp"
#include <cmath>
#include <cstdio>
#include <mutex>
#include <vector>

namespace test_session {

namespace {   // everything in here is private to this file

constexpr auto kStartButton = pros::E_CONTROLLER_DIGITAL_A;
constexpr auto kStopButton  = pros::E_CONTROLLER_DIGITAL_B;
constexpr auto kTagButton   = pros::E_CONTROLLER_DIGITAL_X;
constexpr auto kDumpButton  = pros::E_CONTROLLER_DIGITAL_Y;

constexpr int kMaxSensors = localizer::kMaxSensors;
constexpr size_t kMaxRows = 9000;   // recorded at 50 Hz, so about 3 minutes

struct Row {
    uint32_t ms;
    int16_t tag;
    int16_t mm[kMaxSensors];
    float imuHeading, imuRotation;
    int32_t vertCentideg;
    float cmdL, cmdR;
    float voltL, voltR;   // millivolts the left / right motors are actually getting
    float ex, ey, eHeading;
    float ox, oy;
    uint8_t accepted;
};

// The localizer task writes the recording and opcontrol reads/changes it, so everything below
// takes this lock first. Order rule to avoid a deadlock: the localizer calls onStep() while holding
// ITS lock and onStep takes THIS one. So never call a localizer:: function while holding this lock.
pros::Mutex mutex_;
std::vector<Row> rows_;
bool recording_ = false;
int tag_ = 0;
double cmdL_ = 0.0;
double cmdR_ = 0.0;
// borrowed from main.cpp, only used to read the voltage the motors are getting
pros::MotorGroup* leftMotors_ = nullptr;
pros::MotorGroup* rightMotors_ = nullptr;
// counts debugTick calls, so the brain screen is only redrawn every 10th one
int debugCount_ = 0;

// average voltage of a motor group, in millivolts (the motors on one side can differ a little)
double averageVoltage(pros::MotorGroup* motors) {
    if (!motors) return 0.0;
    std::vector<int32_t> volts = motors->get_voltage_all();
    if (volts.empty()) return 0.0;   // no motors connected
    double sum = 0.0;
    for (int32_t v : volts) sum += v;
    return sum / volts.size();
}

// Runs in the localizer task after every 10 ms step (registered in init()).
// Records one row every 2nd step (50 Hz).
void onStep(const localizer::Snapshot& s) {
    std::lock_guard<pros::Mutex> lock(mutex_);
    if (!recording_ || s.tickCount % 2 != 0 || rows_.size() >= kMaxRows) return;

    Row r{};
    r.ms = s.ms;
    r.tag = (int16_t)tag_;
    for (int i = 0; i < kMaxSensors; i++) r.mm[i] = (int16_t)s.mm[i];
    r.imuHeading = (float)s.imuHeadingDeg;
    r.imuRotation = (float)s.imuRotationDeg;
    r.vertCentideg = s.vertCentideg;
    r.cmdL = (float)cmdL_;
    r.cmdR = (float)cmdR_;
    r.voltL = (float)averageVoltage(leftMotors_);
    r.voltR = (float)averageVoltage(rightMotors_);
    r.ex = (float)s.ekf.x;
    r.ey = (float)s.ekf.y;
    r.eHeading = (float)thetaToHeading(s.ekf.theta);
    r.ox = (float)s.odom.x;
    r.oy = (float)s.odom.y;
    r.accepted = (uint8_t)s.accepted;
    rows_.push_back(r);
}

}  // namespace

void init(pros::MotorGroup& leftMotors, pros::MotorGroup& rightMotors) {
    leftMotors_ = &leftMotors;
    rightMotors_ = &rightMotors;
    localizer::setStepListener(onStep);
}

void setCommands(double cmdLeft, double cmdRight) {
    std::lock_guard<pros::Mutex> lock(mutex_);
    cmdL_ = cmdLeft;
    cmdR_ = cmdRight;
}

void startRecording() {
    std::lock_guard<pros::Mutex> lock(mutex_);
    rows_.clear();
    rows_.reserve(kMaxRows);   // reserve up front so push_back never reallocates while the task is writing
    recording_ = true;
}

void stopRecording() {
    std::lock_guard<pros::Mutex> lock(mutex_);
    recording_ = false;
}

void dumpRecording() {
    stopRecording();   // after this the task no longer touches rows_, so we can print it without the lock
                       // (holding the lock for the whole slow print would freeze the recording and the EKF)
    size_t sensors = localizer::sensorCount();
    printf("\n=====CSV START=====\n");
    printf("ms,tag");
    for (size_t i = 0; i < sensors && i < kMaxSensors; i++) printf(",s%d_mm", (int)i);
    printf(",imu_heading_deg,imu_rotation_deg,vert_centideg,cmdL,cmdR,voltL_mV,voltR_mV,ekf_x,ekf_y,ekf_heading_deg,odom_x,odom_y,accepted\n");
    for (const Row& r : rows_) {
        printf("%lu,%d", (unsigned long)r.ms, (int)r.tag);
        for (size_t i = 0; i < sensors && i < kMaxSensors; i++) printf(",%d", (int)r.mm[i]);
        printf(",%.2f,%.2f,%d,%.1f,%.1f,%.0f,%.0f,%.2f,%.2f,%.2f,%.2f,%.2f,%d\n",
               r.imuHeading, r.imuRotation, (int)r.vertCentideg,
               r.cmdL, r.cmdR, r.voltL, r.voltR, r.ex, r.ey, r.eHeading, r.ox, r.oy, (int)r.accepted);
        pros::delay(3);   // so the USB link does not drop lines
    }
    printf("=====CSV END (%d rows)=====\n", (int)rows_.size());
}

void printScreen() {
    // copy what we need from the localizer first (it takes and releases its own lock), then take ours.
    // Never hold both at once, see the order rule above.
    localizer::Snapshot s = localizer::latest();
    int tag = 0;
    bool recording = false;
    int rowCount = 0;
    {
        std::lock_guard<pros::Mutex> lock(mutex_);
        tag = tag_;
        recording = recording_;
        rowCount = (int)rows_.size();
    }

    pros::screen::print(pros::E_TEXT_MEDIUM, 1, "EKF x %.1f y %.1f          ", s.ekf.x, s.ekf.y);
    pros::screen::print(pros::E_TEXT_MEDIUM, 2, "EKF heading %.1f  IMU %.1f          ", thetaToHeading(s.ekf.theta), s.imuHeadingDeg);
    pros::screen::print(pros::E_TEXT_MEDIUM, 3, "sig %.2f  odom-only %.1f %.1f          ", std::sqrt(s.P.m[0][0] + s.P.m[1][1]), s.odom.x, s.odom.y);
    pros::screen::print(pros::E_TEXT_MEDIUM, 4, "tag %d   REC %s   rows %d          ", tag, recording ? "ON" : "off", rowCount);
    const char* const stateNames[] = {"no read", "no expect", "REJECTED", "ok"};
    size_t n = localizer::sensorCount();
    for (size_t i = 0; i < n && i < 4; i++) {
        pros::screen::print(pros::E_TEXT_MEDIUM, 5 + (int)i, "s%d raw %.1f exp %.1f %s          ", (int)i, s.raw[i], s.expected[i], stateNames[s.state[i]]);
    }
}

void debugTick(pros::Controller& ctrl) {
    if (ctrl.get_digital_new_press(kStartButton)) startRecording();
    if (ctrl.get_digital_new_press(kStopButton)) stopRecording();
    if (ctrl.get_digital_new_press(kTagButton)) {
        std::lock_guard<pros::Mutex> lock(mutex_);
        tag_++;
    }
    if (ctrl.get_digital_new_press(kDumpButton)) dumpRecording();

    // ---- brain screen, 10 times a second (this is called every 10 ms) ----
    debugCount_++;
    if (debugCount_ % 10 != 0) return;

    printScreen();
}

}  // namespace test_session
