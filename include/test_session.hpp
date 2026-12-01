#pragma once
// ===========================================================================
// test_session.hpp  --  drop this into your PROS project's include/ folder.
//
// What it does, all in one place:
//   1. Runs the EKF live (predict every loop, sensor updates 20 times a second)
//      and shows the pose on the brain screen.
//   2. Records EVERYTHING in the brain's memory (no SD card needed) and prints it
//      as CSV over the USB cable when you ask, so you can analyze it at home:
//        - raw distance sensor readings   (for the sensor noise test)
//        - IMU, tracking wheel, commanded drive values  (for the kS/kV/kA fit)
//        - what the EKF thought            (for tuning and replay)
//
// How to use it (3 steps):
//   A. In main.cpp:   #include "test_session.hpp"
//   B. In initialize(), AFTER the IMU finished calibrating:
//        session::init(imu, vertical, {&distFront, &distLeft});
//        (one pointer per distance sensor, same order as kSensorCfg below)
//   C. In opcontrol(), inside your while loop (which must end in pros::delay(10)):
//        session::tick(master, leftCmd, rightCmd);
//        leftCmd / rightCmd = the numbers you send to the drive each loop
//        (-127..127, or millivolts, just be consistent).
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
#include "ekf.hpp"
#include <cstdio>
#include <memory>
#include <vector>

namespace session {

// ======================= 1. FILL THESE IN =================================

// Where you place the robot at the start of a run (field frame, inches),
// and which way it faces in IMU style: 0 = facing the 0-degree wall, clockwise positive.
constexpr double kStartX = -(46.2-8.0625);
constexpr double kStartY = (9.6);
constexpr double kStartHeadingDeg = 0.0;

// Vertical tracking wheel.
constexpr double kWheelDiameter = 2.01;    // inches
constexpr double kWheelOffsetLeft = -1;   // inches left of robot center (negative if it is on the right)
constexpr double kVertSign = -1.0;          // set to -1.0 if the wheel counts DOWN when the robot drives forward

// One row per distance sensor, in the same order you pass them to init().
//   a = inches forward of robot center, b = inches left of center,
//   alphaDeg = which way it faces (0 = straight ahead, counter-clockwise positive, so left = +90),
//   h = height above the floor in inches (needs to be 7 or more)
struct SensorCfg { double a, b, alphaDeg, h; };
inline const std::vector<SensorCfg> kSensorCfg = {
    {  4.05,  6.25,  90.0, 9.75 },   // sensor 0: left
    {  4.05, -6.25, -90.0, 9.75 },   // sensor 1: right
    {  5.1,  -4.8,    0.0, 9.75 }    // sensor 2: front
};

// Is there a center goal on the field you are testing on?
// false = every sensor uses a walls-only map (use this if the field has only walls).
constexpr bool kHasCenterGoal = false;

constexpr auto kStartButton = pros::E_CONTROLLER_DIGITAL_A;
constexpr auto kStopButton  = pros::E_CONTROLLER_DIGITAL_B;
constexpr auto kTagButton   = pros::E_CONTROLLER_DIGITAL_X;
constexpr auto kDumpButton  = pros::E_CONTROLLER_DIGITAL_Y;

// ======================= 2. everything below just works ===================

constexpr double kPi = 3.14159265358979323846;

inline pros::Imu* imu_ = nullptr;
inline pros::Rotation* vert_ = nullptr;
inline std::vector<pros::Distance*> dist_;
inline std::unique_ptr<Ekf> ekf_;
inline int tag_ = 0;
inline int tickCount_ = 0;
inline double lastWheelDeg_ = 0.0;
inline double lastImuRot_ = 0.0;

constexpr int kMaxSensors = 4;
constexpr size_t kMaxRows = 9000;   // recorded at 50 Hz, so about 3 minutes

struct Row {
    uint32_t ms;
    int16_t tag;
    int16_t mm[kMaxSensors];
    float imuHeading, imuRotation;
    int32_t vertCentideg;
    float cmdL, cmdR;
    float ex, ey, eHeading;
    float ox, oy;
    uint8_t accepted;
};
inline std::vector<Row> rows_;
inline bool recording_ = false;

// odometry ONLY (no wall sensors), to compare against the EKF
inline Pose odom_{0, 0, 0};

// what each sensor did on its last update (shown on the brain screen)
//   state 0 = no valid reading, 1 = no expected reading at our pose, 2 = rejected, 3 = used
inline std::vector<SensorModel> models_;
inline double dbgRaw_[kMaxSensors] = {0};
inline double dbgExp_[kMaxSensors] = {0};
inline int dbgState_[kMaxSensors] = {0};

inline void init(pros::Imu& imu, pros::Rotation& vert, std::vector<pros::Distance*> sensors) {
    imu_ = &imu;
    vert_ = &vert;
    dist_ = sensors;
    if (dist_.size() != kSensorCfg.size()) {
        printf("session: you passed %d sensors but kSensorCfg has %d rows\n",
               (int)dist_.size(), (int)kSensorCfg.size());
    }

    std::vector<SensorModel> models;
    for (const SensorCfg& c : kSensorCfg) {
        SensorPos pos{c.a, c.b, c.alphaDeg * kPi / 180.0, c.h};
        models.push_back({pos, constructFieldMap(kHasCenterGoal ? c.h : 9.0)});   // 9.0 = above the goal, walls only
    }

    models_ = models;

    Pose start{kStartX, kStartY, headingToTheta(kStartHeadingDeg)};
    odom_ = start;
    double posVar = 0.5 * 0.5;                                  // 0.5 in
    double headVar = (1.0 * kPi / 180.0) * (1.0 * kPi / 180.0); // 2 degrees
    ekf_ = std::make_unique<Ekf>(start, diagonalMatrix3(posVar, posVar, headVar), models);

    lastWheelDeg_ = vert_->get_position() / 100.0;   // Rotation sensor reports centidegrees
    lastImuRot_ = imu_->get_rotation();
}

inline void startRecording() {
    rows_.clear();
    rows_.reserve(kMaxRows);
    recording_ = true;
}

inline void stopRecording() {
    recording_ = false;
}

// prints the whole recording as CSV over USB (shows up in `pros terminal`)
inline void dumpRecording() {
    recording_ = false;
    printf("\n=====CSV START=====\n");
    printf("ms,tag");
    for (size_t i = 0; i < kSensorCfg.size() && i < kMaxSensors; i++) printf(",s%d_mm", (int)i);
    printf(",imu_heading_deg,imu_rotation_deg,vert_centideg,cmdL,cmdR,ekf_x,ekf_y,ekf_heading_deg,odom_x,odom_y,accepted\n");
    for (const Row& r : rows_) {
        printf("%lu,%d", (unsigned long)r.ms, (int)r.tag);
        for (size_t i = 0; i < kSensorCfg.size() && i < kMaxSensors; i++) printf(",%d", (int)r.mm[i]);
        printf(",%.2f,%.2f,%d,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%d\n",
               r.imuHeading, r.imuRotation, (int)r.vertCentideg,
               r.cmdL, r.cmdR, r.ex, r.ey, r.eHeading, r.ox, r.oy, (int)r.accepted);
        pros::delay(3);   // so the USB link does not drop lines
    }
    printf("=====CSV END (%d rows)=====\n", (int)rows_.size());
}

inline void tick(pros::Controller& ctrl, double cmdLeft, double cmdRight) {
    if (!ekf_) return;

    if (ctrl.get_digital_new_press(kStartButton)) startRecording();
    if (ctrl.get_digital_new_press(kStopButton)) stopRecording();
    if (ctrl.get_digital_new_press(kTagButton)) tag_++;
    if (ctrl.get_digital_new_press(kDumpButton)) dumpRecording();

    // ---- predict: what did the wheel and IMU say we did since the last loop? ----
    double wheelDeg = vert_->get_position() / 100.0;
    double imuRot = imu_->get_rotation();
    double dTheta = imuTurnToDTheta(imuRot - lastImuRot_);
    double wheelInches = wheelRotationToInches(kVertSign * (wheelDeg - lastWheelDeg_), kWheelDiameter);
    double d = forwardDistanceFromWheel(wheelInches, kWheelOffsetLeft, dTheta);
    lastWheelDeg_ = wheelDeg;
    lastImuRot_ = imuRot;
    ekf_->predict({d, dTheta});
    odom_ = predictPose(odom_, {d, dTheta});

    // ---- read the distance sensors; use them for an update every 5th loop (20 Hz) ----
    tickCount_++;
    bool doUpdate = (tickCount_ % 5 == 0);
    int accepted = 0;
    int32_t mm[kMaxSensors] = {0};
    size_t n = dist_.size() < kSensorCfg.size() ? dist_.size() : kSensorCfg.size();
    for (size_t i = 0; i < n && i < kMaxSensors; i++) {
        mm[i] = dist_[i]->get();
        bool valid = (mm[i] > 0 && mm[i] < 9000);   // the sensor says ~9999 when it sees nothing
        if (doUpdate) {
            if (valid) {
                double raw = mmToInches((double)mm[i]);
                std::optional<double> expected = expectedDistance(ekf_->pose(), models_[i]);
                dbgRaw_[i] = raw;
                dbgExp_[i] = expected ? *expected : -1.0;
                if (ekf_->update((int)i, raw)) {
                    accepted |= (1 << i);
                    dbgState_[i] = 3;
                } else {
                    dbgState_[i] = expected ? 2 : 1;
                }
            } else {
                dbgRaw_[i] = -1.0;
                dbgExp_[i] = -1.0;
                dbgState_[i] = 0;
            }
        }
    }

    Pose p = ekf_->pose();
    Matrix3 P = ekf_->covariance();

    // ---- record one row every 2nd loop (50 Hz) ----
    if (recording_ && tickCount_ % 2 == 0 && rows_.size() < kMaxRows) {
        Row r{};
        r.ms = pros::millis();
        r.tag = (int16_t)tag_;
        for (int i = 0; i < kMaxSensors; i++) r.mm[i] = (int16_t)mm[i];
        r.imuHeading = (float)imu_->get_heading();
        r.imuRotation = (float)imuRot;
        r.vertCentideg = vert_->get_position();
        r.cmdL = (float)cmdLeft;
        r.cmdR = (float)cmdRight;
        r.ex = (float)p.x;
        r.ey = (float)p.y;
        r.eHeading = (float)thetaToHeading(p.theta);
        r.ox = (float)odom_.x;
        r.oy = (float)odom_.y;
        r.accepted = (uint8_t)accepted;
        rows_.push_back(r);
    }

    // ---- brain screen, 10 times a second ----
    if (tickCount_ % 10 == 0) {
        pros::lcd::print(0, "EKF x %.1f y %.1f", p.x, p.y);
        pros::lcd::print(1, "EKF heading %.1f  IMU %.1f", thetaToHeading(p.theta), imu_->get_heading());
        pros::lcd::print(2, "sig %.2f  odom-only %.1f %.1f", std::sqrt(P.m[0][0] + P.m[1][1]), odom_.x, odom_.y);
        pros::lcd::print(3, "tag %d   REC %s   rows %d", tag_, recording_ ? "ON" : "off", (int)rows_.size());
        const char* const stateNames[] = {"no read", "no expect", "REJECTED", "ok"};
        for (size_t i = 0; i < n && i < 4; i++) {
            pros::lcd::print(4 + (int)i, "s%d raw %.1f exp %.1f %s", (int)i, dbgRaw_[i], dbgExp_[i], stateNames[dbgState_[i]]);
        }
    }
}

}  // namespace session