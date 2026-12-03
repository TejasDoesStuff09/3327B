#include "localizer.hpp"
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <optional>

namespace localizer {

namespace {   // everything in here is private to this file

// ======================= 1. FILL THESE IN =================================

// (the start pose is not a constant here: it is passed to init() / reset())

// Vertical tracking wheel.
constexpr double kWheelDiameter = 2.01;    // inches
constexpr double kWheelOffsetLeft = -1;   // inches left of robot center (negative if it is on the right)
constexpr double kVertSign = -1.0;          // set to -1.0 if the wheel counts DOWN when the robot drives forward

// One row per distance sensor, in the same order you pass them to init().
//   a = inches forward of robot center, b = inches left of center,
//   alphaDeg = which way it faces (0 = straight ahead, counter-clockwise positive, so left = +90),
//   h = height above the floor in inches (needs to be 7 or more)
struct SensorCfg { double a, b, alphaDeg, h; };
const std::vector<SensorCfg> kSensorCfg = {
    {  4.05,  6.25,  90.0, 9.75 },   // sensor 0: left
    {  4.05, -6.25, -90.0, 9.75 },   // sensor 1: right
    {  5.1,  -4.8,    0.0, 9.75 }    // sensor 2: front
};

// Is there a center goal on the field you are testing on?
// false = every sensor uses a walls-only map (use this if the field has only walls).
constexpr bool kHasCenterGoal = false;

// ======================= 2. everything below just works ===================

constexpr double kPi = 3.14159265358979323846;

pros::Imu* imu_ = nullptr;
pros::Rotation* vert_ = nullptr;
std::vector<pros::Distance*> dist_;
std::vector<SensorModel> models_;
std::unique_ptr<Ekf> ekf_;
int tickCount_ = 0;
double lastWheelDeg_ = 0.0;
double lastImuRot_ = 0.0;

// odometry ONLY (no wall sensors), to compare against the EKF
Pose odom_{0, 0, 0};

// The EKF runs in its own task, so opcontrol and autonomous read the same variables as that task.
// Anything shared takes this lock first (std::lock_guard).
pros::Mutex mutex_;
std::unique_ptr<pros::Task> task_;
Snapshot latest_{};
void (*poseListener_)(const Pose&) = nullptr;
void (*stepListener_)(const Snapshot&) = nullptr;

// forward distance since init/reset, and a short history of it to get velocity from
constexpr int kVelocitySteps = 5;   // velocity = change over the last 5 steps (50 ms): less noisy, about 25 ms behind
double distance_ = 0.0;
double distanceHistory_[kVelocitySteps] = {0};
uint32_t timeHistory_[kVelocitySteps] = {0};
int historyCount_ = 0;              // how many steps have been stored since the last reset

// adds this step's distance and returns the smoothed velocity in in/s
double updateVelocity(double d, uint32_t now) {
    distance_ += d;
    int slot = historyCount_ % kVelocitySteps;      // the slot we are about to overwrite holds the oldest value
    double velocity = 0.0;
    if (historyCount_ >= kVelocitySteps && now > timeHistory_[slot]) {
        velocity = (distance_ - distanceHistory_[slot]) / ((now - timeHistory_[slot]) / 1000.0);
    }
    distanceHistory_[slot] = distance_;
    timeHistory_[slot] = now;
    historyCount_++;
    return velocity;
}

// One EKF step: predict, then (every 5th call) the sensor updates, then tell the listeners.
// This runs in the task started by init(), every 10 ms. Nothing here touches the controller or the screen.
void update() {
    std::lock_guard<pros::Mutex> lock(mutex_);   // held for the whole step, so pose() and reset() never see it half done
    if (!ekf_) return;

    // ---- predict: what did the wheel and IMU say we did since the last loop? ----
    double wheelDeg = vert_->get_position() / 100.0;
    double imuRot = imu_->get_rotation();
    // PROS returns infinity when it can't read the IMU (unplugged, wrong port, not calibrated).
    // Feeding that into the EKF makes wrapAngle() loop forever while we hold the lock, which freezes opcontrol too.
    // So skip the step, and put the bad reading on the screen ("IMU inf") so it is visible.
    if (!std::isfinite(imuRot)) {
        latest_.imuHeadingDeg = imu_->get_heading();
        latest_.imuRotationDeg = imuRot;
        lastImuRot_ = imuRot;
        latest_.velocity = 0.0;
        historyCount_ = 0;   // don't measure velocity across the gap
        return;
    }
    if (!std::isfinite(lastImuRot_)) {   // first good reading after a bad one: start counting from here
        lastImuRot_ = imuRot;
        lastWheelDeg_ = wheelDeg;
    }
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
                latest_.raw[i] = raw;
                latest_.expected[i] = expected ? *expected : -1.0;
                if (ekf_->update((int)i, raw)) {
                    accepted |= (1 << i);
                    latest_.state[i] = 3;
                } else {
                    latest_.state[i] = expected ? 2 : 1;
                }
            } else {
                latest_.raw[i] = -1.0;
                latest_.expected[i] = -1.0;
                latest_.state[i] = 0;
            }
        }
    }

    Pose p = ekf_->pose();

    // ---- save everything about this step ----
    latest_.ms = pros::millis();
    latest_.velocity = updateVelocity(d, latest_.ms);
    latest_.distance = distance_;
    latest_.tickCount = tickCount_;
    for (int i = 0; i < kMaxSensors; i++) latest_.mm[i] = mm[i];
    latest_.imuHeadingDeg = imu_->get_heading();
    latest_.imuRotationDeg = imuRot;
    latest_.vertCentideg = vert_->get_position();
    latest_.ekf = p;
    latest_.odom = odom_;
    latest_.P = ekf_->covariance();
    latest_.accepted = accepted;

    // tell whoever asked (main.cpp gives the pose to LemLib, test_session records the snapshot).
    // safe while we hold the lock: the listeners must never call back into localizer.
    if (poseListener_) poseListener_(p);
    if (stepListener_) stepListener_(latest_);
}

}  // namespace

void reset(double startX, double startY, double startHeadingDeg,
           double startPosSigma, double startHeadingSigmaDeg) {
    if (!imu_ || !vert_) return;   // init() has not run yet
    std::lock_guard<pros::Mutex> lock(mutex_);   // the update task uses ekf_, so don't swap it mid-update

    Pose start{startX, startY, headingToTheta(startHeadingDeg)};
    odom_ = start;
    double posVar = startPosSigma * startPosSigma;
    double headSigma = startHeadingSigmaDeg * kPi / 180.0;   // degrees -> radians
    ekf_ = std::make_unique<Ekf>(start, diagonalMatrix3(posVar, posVar, headSigma * headSigma), models_);

    lastWheelDeg_ = vert_->get_position() / 100.0;   // Rotation sensor reports centidegrees
    lastImuRot_ = imu_->get_rotation();

    distance_ = 0.0;
    historyCount_ = 0;
    latest_.distance = 0.0;
    latest_.velocity = 0.0;
}

void init(pros::Imu& imu, pros::Rotation& vert, std::vector<pros::Distance*> sensors,
          double startX, double startY, double startHeadingDeg,
          double startPosSigma, double startHeadingSigmaDeg) {
    imu_ = &imu;
    vert_ = &vert;
    dist_ = sensors;
    if (dist_.size() != kSensorCfg.size()) {
        printf("localizer: you passed %d sensors but kSensorCfg has %d rows\n",
               (int)dist_.size(), (int)kSensorCfg.size());
    }

    std::vector<SensorModel> models;
    for (const SensorCfg& c : kSensorCfg) {
        SensorPos pos{c.a, c.b, c.alphaDeg * kPi / 180.0, c.h};
        models.push_back({pos, constructFieldMap(kHasCenterGoal ? c.h : 9.0)});   // 9.0 = above the goal, walls only
    }

    models_ = models;

    reset(startX, startY, startHeadingDeg, startPosSigma, startHeadingSigmaDeg);

    // the EKF runs here, every 10 ms, no matter what opcontrol or autonomous is doing.
    // delay_until keeps the 10 ms steady even though update() takes some time.
    // (update() counts loops: sensor updates every 5th, recording every 2nd, so keep this at 10 ms)
    if (!task_) {
        task_ = std::make_unique<pros::Task>([] {
            uint32_t now = pros::millis();
            while (true) {
                update();
                pros::Task::delay_until(&now, 10);
            }
        });
    }
}

Pose pose() {
    std::lock_guard<pros::Mutex> lock(mutex_);
    if (!ekf_) return Pose{0, 0, 0};
    return ekf_->pose();
}

Snapshot latest() {
    std::lock_guard<pros::Mutex> lock(mutex_);
    return latest_;
}

size_t sensorCount() {
    return dist_.size() < kSensorCfg.size() ? dist_.size() : kSensorCfg.size();
}

void setPoseListener(void (*listener)(const Pose&)) {
    poseListener_ = listener;
}

void setStepListener(void (*listener)(const Snapshot&)) {
    stepListener_ = listener;
}

}  // namespace localizer
