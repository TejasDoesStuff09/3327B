#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "snapper.hpp"
#include "recorder.hpp"
#include "ekf.hpp"
#include "localizer.hpp"
#include "lift.hpp"
#include "motion_tests.hpp"
#include "test_session.hpp"
#include "Motions.hpp"

// TODO: fill in ports, dimensions and PID values below.
// Negative port numbers reverse that motor.

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups
pros::MotorGroup left_motor_group({-10,-9}, pros::MotorGears::green);  // TODO: left ports
pros::MotorGroup right_motor_group({1,2}, pros::MotorGears::green); // TODO: right ports

// ---- lift ----  measured by Tele. kHasLift = false turns R1 / R2 off.
constexpr bool kHasLift = true;
pros::MotorGroup lift_motor_group({20,-11}, pros::MotorGears::red);   // TODO: signs are a guess, check that both push UP
// double reverse four-bar: the bottom arm is 12.5 in and the top arm 13 in. Both swing through the same angle, so the
// rise is (12.5 + 13) * (change in sin(angle)). Lift uses 2 * armLength, so we give it the average.
// The top arm's pivot sitting a gear radius higher is a fixed offset, so it doesn't change how far the claw RISES.
Lift lift(&lift_motor_group, {(12.5 + 13.0) / 2.0,   // average arm length, inches
                              12.0 / 60.0,           // arm degrees per motor degree: 12T on the motor, 60T on the arm
                              -45.0});               // bottom arm angle at rest, degrees (negative = below horizontal)

// stacking presets (inches). Goal tops from the field drawings: short 3.25, medium 5.77, tall 8.77
constexpr double kGoalTop = 3.25;             // which goal the baseline is for
constexpr double kPieceBottomAtRest = 1.875;  // height off the floor of the bottom of a HELD piece, lift at bottom
constexpr double kClearance = 0.5;            // gap above the goal when placing
constexpr double kStackStep = 9.75;           // rise per pin/cup stack
constexpr double kMaxRise = 41.0;             // allows levels 1-5 (level 5 = 40.9 in, bottom arm about 64 deg up)

// ---- claw (pneumatic) ----  L1 on the controller opens / closes it
constexpr char kClawPort = 'A';                       // TODO: the 3-wire port the solenoid is plugged into
pros::adi::Pneumatics claw(kClawPort, false);         // false = starts retracted
bool clawExtended = false;

// runs as its own task, so the claw button works no matter what opcontrol is busy with
void clawTask() {
    while (true) {
        // not while disabled: the robot shouldn't move then
        if (!pros::competition::is_disabled() && controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
            clawExtended = !clawExtended;    // flip it on every press
            if (clawExtended) claw.extend();
            else claw.retract();
        }
        pros::delay(20);
    }
}

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motor_group,
                              &right_motor_group,
                              0,                      // TODO: track width (inches)
                              lemlib::Omniwheel::NEW_4, // TODO: wheel type
                              0,                      // TODO: drivetrain rpm
                              2                       // horizontal drift (LemLib default; tune later)
);
Motions motions(left_motor_group,right_motor_group);
// inertial sensor
pros::Imu imu(6); // TODO: IMU port

// tracking wheels
pros::Rotation vertical_wheel_1(3);
pros::Rotation horizontal_wheel_1(8);
lemlib::TrackingWheel vertical_1(&vertical_wheel_1,lemlib::Omniwheel::NEW_2,1);
lemlib::TrackingWheel horizontal_1(&horizontal_wheel_1,lemlib::Omniwheel::NEW_2,-5.475);
pros::Distance dist0(15);
pros::Distance dist1(14);
pros::Distance dist2(13);


// odometry settings (no tracking wheels yet: drive motors + IMU only)
lemlib::OdomSensors sensors(nullptr, // vertical tracking wheel 1
                            nullptr, // vertical tracking wheel 2
                            nullptr, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2
                            &imu);

// lateral PID controller (LemLib example values, not tuned)
lemlib::ControllerSettings lateral_controller(10,  // kP
                                              0,   // kI
                                              3,   // kD
                                              3,   // anti windup
                                              1,   // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3,   // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20   // maximum acceleration (slew)
);

// angular PID controller (LemLib example values, not tuned)
lemlib::ControllerSettings angular_controller(2,   // kP
                                              0,   // kI
                                              13,  // kD
                                              3,   // anti windup
                                              1,   // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3,   // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0    // maximum acceleration (slew)
);

// create the chassis
lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);
SensorPos dSensor1 {
    -6.25,
    4.05,
    -90,
    7.25

};
SensorPos dSensor2 {
    6.25,
    4.05,
    90,
    7.25


};
SensorPos dSensor3 {
    4.8,
    5.10,
    0,
    9.75,
};
// Recorder recorder(
//     //set drivetrain voltage
//     [](double volts) {
//         pros::MotorGroup left_motors.move_voltage(volts * 1000);
//         pros::MotorGroup left_motors.move_voltage(volts * 1000);
//     },

//     //get drivetrain velocity
//     []() -> double {
//         //calculate from odometry position changes
//         //this will be implemented using previous position and time
//         return 0.0;
//     },

//     // Get current odometry position
//     []() -> FieldPoint {
//         lemlib::Pose pose = chassis.getPose();

//         return FieldPoint{
//             pose.x,
//             pose.y,
//             pose.theta
//         };
//     }
// );

// //running each test twice
// recorder.runAllTests(2,true);

// true  (Option B): LemLib's own odometry is switched off. It only starts when chassis.calibrate() runs,
//                   so we skip that, and chassis.getPose() is just whatever the EKF last gave it.
// false (Option A): chassis.calibrate() runs and LemLib's odometry keeps running,
//                   the EKF pose just overwrites it every 10 ms.
constexpr bool kDisableLemlibOdom = true;

// where the robot starts for now (field frame, inches; heading is IMU style: 0 = facing the 0-degree wall, clockwise positive)
constexpr double kStartX = -(46.2 - 8.0625);
constexpr double kStartY = 9.6;
constexpr double kStartHeadingDeg = 0.0;

// localizer calls this with the EKF pose after every update and we hand it to LemLib.
// LemLib's setPose wants heading in degrees, clockwise from +y (same as the IMU), so convert from our theta.
void feedLemlib(const Pose& p) {
    chassis.setPose(p.x, p.y, thetaToHeading(p.theta));
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 * All other competition modes are blocked by initialize.
 */
void initialize() {
    static pros::Task claw_control(clawTask);   // static, so it is only ever created once
    if (kHasLift) {
        lift_motor_group.set_encoder_units_all(pros::MotorUnits::degrees);   // Lift does its math in degrees, so say so
        lift.tare();   // the lift MUST be resting at the bottom when the program starts
        lift_motor_group.set_brake_mode_all(pros::MotorBrake::hold);
        lift.setSteps({kGoalTop + kClearance - kPieceBottomAtRest, kStackStep, kMaxRise});
    }
    // no pros::lcd::initialize(): printing through LVGL froze the program (lv_inv_area assert), we use pros::screen instead
    if (kDisableLemlibOdom) {
        imu.reset(true);   // blocks until the IMU is calibrated (chassis.calibrate() would do this AND start LemLib's odometry)
    } else {
        chassis.calibrate();
    }
    test_session::init(left_motor_group, right_motor_group);   // before localizer::init, so no step is missed by the recording
    localizer::setPoseListener(feedLemlib);
    localizer::init(imu, vertical_wheel_1, {&dist0, &dist1, &dist2}, kStartX, kStartY, kStartHeadingDeg);
}

/**
 * Runs while the robot is disabled, either from the Field Management System
 * or the VEX Competition Switch, following either autonomous or opcontrol.
 */
void disabled() {}

/**
 * Runs after initialize() when connected to the Field Management System or
 * the VEX Competition Switch. Exits when the robot is enabled.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code.
 */
// turn tuning: turns to a heading with LemLib and reports how it went (brain lines 9-10 and terminal)
void turnTest(double targetDeg) {
    auto errorNow = [&] {   // degrees left to turn, -180 to 180
        return std::remainder(targetDeg - thetaToHeading(localizer::pose().theta), 360.0);
    };
    double firstError = errorNow();
    double overshoot = 0;
    uint32_t start = pros::millis();

    chassis.turnToHeading(targetDeg, 3000);   // 3000 ms timeout, runs in the background
    while (chassis.isInMotion()) {
        double e = errorNow();
        if (e * firstError < 0) overshoot = std::max(overshoot, std::fabs(e));   // sign flipped = went past
        pros::delay(10);
    }
    int took = pros::millis() - start;
    pros::delay(500);   // let it settle before reading the final error

    int line = firstError > 0 ? 9 : 10;   // clockwise turn on line 9, counter-clockwise on line 10
    pros::screen::print(pros::E_TEXT_MEDIUM, line, "turn %.0f: %d ms over %.1f end %.1f      ", firstError, took, overshoot, errorNow());
    printf("turn %.0f: %d ms, overshoot %.1f deg, final error %.1f deg\n", firstError, took, overshoot, errorNow());
}

void autonomous() {
    // 24 x 24 in square (forward, then to the right), then raise the lift
    runSquareTest(motions, chassis);
    if (kHasLift) lift.moveToHeight(18.0);   // inches the claw rises above its bottom position

    // other tests:
    //   turn tuning:      turnTest(thetaToHeading(localizer::pose().theta) + 90);
    //   distance tests:   runMotionTests(motions, chassis, controller);
}

/**
 * Runs the operator control code (driver control).
 */
void opcontrol() {
	bool linearTestDrive = false;   // see the RIGHT arrow below
	while (true) {
		// get joystick positions
		int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

		// RIGHT arrow toggles the test drive (for the kS/kV/kA logs): same stick mapping as the arcade call below,
		// but straight to the motors with no drive curve, so stick = voltage (127 = 12 V) and the log is clean.
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
			linearTestDrive = !linearTestDrive;
			controller.rumble(linearTestDrive ? "-" : ".");   // long buzz = test drive on, short = off
		}
		pros::screen::print(pros::E_TEXT_MEDIUM, 8, "drive: %s          ", linearTestDrive ? "LINEAR TEST" : "normal");

		if (linearTestDrive) {
			// same inputs as chassis.arcade(throttle, turn) below, minus the drive curve
			int throttle = leftY;
			int turn = rightX;
			int leftPower = throttle + turn;
			int rightPower = throttle - turn;
			int biggest = std::max(std::abs(leftPower), std::abs(rightPower));
			if (biggest > 127) {   // scale both down together so the turn ratio is kept
				leftPower = leftPower * 127 / biggest;
				rightPower = rightPower * 127 / biggest;
			}
			left_motor_group.move(leftPower);
			right_motor_group.move(rightPower);
		} else {
			// arcade drive
			chassis.arcade(leftY, rightX);
		}

		
        // lift presets: R1 = one level up, R2 = one level down (the level shows on the controller)
        if (kHasLift) {
            bool up = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1);
            bool down = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2);
            if (up) lift.stepUp();
            if (down) lift.stepDown();
            if (up || down) controller.print(1, 0, "lift level %d  ", lift.level());
        }

        test_session::setCommands(leftY, rightX);   // only used for the recording
        test_session::debugTick(controller);        // buttons + brain screen

		//printing is here

		//pros::lcd::print(0, "Robot is running");
		
        // delay to save resources
        pros::delay(10);
	}
}
