#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "snapper.hpp"
#include "recorder.hpp"
#include "ekf.hpp"
#include "localizer.hpp"
#include "test_session.hpp"
#include "Motions.hpp"

// TODO: fill in ports, dimensions and PID values below.
// Negative port numbers reverse that motor.

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups
pros::MotorGroup left_motor_group({-10,-9}, pros::MotorGears::green);  // TODO: left ports
pros::MotorGroup right_motor_group({1,2}, pros::MotorGears::green); // TODO: right ports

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
                                              10,  // kD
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
void autonomous() {
	// TODO: autonomous routines
    Pose p = localizer::pose();
    motions.straightDriveTo(p.x + 24*std::cos(p.theta), p.y + 24*std::sin(p.theta),
                            40, 60, 4000, 1.0);   // 24 in straight ahead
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

		
        test_session::setCommands(leftY, rightX);   // only used for the recording
        test_session::debugTick(controller);        // buttons + brain screen

		//printing is here

		//pros::lcd::print(0, "Robot is running");
		
        // delay to save resources
        pros::delay(10);
	}
}
