#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "snapper.hpp"
#include "recorder.hpp"
#include "ekf.hpp"
#include "test_session.hpp"

// TODO: fill in ports, dimensions and PID values below.
// Negative port numbers reverse that motor.

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups
pros::MotorGroup left_motor_group({10,9}, pros::MotorGears::green);  // TODO: left ports
pros::MotorGroup right_motor_group({1,2}, pros::MotorGears::green); // TODO: right ports

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motor_group,
                              &right_motor_group,
                              0,                      // TODO: track width (inches)
                              lemlib::Omniwheel::NEW_4, // TODO: wheel type
                              0,                      // TODO: drivetrain rpm
                              2                       // horizontal drift (LemLib default; tune later)
);

// inertial sensor
pros::Imu imu(6); // TODO: IMU port

// tracking wheels
pros::Rotation vertical_wheel_1(3);
pros::Rotation horizontal_wheel_1(8);
lemlib::TrackingWheel vertical_1(&vertical_wheel_1,lemlib::Omniwheel::NEW_2,1);
lemlib::TrackingWheel horizontal_1(&horizontal_wheel_1,lemlib::Omniwheel::NEW_2,-5.475);
pros::Distance dist0(15);
pros::Distance dist1(16);
pros::Distance dist2(17);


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

/**
 * Runs initialization code. This occurs as soon as the program is started.
 * All other competition modes are blocked by initialize.
 */
void initialize() {
    pros::lcd::initialize();
    chassis.calibrate();                 // or imu.reset(true); wait until it finishes
    session::init(imu, vertical_wheel_1, {&dist0, &dist1, &dist2});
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
}

/**
 * Runs the operator control code (driver control).
 */
void opcontrol() {
	while (true) {
		// get joystick positions
		int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

		// arcade drive
		chassis.arcade(-1*rightX, -1*leftY);

		
        session::tick(controller, leftY, rightX);

		//printing is here
		pros::lcd::print(0, "Robot is running");

		//pros::lcd::print(0, "Robot is running");
		
        // delay to save resources
        pros::delay(10);
	}
}
