#pragma once
/*
Welcome to Motions!

The first Motion is straightDriveTo. It reads in the current state(localizer position and velocity, current time), calls the 
velocity controller with that information, adds an angle-correcting term, and sends that voltage  to the motors. 
*/
#include "localizer.hpp"
#include "TrapezoidalProfile.hpp"
#include "VelocityController.hpp"
#include <optional>
#include<cmath>


class Motions {
private: 
    pros::MotorGroup& left;
    pros::MotorGroup& right;
public:
    struct Voltages{
        double leftVoltage=0; //in Volts
        double rightVoltage=0; //in Volts
    };
    Motions (pros::MotorGroup& left, pros::MotorGroup& right): left(left), right(right) {}
    void straightDriveTo(double x, double y, double maxVel, double maxAccel, 
        double timeout=2000, double tolerance=0.3,double kTheta=3, double kShortStop=0.5); //theta in miliseconds
};
