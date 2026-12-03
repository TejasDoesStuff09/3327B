#include "motions.hpp"
#include <cstdio> //printf
#include "test_session.hpp" //printScreen

Motions::Voltages headingController(double heading_error, double kP=0.01, double kD=0.00) {
    //calculate regular feedback
    double f = (kP) * heading_error; //no d term for now
        //clamp at 6. Note that we probably need an actual clamping with everything later..
    if (std::fabs(f)>6) {
        f *= 6/f;
    }
    //split difference across the motors
    return {
        -0.5*f,
        0.5*f
    };
}
double targetHeading(double x, double y, double initX, double initY) {
    return std::atan2((y-initY),(x-initX));
}

void Motions::straightDriveTo(double x, double y, double maxVel, double maxAccel, double timeout, double tolerance, double kTheta, double kShortStop) {
    //read initial time, distance
    localizer::Snapshot s = localizer::latest();
    Pose p = localizer::pose(); //pose from the localizer(for x,y,theta)
    
    const double initX = p.x; //inches
    const double initY = p.y; //inches
    const double initTheta =  p.theta; //radians, counter clockwise from +x
    const double targetTheta = targetHeading(x,y,initX,initY); //radians
    const double initDistance = s.distance; //inches
    const double initVelocity = s.velocity; //inches per seconds
    const uint32_t initTime = pros::millis(); //miliseconds
    //calculate distance to travel
    double D = sqrt((x-initX)*(x-initX) + (y-initY)*(y-initY));
    double beta = targetTheta - initTheta; // if heading error gets to a point where it is over some threshold, i think we should just call a lemlib turning funciton to correct it?
    double distanceToDrive = D*cos(beta);

    //build profile once, before the loop starts, since the object itself never changes:
    TrapezoidalProfile Profile(distanceToDrive,maxVel,maxAccel);

    //build the controller 
    VGains gains;

    //further setup
    double outputVoltage = 0; //in Volts
    int loopCount = 0; //only used so we don't print every single loop

    //column names for the terminal printout
    printf("t,target,d,velocity,voltL,voltR,ekf_x,ekf_y,ekf_heading_deg,sigma,s0_raw,s0_exp,s0_state,s1_raw,s1_exp,s1_state,s2_raw,s2_exp,s2_state\n");

    while(true) {
        //get current state
        localizer::Snapshot current = localizer::latest();
        Pose currentPos = localizer::pose();
        double currentDistance = current.distance;
        double currentVel = current.velocity;
        double currentTheta = currentPos.theta;
        double beta = targetTheta - currentTheta;
        double d = currentDistance-initDistance;
        double t = (pros::millis() - initTime)/1000.0; //divide by 1000 to get seconds

        //exit
        if (t*1000>timeout) {
            break;
        }
    
        //get motion profile state
        State targetState = Profile.trapezoidState(t);

        // call velocity controller and store output voltage
        outputVoltage = calcVoltage(targetState,currentVel,d,gains);

        //add heading correction term
        Motions::Voltages turnVoltages = headingController(beta,0.01);
        Motions::Voltages output = {
            outputVoltage+turnVoltages.leftVoltage,
            outputVoltage+turnVoltages.rightVoltage
        };

        //stops short case
        double error = distanceToDrive - d;
        if (t>Profile.duration() && targetState.acceleration == 0.0 && targetState.velocity == 0.0 && std::fabs(error)>tolerance) {
            output = {
                sign(error) * gains.kS + (error)*kShortStop,
                sign(error) * gains.kS + (error)*kShortStop
            };
        }

        //---------------- printing (debug only, delete whenever) ----------------
        //every 5th loop (20 times a second) so the printing doesn't flood the terminal
        if (loopCount % 5 == 0) {
            //brain screen lines 1-7: the same EKF, uncertainty and sensor lines as in driver control
            test_session::printScreen();
            //brain screen: lines 9 and 10, they stay up after the drive ends
            pros::screen::print(pros::E_TEXT_MEDIUM, 9,  "t %.2f  target %.1f  d %.1f      ", t, targetState.pos, d);
            pros::screen::print(pros::E_TEXT_MEDIUM, 10, "err %.1f  volts L %.1f R %.1f      ", error, output.leftVoltage, output.rightVoltage);
            //terminal (pros terminal): same columns as the names printed above
            printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", t, targetState.pos, d, currentVel, output.leftVoltage, output.rightVoltage);
            //EKF pose (inches, heading in IMU-style degrees) and position uncertainty (inches)
            double sigma = std::sqrt(current.P.m[0][0] + current.P.m[1][1]);
            printf(",%.2f,%.2f,%.2f,%.2f", current.ekf.x, current.ekf.y, thetaToHeading(current.ekf.theta), sigma);
            //each sensor: raw and expected reading in inches (-1 = none), state 0 no read, 1 no expect, 2 rejected, 3 ok
            for (int i = 0; i < 3; i++) printf(",%.1f,%.1f,%d", current.raw[i], current.expected[i], current.state[i]);
            printf("\n");
        }
        loopCount++;
        //-------------------------------------------------------------------------

        //push voltage to motors
        Motions::left.move_voltage(output.leftVoltage*1000.0);
        Motions::right.move_voltage(output.rightVoltage*1000.0);

        //delay 
        pros::delay(10);
    }
    //stop the motors after the movement. Might be a good idea to brake them too if it dont wear the motors out too much.
    left.move_voltage(0);
    right.move_voltage(0);

    //final result, after giving the robot a moment to stop rolling
    pros::delay(250);
    double finalDistance = localizer::latest().distance - initDistance;
    pros::screen::print(pros::E_TEXT_MEDIUM, 11, "done: wanted %.2f  got %.2f      ", distanceToDrive, finalDistance);
    printf("done: wanted %.2f got %.2f\n", distanceToDrive, finalDistance);
}








//pranavi was here hehehehehehehehehehehehehehehehehehehehehehehehe