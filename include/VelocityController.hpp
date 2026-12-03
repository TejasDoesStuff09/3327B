#pragma once
#include "TrapezoidalProfile.hpp"


/*
This is supposed to be the velocity Controller. 
It receives a velocity target, and outputs a voltage(in Volts) in order to get the
bot to that target velocity */

struct VGains {
    // kS, kV, kA fitted from data/drive_log_12_2.csv (straight driving only)
    double kA=0.030;   // volts per in/s^2
    double kV=0.134;   // volts per in/s
    double kS=0.745;   // volts
    // GUESSES, not fitted: tune on the robot
    double kPos=0.5;   // volts per inch of position error
    double kVel=0.1;   // volts per in/s of velocity error
};

inline int sign(double num) {
    if (num>0) {
        return 1;
    }
    else if (num<0) {
        return -1;
    }
    else {
        return 0;
    }
}

inline double calcVoltage(State target, double measuredVelocity, double measuredPos, const VGains vc) {
    //calculate regular vc values
    double a = target.acceleration * vc.kA;
    double v = target.velocity * vc.kV;
    double s = sign(target.velocity) * vc.kS;
    //calculate feedback term
    double  vFeedback = (target.velocity - measuredVelocity) * vc.kVel;
    double pFeedback = (target.pos - measuredPos) * vc.kPos;
    //clamp to 12 Volts, which is max output
    double volts = a + v + s + vFeedback + pFeedback;
    if (volts > 12) {
        return 12;
    }
    else if (volts < -12) {
        return -12;
    }
    return volts;
}
