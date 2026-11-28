// this file is to act as a scrap file to help me test whatever code I can
// without the robot
#include "TrapezoidalProfile.hpp"
#include <cstdio>

int main() {
  double dists[] = {0, 6, 24, 25, 72};
  for (double d : dists) {
    TrapezoidalProfile p(d, 50.0, 100.0); // distance, maxVel, maxAccel
    State end = p.trapezoidState(p.duration());
    std::printf("d=%5.1f  duration=%.3f  endPos=%.3f  endVel=%.3f\n", d,
                p.duration(), end.pos, end.velocity);
  }

  std::printf("\n72 in checkpoints:\n");
  TrapezoidalProfile p(-24.0, 50.0, 100.0);
  double times[] = {0.25,0.49, 1.0, 1.44, 1.94, 2.0};
  for (double t : times) {
    State s = p.trapezoidState(t);
    std::printf("t=%.2f  pos=%.2f  vel=%.2f  accel=%.2f\n", t, s.pos,
                s.velocity, s.acceleration);
  }
}