#pragma once
#include <cmath>

namespace rover_sim_response {
// Exact response to a held velocity target. Two equal poles give a critically
// damped response with mean lag 2*tau; constants remain uncalibrated.
struct ResponseState {
  double stage = 0, output = 0;
  void update(double target, double dt, double tau, int order) {
    if (dt <= 0) return;
    if (tau == 0) { stage = output = target; return; }
    if (order == 1) {
      output += (-std::expm1(-dt/tau))*(target-output);
      stage = output;
    } else {
      const double decay = std::exp(-dt/tau), delta = stage-target;
      output = target+((output-target)+delta*dt/tau)*decay;
      stage = target+delta*decay;
    }
  }
};
}
