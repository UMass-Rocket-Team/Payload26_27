#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>
#include "response_state.hpp"
using rover_sim_response::ResponseState;

TEST(Response, FirstPoleMatchesContinuousStep) {
  ResponseState s;
  for (int i=0; i<100; ++i) s.update(2., .001, .1, 1);
  EXPECT_NEAR(s.output, 2.*(1.-std::exp(-1.)), 1e-13);
}
TEST(Response, TwoPolesMatchCriticalStep) {
  ResponseState s;
  for (int i=0; i<100; ++i) s.update(2., .001, .05, 2);
  EXPECT_NEAR(s.output, 2.*(1.-3.*std::exp(-2.)), 1e-13);
}
TEST(Response, StepSubdivisionDoesNotChangePhysicalTime) {
  ResponseState single, subdivided;
  single.stage=subdivided.stage=.8; single.output=subdivided.output=-.2;
  single.update(-1., .073, .05, 2);
  for (const double dt : {.002,.013,.008,.05}) subdivided.update(-1., dt, .05, 2);
  EXPECT_NEAR(single.stage, subdivided.stage, 1e-13);
  EXPECT_NEAR(single.output, subdivided.output, 1e-13);
}
TEST(Response, MonotoneStepAndReverseHaveNoOvershoot) {
  ResponseState s;
  for (const double target : {1., -1., 0.}) {
    const double begin=s.output;
    for (int i=0; i<2000; ++i) {
      const double before=s.output;
      s.update(target, .001, .05, 2);
      EXPECT_LE(s.output, std::max(target, begin)+1e-12);
      EXPECT_GE(s.output, std::min(target, begin)-1e-12);
      if (target>begin) EXPECT_GE(s.output, before-1e-12);
      else EXPECT_LE(s.output, before+1e-12);
    }
    EXPECT_NEAR(s.output,target,1e-12);
  }
}
TEST(Response, ZeroTauPassesThroughAndNoTimeDoesNotAdvance) {
  ResponseState s;
  s.update(3., .001, 0., 2); EXPECT_DOUBLE_EQ(s.output,3.);
  s.update(-3., 0., .05, 2); EXPECT_DOUBLE_EQ(s.output,3.);
  s.update(-3., -.001, .05, 2); EXPECT_DOUBLE_EQ(s.output,3.);
}
