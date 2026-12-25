#include <gtest/gtest.h>
#include "rover_input_admission.hpp"
using rover_wheel::InputAdmission;
static constexpr int64_t wall=10000000000LL, sim=2000000000LL;

TEST(InputAdmission, ClockCanStartLateWithoutBufferingUnqualifiedSamples) {
  InputAdmission a(wall);
  for(int i=0;i<400;++i)
    EXPECT_FALSE(a.imu(sim+i*1000000,wall+i*1000000,0,wall+i*1000000,true));
  EXPECT_EQ(a.phase,InputAdmission::WaitClock);
  EXPECT_EQ(a.first_stamp,0);
  a.scan(sim,wall+400000000,sim,wall+400000000,true);
  EXPECT_TRUE(a.imu(sim,wall+401000000,sim,wall+401000000,true));
  EXPECT_EQ(a.phase,InputAdmission::Active);
  EXPECT_EQ(a.first_stamp,sim);
}
TEST(InputAdmission, ClockAloneCannotAdmitAndMissingSensorsExpire) {
  InputAdmission a(wall);
  EXPECT_FALSE(a.imu(sim,wall,sim,wall,true));
  EXPECT_EQ(a.phase,InputAdmission::WaitSensors);
  EXPECT_FALSE(a.clock(sim,wall+InputAdmission::startup_ns+1));
  EXPECT_EQ(a.phase,InputAdmission::Failed);
  a.scan(sim,wall+6000000000,sim,wall+6000000000,true);
  EXPECT_FALSE(a.imu(sim,wall+6000000000,sim,wall+6000000000,true));
}
TEST(InputAdmission, StaleFutureAndMalformedQuorumsCannotActivate) {
  for(int mode=0;mode<4;++mode) {
    InputAdmission a(wall);
    a.scan(sim+(mode==0?1:0),wall,sim+(mode==1?200000000:0),wall,mode!=2);
    EXPECT_FALSE(a.imu(sim+200000000,wall+200000000,sim+200000000,wall+200000000,mode!=3));
    EXPECT_NE(a.phase,InputAdmission::Active);
  }
}
TEST(InputAdmission, FreshImuMustFollowQuorumAndBeFinite) {
  InputAdmission a(wall);a.scan(sim,wall,sim,wall,true);
  EXPECT_FALSE(a.imu(sim+1,wall+1,sim,wall+1,true));
  EXPECT_FALSE(a.imu(sim,wall+1,sim,wall+1,false));
  EXPECT_FALSE(a.imu(sim-1,wall+1,sim,wall+1,true));
  EXPECT_TRUE(a.imu(sim,wall+2,sim,wall+2,true));
}
TEST(InputAdmission, ClockRewindCannotCreateAnotherAdmissionEpoch) {
  InputAdmission a(wall);a.scan(sim,wall,sim,wall,true);
  ASSERT_TRUE(a.imu(sim,wall+1,sim,wall+1,true));
  EXPECT_FALSE(a.clock(sim-1,wall+2));
  EXPECT_EQ(a.phase,InputAdmission::Failed);
  EXPECT_FALSE(a.imu(sim+1000,wall+3,sim+1000,wall+3,true));
}
