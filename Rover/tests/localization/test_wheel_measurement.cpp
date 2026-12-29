#include <gtest/gtest.h>
#include "Estimator.h"
#include "rover_wheel_measurement.hpp"
using namespace rover_wheel;

static Config config() {
  Config c;c.radius=.0275;c.separation=.109;
  for(int i=0;i<6;++i){c.left.push_back("l"+std::to_string(i));c.right.push_back("r"+std::to_string(i));}
  return c;
}
static std::vector<std::string> names() {auto c=config();auto n=c.left;n.insert(n.end(),c.right.begin(),c.right.end());return n;}
static constexpr int64_t epoch=7,base=1000000000,now=420000000;
static Motion motion() {
  Motion m;m.begin=100000000;m.end=400000000;m.receipt_begin=base+m.begin;m.receipt_end=base+m.end;
  m.epoch=epoch;m.geometry_valid=true;m.sigma=.0004;return m;
}
static void fill(Evidence &e,double speed=0) {
  for(int64_t t=80000000;t<=now;t+=10000000)
    ASSERT_TRUE(e.add(names(),std::vector<double>(12,speed/.0275),t,base+t,t,base+t,epoch));
}
TEST(WheelEvidence, RestIsDistinctFromSlowAndReverse) {
  for(double speed:{0.,.005,-.005,.025}) {
    Evidence e(config());e.reset(epoch);fill(e,speed);auto m=motion();m.velocity.x()=speed;
    auto o=e.qualify(m,now,base+now);
    EXPECT_EQ(o.kind,speed==0?Observation::Rest:Observation::Forward)<<o.reason;
    EXPECT_DOUBLE_EQ(o.speed,speed);EXPECT_GT(o.variance,0);
    EXPECT_EQ(e.qualify(m,now,base+now).kind,Observation::Unavailable);
  }
}
TEST(WheelEvidence, KnownFalseRestWindowCannotQualifyZero) {
  Evidence e(config());e.reset(epoch);fill(e,.008944598182825957);
  auto m=motion();m.velocity.x()=.01021875842139;
  auto o=e.qualify(m,now,base+now);EXPECT_NE(o.kind,Observation::Rest);
  // With the independent speed agreeing within uncertainty this may be slow
  // travel. It must retain the measured nonzero wheel speed.
  if(o.kind==Observation::Forward)EXPECT_GT(o.speed,.008);
}
TEST(WheelEvidence, SpinAndCommonSlipAndBodySlidingReject) {
  for(int kind=0;kind<5;++kind) {
    Evidence e(config());e.reset(epoch);fill(e,kind==0?.03:0.);auto m=motion();
    if(kind==1)m.velocity.x()=.012;
    if(kind==2)m.velocity.y()=.012;
    if(kind==3)m.velocity.z()=.012;
    if(kind==4)m.max_gyro=.5;
    EXPECT_EQ(e.qualify(m,now,base+now).kind,Observation::Unavailable);
  }
}
TEST(WheelEvidence, MissingDegenerateAndUncertainLidarReject) {
  for(int kind=0;kind<4;++kind) {
    Evidence e(config());e.reset(epoch);fill(e);auto m=motion();
    if(kind==0)m.geometry_valid=false;
    if(kind==1)m.sigma=.003;
    if(kind==2)m.sigma=0;
    if(kind==3)m.velocity.x()=std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(e.qualify(m,now,base+now).kind,Observation::Unavailable);
  }
}
TEST(WheelEvidence, InvalidWheelInputsClearQualification) {
  for(int kind=0;kind<8;++kind) {
    Evidence e(config());e.reset(epoch);fill(e);auto n=names();std::vector<double> v(12,0.);
    int64_t t=430000000,receipt=base+t,clock=t,steady=receipt,ep=epoch;
    if(kind==0)n[1]=n[0];if(kind==1)n[1]="unknown";if(kind==2)v.pop_back();
    if(kind==3)v[1]=NAN;if(kind==4)v[1]=1;if(kind==5)clock=t-1;
    if(kind==6)steady=receipt-1;if(kind==7)ep++;
    EXPECT_FALSE(e.add(n,v,t,receipt,clock,steady,ep));
    EXPECT_EQ(e.qualify(motion(),t,receipt).kind,Observation::Unavailable);
  }
}
TEST(WheelEvidence, StaleFutureResetAndDwellReject) {
  for(int kind=0;kind<8;++kind) {
    Evidence e(config());e.reset(epoch);fill(e);auto m=motion();int64_t clock=now,steady=base+now;
    if(kind==0)clock=m.end-1;if(kind==1)steady=m.receipt_end-1;
    if(kind==2)clock+=200000000;if(kind==3)steady+=200000000;
    if(kind==4)m.begin=300000000;if(kind==5)m.receipt_begin=m.receipt_end-199999999;
    if(kind==6)m.epoch++;if(kind==7)e.reset(epoch+1);
    EXPECT_EQ(e.qualify(m,clock,steady).kind,Observation::Unavailable);
  }
}
TEST(WheelEvidence, WheelGapAndTransitionReject) {
  for(int kind=0;kind<2;++kind) {
    Evidence e(config());e.reset(epoch);
    for(int64_t t=80000000;t<=now;t+=10000000) {
      if(kind==0&&t>200000000&&t<250000000)continue;
      double speed=kind==1&&t<300000000?.02:0;
      ASSERT_TRUE(e.add(names(),std::vector<double>(12,speed/.0275),t,base+t,t,base+t,epoch));
    }
    EXPECT_EQ(e.qualify(motion(),now,base+now).kind,Observation::Unavailable);
  }
}
TEST(WheelEvidence, OverflowOrderingAndConfigurationReject) {
  auto c=config();c.capacity=4;Evidence e(c);e.reset(epoch);
  for(int64_t t=100000000;t<140000000;t+=10000000)
    EXPECT_TRUE(e.add(names(),std::vector<double>(12,0),t,base+t,t,base+t,epoch));
  EXPECT_FALSE(e.add(names(),std::vector<double>(12,0),140000000,base+140000000,140000000,base+140000000,epoch));
  EXPECT_FALSE(e.add(names(),std::vector<double>(12,0),130000000,base+150000000,150000000,base+150000000,epoch));
  c=config();c.right[0]=c.left[0];EXPECT_THROW(c.validate(),std::invalid_argument);
  c=config();c.prior_weight=1;EXPECT_THROW(c.validate(),std::invalid_argument);
  c=config();c.body_from_imu(0,0)=-1;EXPECT_THROW(c.validate(),std::invalid_argument);
}
static state_input state() {
  state_input s;s.rot=Eigen::AngleAxisd(.17,V3(.3,.4,.5).normalized()).toRotationMatrix();
  s.vel=V3(.04,-.02,.03);s.bg=V3(.001,-.002,.003);return s;
}
TEST(WheelFilter, ActualManifoldJacobianNonidentityMountAndLeverArm) {
  auto c=config();c.body_from_imu=Eigen::AngleAxisd(.3,V3::UnitX()).toRotationMatrix();c.imu_to_body=V3(.1,.04,-.03);
  auto s=state();V3 gyro(.1,.2,.3);auto h=jacobian(s,c);H24 numerical;
  for(int i=0;i<24;++i) {
    Eigen::Matrix<double,24,1>d=Eigen::Matrix<double,24,1>::Zero();d[i]=1e-6;
    auto plus=s,minus=s;plus.boxplus(d);d=-d;minus.boxplus(d);
    numerical.col(i)=(predicted(plus,gyro,c)-predicted(minus,gyro,c))/2e-6;
  }
  EXPECT_TRUE(h.isApprox(numerical,1e-8));
}
TEST(WheelFilter, ManifoldCovarianceResetMatchesBoxminusDerivative) {
  auto s=state();V3 dx(.02,-.01,.03);Eigen::Matrix<double,24,1>d=Eigen::Matrix<double,24,1>::Zero();d.segment<3>(3)=dx;
  auto center=s;center.boxplus(d);M3 numerical;
  for(int i=0;i<3;++i){auto plus=s,minus=s;auto p=d,m=d;p[3+i]+=1e-6;m[3+i]-=1e-6;plus.boxplus(p);minus.boxplus(m);
    Eigen::Matrix<double,24,1>a,b;plus.boxminus(a,center);minus.boxminus(b,center);numerical.col(i)=(a.segment<3>(3)-b.segment<3>(3))/2e-6;}
  EXPECT_TRUE(right_jacobian(dx).isApprox(numerical,1e-8));
}
TEST(WheelFilter, ForwardDoesNotInventLateralOrVerticalMeasurements) {
  auto s=state();s.rot=M3::Identity();s.vel=V3(.04,.02,-.03);P24 p=P24::Identity()*.001;
  Observation o;o.kind=Observation::Forward;o.speed=.005;o.variance=4e-6;
  ASSERT_TRUE(update(s,p,o,V3::Zero(),config()));EXPECT_LT(std::abs(s.vel.x()-.005),.01);
  EXPECT_DOUBLE_EQ(s.vel.y(),.02);EXPECT_DOUBLE_EQ(s.vel.z(),-.03);
  EXPECT_TRUE(p.isApprox(p.transpose(),1e-12));EXPECT_GE(Eigen::SelfAdjointEigenSolver<P24>(p).eigenvalues().minCoeff(),0);
}
#ifdef ROVER_TEST_SCAN_LATERAL
TEST(ScanLateral, RecordedApproachAndSignedMotion) {
  for (double lateral : {1.6292364187286354e-7, -.003, .003}) {
    auto c=config(); c.scan_lateral=true;
    Evidence e(c); e.reset(epoch); fill(e,.005);
    auto m=motion(); m.velocity=V3(.00605067934,lateral,-.000006994);
    m.sigma=.0003663003663;
    auto o=e.qualify(m,now,base+now);
    ASSERT_EQ(o.kind,Observation::Forward);
    ASSERT_TRUE(o.has_lateral);
    EXPECT_DOUBLE_EQ(o.lateral,lateral);
    auto s=state(); s.rot=M3::Identity();
    s.vel=V3(-.002786856,.013236958,.004837619);
    P24 p=P24::Identity()*.001;
    ASSERT_TRUE(update(s,p,o,V3::Zero(),c));
    EXPECT_LT(std::abs(s.vel.y()-lateral),.003);
    EXPECT_GT(s.vel.x(),0);
    EXPECT_DOUBLE_EQ(s.vel.z(),.004837619);
    EXPECT_LT(std::hypot(s.vel.x(),s.vel.y()),.01);
    EXPECT_TRUE(p.isApprox(p.transpose(),1e-12));
    EXPECT_GE(Eigen::SelfAdjointEigenSolver<P24>(p).eigenvalues().minCoeff(),0);
  }
}
TEST(ScanLateral, DoesNotInferRestOrOverrideVetoes) {
  for (int k=0;k<9;k++) {
    auto c=config(); c.scan_lateral=k!=0;
    Evidence e(c); e.reset(epoch);
    if(k!=5) fill(e,.005);
    auto m=motion(); m.velocity.x()=.005;
    if(k==1) m.max_gyro=.01;
    if(k==2) m.velocity.y()=.013;
    if(k==3) m.velocity.x()=-.02;
    if(k==4) m.max_gyro=.5;
    if(k==6) m.geometry_valid=false;
    if(k==7) m.receipt_end-=200000000;
    if(k==8) m.velocity.y()=NAN;
    auto o=e.qualify(m,now,base+now);
    EXPECT_FALSE(o.has_lateral);
    EXPECT_EQ(o.kind,k<2?Observation::Forward:Observation::Unavailable);
  }
}
TEST(ScanLateral, RestAndTravelTransitionsRequireNewCompleteEvidence) {
  auto c=config(); c.scan_lateral=true;
  Evidence e(c); e.reset(epoch);
  for(int i=0;i<5;i++) {
    auto m=motion();
    const int64_t offset=i*400000000LL;
    m.begin+=offset; m.end+=offset;
    m.receipt_begin+=offset; m.receipt_end+=offset;
    for(int64_t t=offset+(i?30000000:80000000);t<=offset+now;t+=10000000) {
      const bool moving=i==2 || (i==1 && t>m.begin+100000000) ||
                        (i==3 && t<m.begin+100000000);
      ASSERT_TRUE(e.add(names(),std::vector<double>(12,moving?.012/.0275:0.),
                        t,base+t,t,base+t,epoch));
    }
    if(i==2) m.velocity.x()=.012;
#ifdef ROVER_HAS_REST_BALANCE
    m.quiet.duration=m.end-m.begin;
    m.quiet.mean=V3(0,0,9.8);
#endif
    auto o=e.qualify(m,now+offset,base+now+offset);
    EXPECT_EQ(o.kind,i%2?Observation::Unavailable:(i==2?Observation::Forward:Observation::Rest));
    EXPECT_EQ(o.has_lateral,i==2);
#ifdef ROVER_HAS_REST_BALANCE
    EXPECT_EQ(o.quiet.duration!=0,i==0||i==4);
#endif
  }
}
#ifdef ROVER_HAS_REST_BALANCE
#ifdef ROVER_HAS_REPEAT_SCAN_BALANCE
#ifdef ROVER_HAS_STATIC_MAP_CI
TEST(StaticMap, RequiresConsecutiveRepeatsAndRecentIndependentSupport) {
  auto c=config();c.scan_lateral=true;
  RepeatSupport r;
  EXPECT_FALSE(r.advance(100000000,191000000,true,true,c));
  for(int k=0;k<5;k++) {
    r.start(100000000);
    ASSERT_TRUE(r.advance(100000000,191000000,true,true,c));
    c.scan_lateral=k!=4;
    EXPECT_FALSE(r.advance(k==0?192000000:191000000,k==1?342000000:282000000,
                           k!=2,k!=3,c));
    EXPECT_EQ(r.confirmed,0);
    EXPECT_FALSE(r.advance(282000000,373000000,true,true,c));
  }
  c.scan_lateral=true;r.start(100000000);
  for(int i=0;i<4;i++)EXPECT_TRUE(r.advance(100000000+i*91000000,191000000+i*91000000,true,true,c));
  EXPECT_FALSE(r.advance(464000000,555000000,true,true,c));
}
TEST(StaticMap, QuietVetoDoesNotConsumeObservationsOrAcceptGaps) {
  auto c=config();c.scan_lateral=true;
  for(int k=0;k<6;++k) {
    Evidence e(c);e.reset(epoch);
    for(int64_t t=80000000;t<=now;t+=10000000) {
      if(k==1&&t>200000000&&t<240000000)continue;
      if(k==2&&t>=400000000)continue;
      const double speed=k==3&&t==200000000?.01:0;
      ASSERT_TRUE(e.add(names(),std::vector<double>(12,speed/.0275),t,base+t,t,base+t,epoch));
    }
    EXPECT_EQ(e.still_quiet(100000000,400000000,k==4?399000000:now,
                            base+now+(k==5?200000000:0)),k==0);
    if(k==0)EXPECT_EQ(e.qualify(motion(),now,base+now).kind,Observation::Rest);
  }
}
#endif
TEST(RestBalance, RepeatScanRequiresExactFitQuietForceAndRotation) {
  for(int i=0;i<7;++i) {
    auto c=config();c.scan_lateral=true;
    Evidence e(c);e.reset(epoch);fill(e,i==5?.005:0.);
    auto m=motion();m.exact_fit=i!=1;
    m.quiet.mean=V3(0,0,9.8);m.quiet.duration=m.end-m.begin;
    if(i==2)m.velocity.y()=.00001;
    if(i==3)m.max_gyro=.001;
    if(i==4)m.quiet.spread=.0002;
    if(i==5)m.velocity.x()=.005;
    if(i==6)m.geometry_valid=false;
    auto o=e.qualify(m,now,base+now);
    EXPECT_EQ(o.quiet.repeat_scan,i==0);
    EXPECT_EQ(o.kind,i==6?Observation::Unavailable:(i==5?Observation::Forward:Observation::Rest));
    if(i<5)EXPECT_DOUBLE_EQ(o.variance,c.rest_sigma*c.rest_sigma+m.sigma*m.sigma);
  }
}
TEST(RestBalance, OnlyForceWeightChangesWithIndependentBlocks) {
  auto c=config();c.scan_lateral=true;
  Observation o;o.kind=Observation::Rest;o.variance=1.134e-6;
  o.quiet.duration=273000000;o.quiet.mean=V3(0,0,9.8);
  auto s=state();s.rot=M3::Identity();s.gravity=V3(0,0,-9.8);
  s.ba=V3(.06049,-.01285,0);s.vel=V3::Zero();
  auto repeat=s;
  P24 p=P24::Identity()*1e-6;
  auto p2=p;
  ASSERT_TRUE(update(s,p,o,V3::Zero(),c));
  o.quiet.repeat_scan=true;
  ASSERT_TRUE(update(repeat,p2,o,V3::Zero(),c));
  EXPECT_LT(imbalance(repeat,o.quiet.mean).norm(),imbalance(s,o.quiet.mean).norm());
  EXPECT_TRUE(p.block(12,12,3,3).isApprox(p2.block(12,12,3,3)));
  EXPECT_TRUE(p2.isApprox(p2.transpose()));
  EXPECT_GE(Eigen::SelfAdjointEigenSolver<P24>(p2).eigenvalues().minCoeff(),0);
}
#endif
TEST(RestBalance, RequiresCompleteQuietWindowAndSeparateRestEvidence) {
  for(int k=0;k<12;++k) {
    auto c=config();c.scan_lateral=k!=7;
    if(k==8)c.imu_to_body.x()=.01;
    auto m=motion();std::deque<InertialSample> history;
    for(int64_t t=m.begin+1000000;t<=m.end;t+=1000000) {
      if((k==1&&t==m.end)||(k==2&&t==200000000)) continue;
      InertialSample sample{t,0,V3(0,0,9.8)};
      if(t==200000000) {
        if(k==3)sample.acceleration.x()=-9.8;
        if(k==4)sample.acceleration.z()=NAN;
        if(k==5)sample.gyro=.01;
        if(k==6)sample.stamp+=1;
      }
      history.push_back(sample);
    }
    m.quiet=quiet_interval(history,m.begin,m.end,c);
    Evidence e(c);e.reset(epoch);fill(e);
    if(k==9)m.velocity.y()=.015;
    if(k==10)m.max_gyro=.01;
    auto o=e.qualify(m,now+(k==11?200000000:0),base+now);
    EXPECT_EQ(o.quiet.duration!=0,k==0)<<k;
    if(k==0)EXPECT_NEAR(o.quiet.mean.z(),9.8,1e-12);
  }
}
TEST(RestBalance, ManifoldDerivativeAndStationaryRegrowth) {
  auto s=state();s.gravity=V3(.03,-.02,-9.8);
  const V3 mean(0,0,9.8);
  H24 numerical;
  for(int i=0;i<24;++i) {
    Eigen::Matrix<double,24,1> d=Eigen::Matrix<double,24,1>::Zero();d(i)=1e-6;
    auto plus=s,minus=s;plus.boxplus(d);d(i)=-1e-6;minus.boxplus(d);
    numerical.col(i)=(imbalance(plus,mean)-imbalance(minus,mean))/2e-6;
  }
  EXPECT_TRUE(balance_jacobian(s).isApprox(numerical,1e-8));
  s.rot=Eigen::AngleAxisd(-.0082,V3::UnitY()).toRotationMatrix();
  s.gravity=V3(0,0,-9.8);s.ba=V3::Zero();s.vel=V3(-.05546,.00157,-.01265);
  auto c=config();c.scan_lateral=true;
  Observation o;o.kind=Observation::Rest;o.variance=1.134e-6;
  o.quiet.duration=273000000;o.quiet.mean=mean;
  const double before=imbalance(s,mean).norm();
  P24 p=P24::Identity()*.001;
  ASSERT_TRUE(update(s,p,o,V3::Zero(),c));
  EXPECT_LT(imbalance(s,mean).norm()*.273,.001);
  EXPECT_GT(before*.273,.01);
  EXPECT_GT(s.vel.norm(),0);EXPECT_LT(s.vel.norm(),.01);
  EXPECT_GE(Eigen::SelfAdjointEigenSolver<P24>(p).eigenvalues().minCoeff(),0);
  o.kind=Observation::Forward;
  EXPECT_FALSE(update(s,p,o,V3::Zero(),c));
}
#endif
#endif
TEST(WheelFilter, RestUpdatesStateCovarianceAndCoupledBias) {
  auto s=state();P24 l=P24::Identity()*.03;l(18,12)=.005;P24 p=l*l.transpose();
  auto old=p;auto bias=s.ba;Observation o;o.kind=Observation::Rest;o.variance=1e-6;
  ASSERT_TRUE(update(s,p,o,V3::Zero(),config()));EXPECT_LT(s.vel.norm(),.01);EXPECT_GT((s.ba-bias).norm(),0);
  EXPECT_FALSE(p.isApprox(old));
}
TEST(WheelFilter, DisabledAndInvalidCandidatesAreAtomic) {
  for(int kind=0;kind<5;++kind){auto s=state(),before=s;P24 p=P24::Identity()*.001,old=p;
    Observation o;o.kind=Observation::Rest;o.variance=1e-6;
    if(kind==0)o.kind=Observation::Unavailable;if(kind==1)o.variance=0;
    if(kind==2)p(0,0)=-1;if(kind==3)p(0,1)=1;if(kind==4)s.vel.x()=5;
    before=s;old=p;EXPECT_FALSE(update(s,p,o,V3::Zero(),config()));
    Eigen::Matrix<double,24,1>d;s.boxminus(d,before);EXPECT_DOUBLE_EQ(d.norm(),0);EXPECT_TRUE(p==old);
  }
}
TEST(WheelFilter, CovarianceIntersectionBoundsUnknownCrossCorrelation) {
  // Compare against the actual linear error covariance with strongly
  // correlated prior and wheel noise, including both correlation signs.
  for(int trial=0;trial<20;++trial) {
    Eigen::Matrix<double,25,25> l=Eigen::Matrix<double,25,25>::Random()*.001;
    auto joint=(l*l.transpose()).eval();P24 prior=joint.topLeftCorner<24,24>();
    auto s=state();s.rot=M3::Identity();s.vel=V3::Zero();
    Observation o;o.kind=Observation::Forward;o.speed=0;o.variance=joint(24,24);
    auto c=config();P24 posterior=prior;
    ASSERT_TRUE(update(s,posterior,o,V3::Zero(),c));
    Eigen::Matrix<double,1,24> h=Eigen::Matrix<double,1,24>::Zero();h(12)=1;
    Eigen::Matrix<double,24,1> k=(prior/c.prior_weight)*h.transpose()/
      ((h*(prior/c.prior_weight)*h.transpose())(0,0)+o.variance/(1-c.prior_weight));
    P24 a=P24::Identity()-k*h;
    for(double sign:{-1.,1.}) {
      Eigen::Matrix<double,24,25> mapping;mapping.leftCols<24>()=a;mapping.col(24)=sign*k;
      P24 actual=mapping*joint*mapping.transpose();
      EXPECT_GE(Eigen::SelfAdjointEigenSolver<P24>(posterior-actual).eigenvalues().minCoeff(),-1e-12);
    }
  }
}
