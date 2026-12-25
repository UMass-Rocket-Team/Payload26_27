#include <gtest/gtest.h>
#include "rover_scan_motion.hpp"
#include <fstream>
#include <random>
using namespace rover_wheel;
static Cloud::Ptr scene(bool walls=true) {
  Cloud::Ptr c(new Cloud);
  for(int a=-10;a<=10;++a)for(int b=-10;b<=10;++b){
    c->emplace_back(a*.08f,b*.08f,-.15f);
    if(walls){c->emplace_back(1.2f,a*.08f,b*.08f+.9f);c->emplace_back(a*.08f,1.3f,b*.08f+.9f);}
  }return c;
}
static Cloud::Ptr moved(const Cloud::Ptr &raw,V3 translation) {
  Cloud::Ptr c(new Cloud);for(const auto &p:*raw){V3 v=p.getVector3fMap().cast<double>()-translation;c->emplace_back(v.x(),v.y(),v.z());}return c;
}
TEST(ScanMotion, ObservableRestAndNonzeroTranslation) {
  auto a=scene();for(V3 shift:{V3::Zero().eval(),V3(.002,-.001,.001),V3(-.003,0,0)}) {
    auto fit=register_scans(a,moved(a,shift));ASSERT_TRUE(fit.valid)<<fit.matches<<" "<<fit.condition<<" "<<fit.rms;
    EXPECT_LT((fit.transform.translation()-shift).norm(),1e-5);EXPECT_GE(fit.sigma_m,.0001);
  }
}
TEST(ScanMotion, PureSlidingWithZeroWheelsRemainsVisible) {
  auto a=scene();auto fit=register_scans(a,moved(a,V3(0,.005,0)));
  ASSERT_TRUE(fit.valid);EXPECT_GT(fit.transform.translation().norm()/.3,.01);
}
TEST(ScanMotion, FloorOnlyAndMissingCloudReject) {
  auto a=scene(false);EXPECT_FALSE(register_scans(a,a).valid);
  Cloud::Ptr empty(new Cloud);EXPECT_FALSE(register_scans(a,empty).valid);
}
static Cloud::Ptr sparse() {
  Cloud::Ptr cloud(new Cloud);std::ifstream input(WHEEL_SCAN_FIXTURE);
  if(!input)throw std::runtime_error("missing sparse scan regression fixture");
  float x,y,z;while(input>>x>>y>>z)cloud->emplace_back(x,y,z);return cloud;
}
TEST(ScanMotion, SparseRecordedScanRecoversSupportedNormalsAndMotion) {
  auto a=sparse();ASSERT_EQ(a->size(),554u);
  for(V3 shift:{V3::Zero().eval(),V3(.002,-.001,.001),V3(-.003,0,0),V3(0,.005,0)}) {
    auto fit=register_scans(a,moved(a,shift));
    ASSERT_TRUE(fit.valid)<<fit.matches<<" "<<fit.condition<<" "<<fit.rms;
    EXPECT_GE(fit.matches,.35*a->size());EXPECT_GT(fit.expanded_normals,0);
    EXPECT_LT((fit.transform.translation()-shift).norm(),.0001);
    EXPECT_LT(fit.rms,.01);EXPECT_GE(fit.condition,1e-5);
  }
}
TEST(ScanMotion, ExpandedNormalsKeepRadiusRankAndPlaneResidualBounds) {
  auto a=sparse();pcl::KdTreeFLANN<pcl::PointXYZ> tree;tree.setInputCloud(a);
  int expanded=0;
  for(size_t i=0;i<a->size();++i) {
    auto s=plane_support(*a,tree,i);if(!s.count)continue;
    expanded+=s.count>8;
    std::vector<int> ids(s.count);std::vector<float>d(s.count);
    ASSERT_EQ(tree.nearestKSearch((*a)[i],s.count,ids,d),s.count);
    EXPECT_LE(d.back(),.75*.75);
    V3 mean=V3::Zero();for(int id:ids)mean+=(*a)[id].getVector3fMap().cast<double>()/s.count;
    for(int id:ids)EXPECT_LE(std::abs(s.normal.dot((*a)[id].getVector3fMap().cast<double>()-mean)),.01);
  }
  EXPECT_GT(expanded,0);
}
TEST(ScanMotion, CornerLineAndUnstructuredOutliersDoNotBecomePlanes) {
  for(bool corner:{false,true}) {
    Cloud::Ptr a(new Cloud);a->emplace_back(0,0,0);
    for(int i=1;i<=32;++i){a->emplace_back(i*.02f,0,0);if(corner){a->emplace_back(0,i*.02f,0);a->emplace_back(0,0,i*.02f);}}
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;tree.setInputCloud(a);
    EXPECT_EQ(plane_support(*a,tree,0).count,0);
  }
  Cloud::Ptr random(new Cloud);std::mt19937 generator(42);std::uniform_real_distribution<float>d(-2,2);
  for(int i=0;i<554;++i){const float x=d(generator),y=d(generator),z=d(generator);random->emplace_back(x,y,z);}
  EXPECT_FALSE(register_scans(random,random).valid);
}
TEST(ScanMotion, SparseFloorRemainsDirectionallyDegenerate) {
  Cloud::Ptr floor(new Cloud);
  for(int i=0;i<180;++i){double angle=i*2*std::acos(-1.)/180.;floor->emplace_back(.89*std::cos(angle),.89*std::sin(angle),-.14);}
  EXPECT_FALSE(register_scans(floor,floor).valid);
}
TEST(ScanMotion, SparseSlidingAndBlockedSpinCannotQualifyRest) {
  Config c;c.left={"left"};c.right={"right"};c.radius=.0275;c.separation=.109;
  auto a=sparse();
  for(bool sliding:{false,true}) {
    auto fit=register_scans(a,moved(a,sliding?V3(0,.005,0):V3::Zero().eval()));ASSERT_TRUE(fit.valid);
    Evidence e(c);
    for(int64_t t=80000000;t<=410000000;t+=10000000)
      ASSERT_TRUE(e.add({"left","right"},std::vector<double>(2,sliding?0.:.01/c.radius),t,1000000000+t,t,1000000000+t,0));
    Motion m;m.begin=100000000;m.end=400000000;m.receipt_begin=1100000000;m.receipt_end=1400000000;
    m.geometry_valid=fit.valid;m.velocity=fit.transform.translation()/.3;m.sigma=fit.sigma_m/.3;
    EXPECT_EQ(e.qualify(m,410000000,1410000000).kind,Observation::Unavailable);
  }
}
