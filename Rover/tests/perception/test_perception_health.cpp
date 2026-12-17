#include "rover_perception/perception_health.hpp"
#include <gtest/gtest.h>

using rover_perception::Health;
static std::string state(const Health &h) {
  for (const auto &v : h.status().values) if (v.key == "state") return v.value;
  return "";
}

TEST(Health, StartupBoundariesAndValidEmptyProcessing) {
  double t = 10;
  Health h("test", .3, .5, [&] { return t; });
  h.require("raw"); h.require("valid_empty_processing");
  EXPECT_EQ(state(h), "STARTING");
  t += .301; EXPECT_EQ(state(h), "DEGRADED");
  t += .2; EXPECT_EQ(state(h), "UNAVAILABLE");
  h.clock(1000000000); h.seen("raw"); h.seen("valid_empty_processing");
  EXPECT_EQ(state(h), "HEALTHY");
  t += .301; h.seen("raw"); h.clock(1100000000);
  EXPECT_EQ(state(h), "DEGRADED");  // Receipt cannot replace successful processing.
  t += .2; h.seen("raw"); h.clock(1200000000);
  EXPECT_EQ(state(h), "UNAVAILABLE");
}

TEST(Health, FaultsPersistRecoverAndRewindLatches) {
  double t = 10;
  Health h("test", .3, .5, [&] { return t; });
  h.clock(1000000000); h.fault("wrong_frame");
  EXPECT_EQ(state(h), "DEGRADED");
  t += .501; h.clock(2000000000); h.fault("still_invalid");
  EXPECT_EQ(state(h), "UNAVAILABLE");
  h.recovered(); EXPECT_EQ(state(h), "HEALTHY");
  h.clock(500000000); h.recovered();
  EXPECT_EQ(state(h), "UNAVAILABLE");
  EXPECT_EQ(h.status().message, "clock_rewound_restart_full_bringup");
  h.clock(3000000000); EXPECT_EQ(state(h), "UNAVAILABLE");
}

TEST(Health, RejectsInvalidConfiguration) {
  EXPECT_THROW(Health("x", 0, .5), std::invalid_argument);
  EXPECT_THROW(Health("x", .5, .3), std::invalid_argument);
  EXPECT_THROW(Health("x", .3, INFINITY), std::invalid_argument);
  EXPECT_THROW(Health("x", NAN, .5), std::invalid_argument);
}

TEST(Health, ReportedAgeIsNotReplacedByReceiptTime) {
  double t = 10;
  Health h("test", .3, .5, [&] { return t; });
  h.clock(1000000000); h.require("map_update");
  h.seen_age("map_update", .4); EXPECT_EQ(state(h), "DEGRADED");
  h.seen_age("map_update", .6); EXPECT_EQ(state(h), "UNAVAILABLE");
  h.seen_age("map_update", NAN); EXPECT_EQ(state(h), "UNAVAILABLE");
  h.seen_age("map_update", .01); EXPECT_EQ(state(h), "HEALTHY");
}
