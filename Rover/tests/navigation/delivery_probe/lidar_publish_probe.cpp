// Diagnostic only: forward the identical cloud pointer/allocation exactly once.
#include "publish_probe_journal.hpp"
#include <rcl/publisher.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <sys/syscall.h>

extern "C" rcl_ret_t rcl_publish(
  const rcl_publisher_t * publisher, const void * message,
  rmw_publisher_allocation_t * allocation)
{
  using Function = decltype(&rcl_publish);
  static auto original = reinterpret_cast<Function>(dlsym(RTLD_NEXT, "rcl_publish"));
  if (!original) std::abort();
  if (!publisher || !message) return original(publisher, message, allocation);
  const char * topic = rcl_publisher_get_topic_name(publisher);
  if (!topic || std::strcmp(topic, "/lidar/points") != 0)
    return original(publisher, message, allocation);
  const auto & cloud = *static_cast<const sensor_msgs::msg::PointCloud2 *>(message);
  const uint64_t stamp = uint64_t(cloud.header.stamp.sec)*1000000000+cloud.header.stamp.nanosec;
  auto & journal = rover_imu_publish_trace::journal();
  journal.mark(1, stamp);
  static thread_local bool recorded = false;
  const char * path = std::getenv("ROVER_CLOCK_THREAD");
  if (path && !recorded) {
    FILE * file = std::fopen(path,"a");
    if (!file) std::abort();
    std::fprintf(file,"%d %ld\n",getpid(),syscall(SYS_gettid));
    std::fclose(file);
    recorded = true;
  }
  journal.mark(2, stamp);
  const rcl_ret_t result = original(publisher, message, allocation);
  journal.mark(3, stamp);
  return result;
}
