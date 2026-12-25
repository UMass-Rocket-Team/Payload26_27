// Opt-in diagnostic interposer. Forward the identical message and allocation
// to the installed rcl_publish exactly once. No timestamp/QoS/queue changes.
#include "publish_probe_journal.hpp"
#include <rcl/publisher.h>
#include <sensor_msgs/msg/imu.hpp>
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
  if (!topic || std::strcmp(topic, "/imu/data") != 0)
    return original(publisher, message, allocation);
  const auto & imu = *static_cast<const sensor_msgs::msg::Imu *>(message);
  const uint64_t stamp = uint64_t(imu.header.stamp.sec)*1000000000+imu.header.stamp.nanosec;
  rover_imu_publish_trace::journal().mark(1, stamp);
  static thread_local bool recorded = false;
  const char * path = std::getenv("ROVER_CLOCK_THREAD");
  if (path && !recorded) {
    FILE * file = std::fopen(path,"a");
    if (!file) std::abort();
    std::fprintf(file,"%d %ld\n",getpid(),syscall(SYS_gettid));
    std::fclose(file);
    recorded = true;
  }
  rover_imu_publish_trace::journal().mark(2, stamp);
  const rcl_ret_t result = original(publisher, message, allocation);
  rover_imu_publish_trace::journal().mark(3, stamp);
  return result;
}
