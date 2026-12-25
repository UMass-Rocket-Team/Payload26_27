// Trial-local read-only IMU take and executor wait timing. Each call forwards once.
#include <rcl/subscription.h>
#include <rcl/wait.h>
#include <sensor_msgs/msg/imu.hpp>
#include <dlfcn.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

namespace {
struct Record {
  uint64_t sequence, kind, stamp, begin, end, cpu, tid;
  int64_t result, source_time, received_time;
};
constexpr size_t capacity = 500000;
uint64_t now(clockid_t id) {
  timespec ts{};
  clock_gettime(id, &ts);
  return uint64_t(ts.tv_sec)*1000000000 + ts.tv_nsec;
}
struct Trace {
  Record * rows;
  size_t used = 0;
  uint64_t tid = syscall(SYS_gettid);
  Trace() {
    int fd = open(std::getenv("ROVER_INTAKE_TRACE"), O_RDWR|O_CREAT|O_EXCL, 0644);
    if (fd < 0 || ftruncate(fd, capacity*sizeof(Record))) std::abort();
    void * ptr = mmap(nullptr, capacity*sizeof(Record), PROT_READ|PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (ptr == MAP_FAILED) std::abort();
    rows = static_cast<Record *>(ptr);
    FILE * f = std::fopen(std::getenv("ROVER_INTAKE_THREAD"), "wx");
    if (!f) std::abort();
    std::fprintf(f, "%d %lu\n", getpid(), static_cast<unsigned long>(tid));
    std::fclose(f);
  }
  void add(uint64_t kind, uint64_t stamp, uint64_t start, uint64_t cpu,
           int result, const rmw_message_info_t * info = nullptr) {
    if (used == capacity) std::abort();
    auto & r = rows[used];
    r = {0, kind, stamp, start, now(CLOCK_MONOTONIC),
         now(CLOCK_THREAD_CPUTIME_ID)-cpu, tid, result,
         info ? info->source_timestamp : 0, info ? info->received_timestamp : 0};
    __atomic_store_n(&r.sequence, ++used, __ATOMIC_RELEASE);
  }
};
// The validation profile assigns only the IMU subscription to its intake executor.
thread_local Trace * intake = nullptr;
}

extern "C" rcl_ret_t rcl_take(const rcl_subscription_t * sub, void * message,
    rmw_message_info_t * info, rmw_subscription_allocation_t * alloc) {
  static auto original = reinterpret_cast<decltype(&rcl_take)>(dlsym(RTLD_NEXT,"rcl_take"));
  if (!original) std::abort();
  const char * topic = sub ? rcl_subscription_get_topic_name(sub) : nullptr;
  if (!topic || std::strcmp(topic,"/imu/data") || !std::getenv("ROVER_INTAKE_TRACE"))
    return original(sub,message,info,alloc);
  static Trace journal;
  intake = &journal;
  const auto start = now(CLOCK_MONOTONIC), cpu = now(CLOCK_THREAD_CPUTIME_ID);
  const auto result = original(sub,message,info,alloc);
  uint64_t stamp = 0;
  if (result == RCL_RET_OK) {
    const auto & t = static_cast<const sensor_msgs::msg::Imu *>(message)->header.stamp;
    stamp = uint64_t(t.sec)*1000000000 + t.nanosec;
  }
  intake->add(1,stamp,start,cpu,result,result == RCL_RET_OK ? info : nullptr);
  return result;
}

extern "C" rcl_ret_t rcl_wait(rcl_wait_set_t * set, int64_t timeout) {
  static auto original = reinterpret_cast<decltype(&rcl_wait)>(dlsym(RTLD_NEXT,"rcl_wait"));
  if (!original) std::abort();
  if (!intake) return original(set,timeout);
  const auto start = now(CLOCK_MONOTONIC), cpu = now(CLOCK_THREAD_CPUTIME_ID);
  const auto result = original(set,timeout);
  intake->add(2,0,start,cpu,result);
  return result;
}
