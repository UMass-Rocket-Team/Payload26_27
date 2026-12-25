// Lazy construction prevents inherited LD_PRELOAD in non-IMU helper processes
// from opening the diagnostic file. Record layout matches clock_trace.hpp.
// Diagnostic only: bounded, preallocated mmap journal; no per-event file writes.
// Records are five little-endian uint64 values on the supported ARM64 host:
// committed sequence, stage (1 entry, 2 pre-publish, 3 post-publish), acquisition,
// CLOCK_MONOTONIC, CLOCK_THREAD_CPUTIME_ID. Zero sequence means unused.
#pragma once
#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <fcntl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

namespace rover_imu_publish_trace {
struct Record { uint64_t sequence, stage, stamp, steady, cpu; };
class Journal {
  static constexpr size_t capacity = 1000000;
  int fd_ = -1;
  Record * records_ = nullptr;
  std::atomic<size_t> next_{0};
public:
  Journal() {
    const char * path = std::getenv("ROVER_CLOCK_TRACE");
    if (!path) return;
    fd_ = open(path, O_CREAT | O_EXCL | O_RDWR, 0644);
    if (fd_ < 0 || ftruncate(fd_, capacity * sizeof(Record)) != 0)
      throw std::runtime_error("cannot create clock diagnostic journal");
    auto mapping = mmap(nullptr, capacity * sizeof(Record), PROT_READ | PROT_WRITE,
                        MAP_SHARED, fd_, 0);
    if (mapping == MAP_FAILED) throw std::runtime_error("cannot mmap clock journal");
    records_ = static_cast<Record *>(mapping);
    // First IMU publish initializes the probe; exclude startup from timing analysis.
    for (size_t i = 0; i < capacity * sizeof(Record); i += 4096)
      reinterpret_cast<volatile char *>(records_)[i] = 0;
  }
  ~Journal() {
    if (records_) { munmap(records_, capacity * sizeof(Record)); close(fd_); }
  }
  void mark(uint64_t stage, uint64_t stamp) {
    if (!records_) return;
    const size_t index = next_.fetch_add(1, std::memory_order_relaxed);
    if (index >= capacity) std::abort(); // Never silently truncate a diagnostic.
    timespec steady{}, cpu{};
    clock_gettime(CLOCK_MONOTONIC, &steady);
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu);
    auto & r = records_[index];
    r.stage = stage; r.stamp = stamp;
    r.steady = uint64_t(steady.tv_sec) * 1000000000 + steady.tv_nsec;
    r.cpu = uint64_t(cpu.tv_sec) * 1000000000 + cpu.tv_nsec;
    __atomic_store_n(&r.sequence, index + 1, __ATOMIC_RELEASE);
  }
};
inline Journal & journal() { static Journal instance; return instance; }
}  // namespace rover_imu_publish_trace
