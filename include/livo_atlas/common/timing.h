#ifndef LIVO_ATLAS_COMMON_TIMING_H_
#define LIVO_ATLAS_COMMON_TIMING_H_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <vector>

#include "livo_atlas/common/logging.h"

namespace livo_atlas {

using SteadyClock = std::chrono::steady_clock;

inline SteadyClock::time_point StartTiming(bool enabled) {
  return enabled ? SteadyClock::now() : SteadyClock::time_point{};
}

class TimingRecorder {
 public:
  static constexpr std::size_t kDefaultCapacity = 262144;

  struct Stats {
    std::size_t capacity;
    std::size_t recorded;
    std::uint64_t dropped;
    std::size_t reserved_capacity;
  };

  explicit TimingRecorder(std::size_t capacity = kDefaultCapacity);
  TimingRecorder(const TimingRecorder&) = delete;
  TimingRecorder& operator=(const TimingRecorder&) = delete;

  // Reserve before starting producers. Construction and empty Flush allocate
  // no sample storage, including when diagnostics stay disabled.
  void Reserve();
  void Record(const char* stage, double seconds,
              SteadyClock::time_point sampled_at = SteadyClock::now());
  void RecordIterations(int iterations);
  Stats GetStats() const;

  // Call after all producers stop. Data access is synchronized, but formatting
  // and output belong at shutdown, outside the real-time processing path.
  // Repeated empty flushes emit nothing; sequence numbers do not reset.
  void Flush();

 private:
  struct Sample {
    std::array<char, 64> stage{};
    double seconds = 0;
    std::int64_t time_ns = 0;
    std::uint64_t sequence = 0;
    std::uint64_t update_id = 0;
    int iterations = 0;
    char kind = 'n';
    bool is_iterations = false;
  };

  void Append(Sample sample, bool valid);

  const std::size_t capacity_;
  mutable std::mutex mutex_;
  std::mutex flush_mutex_;
  std::vector<Sample> samples_;
  std::uint64_t dropped_ = 0;
  std::uint64_t next_sequence_ = 0;
};

// Only successful frontend updates create a scope. Nested callers restore the
// previous thread context; input and backend threads retain update_id zero.
class TimingUpdateScope {
 public:
  TimingUpdateScope(bool enabled, bool lidar_update);
  ~TimingUpdateScope();
  TimingUpdateScope(const TimingUpdateScope&) = delete;
  TimingUpdateScope& operator=(const TimingUpdateScope&) = delete;

 private:
  const bool enabled_;
  std::uint64_t previous_update_ = 0;
  char previous_kind_ = 'n';
};

void InitializeStageTimings();
// Process-wide diagnostics, like glog. SDK callers explicitly flush after all
// systems and their producer threads stop; finishing one system is insufficient.
void FlushStageTimings();
TimingRecorder::Stats GetStageTimingStats();
void LogStageSeconds(const char* stage, double seconds,
                     SteadyClock::time_point sampled_at = SteadyClock::now());
void LogLioIterations(int iterations);

inline void LogStageTiming(const char* stage, SteadyClock::duration elapsed,
                           SteadyClock::time_point sampled_at) {
  LogStageSeconds(stage, std::chrono::duration<double>(elapsed).count(),
                  sampled_at);
}

inline void LogStageTiming(const char* stage, SteadyClock::duration elapsed) {
  LogStageTiming(stage, elapsed, SteadyClock::now());
}

inline void LogStageTiming(const char* stage, SteadyClock::time_point start) {
  if (start != SteadyClock::time_point{}) {
    const auto sampled_at = SteadyClock::now();
    LogStageTiming(stage, sampled_at - start, sampled_at);
  }
}

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_COMMON_TIMING_H_
