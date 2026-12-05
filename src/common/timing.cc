#include "livo_atlas/common/timing.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <ostream>
#include <utility>

namespace livo_atlas {
namespace {

struct UpdateContext {
  std::uint64_t id = 0;
  char kind = 'n';
};

thread_local UpdateContext update_context;
std::atomic<std::uint64_t> next_update{0};

TimingRecorder& DefaultRecorder() {
  static TimingRecorder recorder;
  return recorder;
}

const char* KindName(char kind) {
  if (kind == 'l') return "lio";
  if (kind == 'v') return "vio";
  return "none";
}

}  // namespace

TimingRecorder::TimingRecorder(std::size_t capacity) : capacity_(capacity) {}

void TimingRecorder::Reserve() {
  const std::lock_guard<std::mutex> lock(mutex_);
  samples_.reserve(capacity_);
}

void TimingRecorder::Append(Sample sample, bool valid) {
  const std::lock_guard<std::mutex> lock(mutex_);
  sample.sequence = ++next_sequence_;
  if (!valid || samples_.size() == capacity_) {
    ++dropped_;
    return;
  }
  // Direct SDK use can record without initialization. Normal system startup
  // reserves this capacity before callbacks and processing begin.
  if (samples_.capacity() < capacity_) samples_.reserve(capacity_);
  samples_.push_back(std::move(sample));
}

void TimingRecorder::Record(const char* stage, double seconds,
                             SteadyClock::time_point sampled_at) {
  Sample sample;
  sample.seconds = seconds;
  sample.time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                       sampled_at.time_since_epoch())
                       .count();
  sample.update_id = update_context.id;
  sample.kind = update_context.kind;
  const std::size_t length = stage ? std::strlen(stage) : 0;
  const bool valid_name =
      stage && length > 0 && length < sample.stage.size() &&
      std::all_of(stage, stage + length, [](unsigned char character) {
        return (character >= 'a' && character <= 'z') ||
               (character >= 'A' && character <= 'Z') ||
               (character >= '0' && character <= '9') || character == '_';
      });
  const bool valid = valid_name && std::isfinite(seconds) && seconds >= 0;
  if (valid) std::memcpy(sample.stage.data(), stage, length + 1);
  Append(std::move(sample), valid);
}

void TimingRecorder::RecordIterations(int iterations) {
  Sample sample;
  sample.iterations = iterations;
  sample.is_iterations = true;
  sample.time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                       SteadyClock::now().time_since_epoch())
                       .count();
  sample.update_id = update_context.id;
  sample.kind = update_context.kind;
  Append(std::move(sample), iterations >= 0);
}

TimingRecorder::Stats TimingRecorder::GetStats() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return {capacity_, samples_.size(), dropped_, samples_.capacity()};
}

void TimingRecorder::Flush() {
  const std::lock_guard<std::mutex> flush_lock(flush_mutex_);
  std::vector<Sample> completed;
  std::uint64_t dropped;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (samples_.empty() && dropped_ == 0) return;
    completed.swap(samples_);
    dropped = std::exchange(dropped_, 0);
  }
  for (const auto& sample : completed) {
    const auto emit_metadata = [&](std::ostream& stream) -> std::ostream& {
      return stream << " time_ns=" << sample.time_ns
                    << " sequence=" << sample.sequence
                    << " update_id=" << sample.update_id
                    << " kind=" << KindName(sample.kind);
    };
    if (sample.is_iterations) {
      google::LogMessage message(__FILE__, __LINE__, google::GLOG_INFO);
      emit_metadata(message.stream() << "livo_atlas lio_estimation iterations="
                                     << sample.iterations);
    } else {
      google::LogMessage message(__FILE__, __LINE__, google::GLOG_INFO);
      emit_metadata(message.stream()
                    << "livo_atlas timing stage=" << sample.stage.data()
                    << " seconds=" << std::fixed << std::setprecision(9)
                    << sample.seconds);
    }
  }
  LOG(INFO) << "livo_atlas timing_buffer capacity=" << capacity_
            << " recorded=" << completed.size() << " dropped=" << dropped;
  completed.clear();
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (samples_.empty() && samples_.capacity() == 0) {
      samples_.swap(completed);
    }
  }
}

TimingUpdateScope::TimingUpdateScope(bool enabled, bool lidar_update)
    : enabled_(enabled) {
  if (!enabled_) return;
  previous_update_ = update_context.id;
  previous_kind_ = update_context.kind;
  update_context = {next_update.fetch_add(1, std::memory_order_relaxed) + 1,
                    lidar_update ? 'l' : 'v'};
}

TimingUpdateScope::~TimingUpdateScope() {
  if (enabled_) update_context = {previous_update_, previous_kind_};
}

void InitializeStageTimings() { DefaultRecorder().Reserve(); }

void FlushStageTimings() { DefaultRecorder().Flush(); }

TimingRecorder::Stats GetStageTimingStats() {
  return DefaultRecorder().GetStats();
}

void LogStageSeconds(const char* stage, double seconds,
                     SteadyClock::time_point sampled_at) {
  DefaultRecorder().Record(stage, seconds, sampled_at);
}

void LogLioIterations(int iterations) {
  DefaultRecorder().RecordIterations(iterations);
}

}  // namespace livo_atlas
