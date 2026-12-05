#include "livo_atlas/common/timing.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <ctime>
#include <limits>
#include <regex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace livo_atlas {
namespace {

class TimingLog : public google::LogSink {
 public:
  TimingLog() { google::AddLogSink(this); }

  ~TimingLog() override { google::RemoveLogSink(this); }

  void send(google::LogSeverity, const char*, const char*, int,
            const std::tm*, const char* message,
            std::size_t message_len) override {
    const std::string_view text(message, message_len);
    if (text.find("livo_atlas timing stage=") != std::string_view::npos) {
      ++samples;
    }
    if (text.find("livo_atlas timing") != std::string_view::npos ||
        text.find("livo_atlas lio_estimation") != std::string_view::npos) {
      records.emplace_back(text);
    }
  }

  int samples = 0;
  std::vector<std::string> records;
};

TEST(TimingTest, RecordingDoesNotLogOnTheProducer) {
  TimingLog log;
  LogStageSeconds("test_work", 0.125);
  EXPECT_EQ(log.samples, 0);
  FlushStageTimings();
  EXPECT_EQ(log.samples, 1);
}

TEST(TimingTest, CopiesNamesAndPreservesSampleTimesUntilFlush) {
  TimingRecorder recorder(2);
  EXPECT_EQ(recorder.GetStats().reserved_capacity, 0);
  recorder.Reserve();
  EXPECT_GE(recorder.GetStats().reserved_capacity, 2);
  TimingLog log;
  std::string stage = "owned_stage";
  const SteadyClock::time_point sampled_at(std::chrono::nanoseconds(123));
  recorder.Record(stage.c_str(), 0.125, sampled_at);
  stage.assign("changed");
  recorder.Record("second_stage", 0.25);
  EXPECT_EQ(log.samples, 0);

  recorder.Flush();

  ASSERT_EQ(log.records.size(), 3);
  EXPECT_NE(log.records[0].find("stage=owned_stage seconds=0.125000000"),
            std::string::npos);
  EXPECT_NE(log.records[0].find("time_ns=123 sequence=1 update_id=0 kind=none"),
            std::string::npos);
  EXPECT_NE(log.records[2].find("capacity=2 recorded=2 dropped=0"),
            std::string::npos);
  EXPECT_EQ(recorder.GetStats().recorded, 0);
  EXPECT_GE(recorder.GetStats().reserved_capacity, 2);
  recorder.Flush();
  EXPECT_EQ(log.records.size(), 3);
  recorder.Record("next_batch", 0.5);
  recorder.Flush();
  EXPECT_NE(log.records[3].find("sequence=3 "), std::string::npos);
}

TEST(TimingTest, ReportsOverflowAndInvalidSamplesWithoutGrowingTheBuffer) {
  TimingRecorder recorder(1);
  TimingLog log;
  recorder.Record("kept", 0.1);
  recorder.Record("overflow", 0.2);
  recorder.Record(std::string(64, 'x').c_str(), 0.3);
  recorder.Record("invalid", std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(recorder.GetStats().recorded, 1);
  EXPECT_EQ(recorder.GetStats().dropped, 3);
  recorder.Flush();
  EXPECT_EQ(log.samples, 1);
  ASSERT_EQ(log.records.size(), 2);
  EXPECT_NE(log.records.back().find("capacity=1 recorded=1 dropped=3"),
            std::string::npos);

  TimingRecorder empty(0);
  empty.Record("no_capacity", 0.1);
  EXPECT_EQ(empty.GetStats().reserved_capacity, 0);
  empty.Flush();
  EXPECT_NE(log.records.back().find("capacity=0 recorded=0 dropped=1"),
            std::string::npos);
}

TEST(TimingTest, MultipleProducersKeepAllRecordsInSequence) {
  TimingRecorder recorder(128);
  recorder.Reserve();
  std::vector<std::thread> producers;
  for (int producer = 0; producer < 4; ++producer) {
    producers.emplace_back([&] {
      for (int i = 0; i < 32; ++i) recorder.Record("parallel", 0.001);
    });
  }
  for (auto& producer : producers) producer.join();
  EXPECT_EQ(recorder.GetStats().recorded, 128);
  EXPECT_EQ(recorder.GetStats().dropped, 0);
  TimingLog log;
  recorder.Flush();
  ASSERT_EQ(log.records.size(), 129);
  const std::regex sequence(" sequence=([0-9]+) ");
  for (std::size_t i = 0; i < 128; ++i) {
    std::smatch match;
    ASSERT_TRUE(std::regex_search(log.records[i], match, sequence));
    EXPECT_EQ(std::stoull(match[1]), i + 1);
  }
}

TEST(TimingTest, RejectsNamesThatCannotBeDecodedByTheLogProtocol) {
  TimingRecorder recorder(4);
  recorder.Record("bad-name", 0.1);
  recorder.Record("two words", 0.1);
  recorder.Record("", 0.1);
  recorder.Record(nullptr, 0.1);
  EXPECT_EQ(recorder.GetStats().recorded, 0);
  EXPECT_EQ(recorder.GetStats().dropped, 4);
}

std::uint64_t UpdateId(const std::string& record) {
  const auto start = record.find(" update_id=");
  EXPECT_NE(start, std::string::npos);
  return std::stoull(record.substr(start + 11));
}

TEST(TimingTest, NestedAndThrowingScopesRestoreThePreviousUpdate) {
  TimingRecorder recorder(8);
  recorder.Record("outside", 0.1);
  {
    TimingUpdateScope parent(true, true);
    recorder.Record("parent", 0.1);
    try {
      TimingUpdateScope nested(true, false);
      recorder.Record("nested", 0.1);
      throw std::runtime_error("restore the parent");
    } catch (const std::runtime_error&) {
    }
    recorder.Record("restored", 0.1);
    recorder.RecordIterations(3);
  }
  recorder.Record("after_scope", 0.1);
  TimingLog log;
  recorder.Flush();
  ASSERT_EQ(log.records.size(), 7);
  EXPECT_EQ(UpdateId(log.records[0]), 0);
  EXPECT_GT(UpdateId(log.records[1]), 0);
  EXPECT_GT(UpdateId(log.records[2]), UpdateId(log.records[1]));
  EXPECT_EQ(UpdateId(log.records[3]), UpdateId(log.records[1]));
  EXPECT_EQ(UpdateId(log.records[4]), UpdateId(log.records[1]));
  EXPECT_EQ(UpdateId(log.records[5]), 0);
  EXPECT_NE(log.records[1].find("kind=lio"), std::string::npos);
  EXPECT_NE(log.records[2].find("kind=vio"), std::string::npos);
  EXPECT_NE(log.records[4].find("lio_estimation iterations=3"),
            std::string::npos);
}

TEST(TimingTest, DisabledTimingAndEmptyFlushDoNotReserveOrLog) {
  TimingRecorder recorder(2);
  TimingLog log;
  recorder.Flush();
  EXPECT_EQ(recorder.GetStats().reserved_capacity, 0);
  const auto before = GetStageTimingStats();
  {
    TimingUpdateScope disabled(false, true);
    const auto start = StartTiming(false);
    EXPECT_EQ(start, SteadyClock::time_point{});
    LogStageTiming("disabled", start);
  }
  FlushStageTimings();
  const auto after = GetStageTimingStats();
  EXPECT_EQ(after.reserved_capacity, before.reserved_capacity);
  EXPECT_EQ(after.recorded, before.recorded);
  EXPECT_EQ(log.samples, 0);
}

}  // namespace
}  // namespace livo_atlas
