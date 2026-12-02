#ifndef LIVO_ATLAS_COMMON_TIC_TOC_H_
#define LIVO_ATLAS_COMMON_TIC_TOC_H_

#include <chrono>
#include <optional>
#include <ratio>

namespace livo_atlas {

class TicToc {
 public:
  explicit TicToc(bool enabled = true) noexcept {
    if (enabled) Tic();
  }

  void Tic() noexcept { started_at_ = Clock::now(); }

  // Returns elapsed milliseconds, or zero before a disabled timer is started.
  double Toc() const noexcept {
    if (!started_at_) return 0.0;
    const auto elapsed = Clock::now() - *started_at_;
    return std::chrono::duration<double, std::milli>(elapsed).count();
  }

 private:
  using Clock = std::chrono::steady_clock;
  std::optional<Clock::time_point> started_at_;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_COMMON_TIC_TOC_H_
