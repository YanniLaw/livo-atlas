#ifndef LIVO_ATLAS_IO_GAUSSIAN_MAP_WRITER_H_
#define LIVO_ATLAS_IO_GAUSSIAN_MAP_WRITER_H_

#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>

#include "livo_atlas/gaussian/gaussian_map.h"

namespace livo_atlas {

class GaussianMapCommitUncertainError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// One serial publisher per newly created run directory. This writes only the
// index; source assets are immutable and are never read, changed or pruned
// here. Compiled into the optional online_gaussian library, not the default io
// library.
void WriteGaussianMapIndex(const std::filesystem::path& output,
                           const GaussianMapSnapshot& snapshot);

struct GaussianFailureStatus {
  std::string session_id;
  std::string reason;
  std::uint64_t state_sequence = 0;
  std::uint64_t generation = 0;
  std::uint64_t pose_version = 0;
  std::uint64_t last_confirmed_map_sequence = 0;
  std::uint64_t last_confirmed_pose_version = 0;
};

// Atomically revoke preview readiness while retaining the confirmed map files.
void WriteGaussianFailureStatus(const std::filesystem::path& output,
                                const GaussianFailureStatus& status);

// Publication receipt fields are intentionally excluded from the report file.
void WriteGaussianFinalizationResult(const std::filesystem::path& output,
                                     const GaussianFinalizationResult& result);

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_IO_GAUSSIAN_MAP_WRITER_H_
