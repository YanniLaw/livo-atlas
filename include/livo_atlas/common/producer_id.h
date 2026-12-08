#ifndef LIVO_ATLAS_COMMON_PRODUCER_ID_H_
#define LIVO_ATLAS_COMMON_PRODUCER_ID_H_

#include <cstdint>
#include <random>
#include <string>

namespace livo_atlas {

inline std::string ProducerId() {
  std::random_device random;
  std::string id;
  id.reserve(32);
  constexpr char kHex[] = "0123456789abcdef";
  for (int i = 0; i < 4; ++i) {
    const std::uint32_t value = random();
    for (int shift = 28; shift >= 0; shift -= 4) {
      id.push_back(kHex[(value >> shift) & 15]);
    }
  }
  return id;
}

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_COMMON_PRODUCER_ID_H_
