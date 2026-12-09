#include <gtest/gtest.h>

#ifdef LIVO_ATLAS_TEST_TSAN
#include <opencv2/core.hpp>
#endif

#include "livo_atlas/common/logging.h"

int main(int argc, char** argv) {
  livo_atlas::InitializeLogging(argv[0]);
  testing::InitGoogleTest(&argc, argv);
#ifdef LIVO_ATLAS_TEST_TSAN
  // Prebuilt OpenCV's TBB pool has no sanitizer synchronization annotations.
  // Keep project processing, worker and backend threads enabled.
  cv::setNumThreads(1);
#endif
  return RUN_ALL_TESTS();
}
