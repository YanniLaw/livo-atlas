#include "livo_atlas/app/livo_app.h"
#include "livo_atlas/common/logging.h"

int main(int argc, char** argv) {
  livo_atlas::InitializeLogging(argv[0]);
  return livo_atlas::app::RunLivo(argc, argv);
}
