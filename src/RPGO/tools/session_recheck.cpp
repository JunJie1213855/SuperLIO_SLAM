#include "OfflineSession.hpp"
#include <iostream>
#include <stdexcept>

namespace {
void requireOption(bool ok, const std::string &message) {
  if (!ok) throw std::invalid_argument(message);
}
}

int main(int argc, char **argv) {
  try {
    std::map<std::string, std::string> args;
    bool save_map = false, incremental = false;
    for (int i = 1; i < argc; ++i) {
      std::string k = argv[i];
      if (k == "--capabilities") {
        std::cout << rpgo::offlineCapabilities() << std::endl;
        return 0;
      }
      if (k == "--help") {
        std::cout
            << "rpgo_session_recheck --session DIR --output NEW_DIR --config-root RPGO/config "
               "[--query-begin ID --query-end ID | --query-ids FILE] [--descriptor solid|sc] "
               "[--coarse-registration-method none|kiss_matcher] "
               "[--save-map] [--map-voxel M] [--incremental-output]\n"
               "Reuses saved descriptors, raw odometry "
               "and existing graph loops. Writes a reusable Session; --save-map also exports a "
               "global PCD. Input Session is read-only. Ranges are inclusive. "
               "--incremental-output stages updated files for the GUI and omits session data.\n";
        return 0;
      }
      if (k == "--save-map") {
        save_map = true;
        continue;
      }
      if (k == "--incremental-output") {
        incremental = true;
        continue;
      }
      requireOption(k == "--session" || k == "--output" || k == "--config-root" || k == "--query-begin" ||
                  k == "--query-end" || k == "--descriptor" ||
                  k == "--map-voxel" || k == "--query-ids" || k == "--coarse-registration-method",
              "Unknown option: " + k);
      requireOption(i + 1 < argc, "Missing value for " + k);
      requireOption(!args.count(k), "Duplicate option: " + k);
      args[k] = argv[++i];
    }
    requireOption(args.count("--session") && args.count("--output") && args.count("--config-root"),
            "Required: --session, --output, --config-root (see --help)");
    rpgo::OfflineSession backend;
    backend.run(args, save_map, incremental, [](const std::string &line) {
      std::cout << line << '\n' << std::flush;
    });
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "ERROR: " << e.what() << std::endl;
    return 1;
  }
}
