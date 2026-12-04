// Converts a msensor .pbscan recording to the flat format of FlatRecording.hh,
// so that the WebAssembly replay (wasm/replay.cc) needs no protobuf. Native
// only: it links the protobuf reader.
//
//   pbscan_to_flat recording.pbscan out.flat

#include "FlatRecording.hh"

#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/recorder/scan_player.hh"

#include <cstdio>
#include <exception>
#include <filesystem>
#include <vector>

int main(int argc, char **argv) {
  if (argc != 3) {
    std::fprintf(stderr, "usage: %s recording.pbscan out.flat\n", argv[0]);
    return 1;
  }
  std::FILE *out = std::fopen(argv[2], "wb");
  if (out == nullptr) {
    std::fprintf(stderr, "error: cannot open %s for writing\n", argv[2]);
    return 1;
  }

  std::size_t imus = 0;
  std::size_t scans = 0;
  std::size_t points = 0;
  try {
    msensor::ScanPlayer player{std::filesystem::path(argv[1])};
    std::vector<std::uint8_t> record;
    mslam::flat::appendHeader(record);
    if (std::fwrite(record.data(), 1, record.size(), out) != record.size()) {
      throw std::runtime_error("write failed");
    }
    while (player.next()) {
      const auto &entry = player.getLastEntry();
      record.clear();
      if (entry.entry_case() == sensors::RecordingEntry::kImu) {
        mslam::flat::appendImu(record, msensor::fromProtobuf(entry.imu()));
        ++imus;
      } else if (entry.entry_case() == sensors::RecordingEntry::kScan) {
        const auto scan = msensor::fromProtobuf(entry.scan());
        mslam::flat::appendScan(record, scan);
        ++scans;
        points += scan.points.size();
      } else {
        continue;
      }
      if (std::fwrite(record.data(), 1, record.size(), out) != record.size()) {
        throw std::runtime_error("write failed");
      }
    }
    if (std::fclose(out) != 0) {
      throw std::runtime_error("close failed");
    }
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    std::fclose(out);
    return 1;
  }
  std::printf("%s: %zu imu samples, %zu scans, %zu points\n", argv[2], imus,
              scans, points);
  return 0;
}
