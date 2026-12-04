// Converts a msensor .pbscan recording into chunks for streaming
// (ChunkFormat.hh), with a manifest. Native only: it links the protobuf reader.
// Writes chunk_NNNN.mslc files and manifest.json into the output directory;
// wasm/precompress.sh then adds the .gz and .br copies and their sizes.
//
//   pbscan_to_chunks recording.pbscan out_dir [chunk_seconds [point_unit_um]]
//
// point_unit_um (default 2000, 2 mm) is the quantization step: int16
// covers 32.767 steps in each direction (65.5 m at 2 mm, 131 m at 4 mm). Points
// beyond it become misses and are counted.

#include "ChunkFormat.hh"

#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/recorder/scan_player.hh"

#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

struct ChunkSummary {
  std::string file;
  std::uint64_t bytes = 0;
  std::uint64_t first_ns = 0;
  std::uint64_t last_ns = 0;
  std::uint64_t scans = 0;
  std::uint64_t imus = 0;
};

void writeFile(const fs::path &file, const std::vector<std::uint8_t> &bytes) {
  std::ofstream out(file, std::ios::binary | std::ios::trunc);
  out.write(reinterpret_cast<const char *>(bytes.data()),
            static_cast<std::streamsize>(bytes.size()));
  if (!out) {
    throw std::runtime_error("cannot write " + file.string());
  }
}

} // namespace

int main(int argc, char **argv) {
  if (argc < 3 || argc > 5) {
    std::fprintf(
        stderr,
        "usage: %s recording.pbscan out_dir [chunk_seconds [point_unit_um]]\n",
        argv[0]);
    return 1;
  }
  const double chunk_seconds = argc >= 4 ? std::stod(argv[3]) : 5.0;
  const auto point_unit_um = static_cast<std::uint32_t>(
      argc == 5 ? std::stoul(argv[4]) : mslam::chunk::kDefaultPointUnitUm);
  const auto chunk_span_ns = static_cast<std::uint64_t>(chunk_seconds * 1e9);
  const fs::path out_dir(argv[2]);

  try {
    fs::create_directories(out_dir);
    msensor::ScanPlayer player{fs::path(argv[1])};

    mslam::chunk::QuantStats quant;
    std::vector<ChunkSummary> chunks;
    std::vector<std::uint8_t> bytes;
    std::uint64_t start_ns = 0;
    std::uint64_t chunk_start_ns = 0;
    std::uint64_t total_scans = 0;
    std::uint64_t total_imus = 0;
    std::uint64_t last_ns = 0;
    ChunkSummary current;
    bool open = false;
    bool first_record = true;

    const auto closeChunk = [&]() {
      if (!open) {
        return;
      }
      current.bytes = bytes.size();
      writeFile(out_dir / current.file, bytes);
      chunks.push_back(current);
      open = false;
    };
    const auto openChunk = [&](std::uint64_t timestamp) {
      bytes.clear();
      mslam::chunk::appendChunkHeader(bytes, point_unit_um);
      current = ChunkSummary{};
      char name[32];
      std::snprintf(name, sizeof name, "chunk_%04zu.mslc", chunks.size());
      current.file = name;
      current.first_ns = timestamp;
      chunk_start_ns = timestamp;
      open = true;
    };

    while (player.next()) {
      const auto &entry = player.getLastEntry();
      const bool is_imu = entry.entry_case() == sensors::RecordingEntry::kImu;
      const bool is_scan = entry.entry_case() == sensors::RecordingEntry::kScan;
      if (!is_imu && !is_scan) {
        continue;
      }
      std::uint64_t timestamp = 0;
      msensor::IMUData imu{};
      msensor::Scan3DI scan;
      if (is_imu) {
        imu = msensor::fromProtobuf(entry.imu());
        timestamp = imu.header.timestamp;
      } else {
        scan = msensor::fromProtobuf(entry.scan());
        timestamp = scan.header.timestamp;
      }
      if (first_record) {
        start_ns = timestamp;
        first_record = false;
      }
      if (!open || timestamp >= chunk_start_ns + chunk_span_ns) {
        closeChunk();
        openChunk(timestamp);
      }
      if (is_imu) {
        mslam::chunk::appendImu(bytes, imu);
        ++current.imus;
        ++total_imus;
      } else {
        mslam::chunk::appendQuantizedScan(bytes, scan, point_unit_um, quant);
        ++current.scans;
        ++total_scans;
      }
      current.last_ns = timestamp;
      last_ns = timestamp;
    }
    closeChunk();

    // The manifest times are relative to the first record: absolute nanoseconds
    // do not fit a JavaScript number. Written by hand (the values are numbers
    // and fixed strings only).
    const auto rel_s = [&](std::uint64_t t) {
      return static_cast<double>(t - start_ns) * 1e-9;
    };
    std::uint64_t raw_bytes = 0;
    for (const auto &c : chunks) {
      raw_bytes += c.bytes;
    }
    std::ofstream manifest(out_dir / "manifest.json", std::ios::trunc);
    manifest << std::setprecision(12);
    manifest << "{\n  \"format\": \"mslam-chunks\",\n  \"version\": 1,\n"
             << "  \"name\": \"" << fs::path(argv[1]).stem().string() << "\",\n"
             << "  \"point_unit_um\": " << point_unit_um << ",\n"
             << "  \"chunk_seconds\": " << chunk_seconds << ",\n"
             << "  \"duration_s\": " << rel_s(last_ns) << ",\n"
             << "  \"scans\": " << total_scans << ",\n"
             << "  \"imus\": " << total_imus << ",\n"
             << "  \"points\": " << quant.points << ",\n"
             << "  \"points_clamped\": " << quant.clamped << ",\n"
             << "  \"intensity_changed\": " << quant.intensity_changed << ",\n"
             << "  \"max_quant_error_m\": " << quant.max_error_m << ",\n"
             << "  \"raw_bytes\": " << raw_bytes << ",\n"
             << "  \"chunks\": [\n";
    for (std::size_t i = 0; i < chunks.size(); ++i) {
      const auto &c = chunks[i];
      manifest << "    {\"file\": \"" << c.file << "\", \"bytes\": " << c.bytes
               << ", \"first_s\": " << rel_s(c.first_ns)
               << ", \"last_s\": " << rel_s(c.last_ns)
               << ", \"scans\": " << c.scans << ", \"imus\": " << c.imus << "}"
               << (i + 1 < chunks.size() ? "," : "") << "\n";
    }
    manifest << "  ]\n}\n";
    if (!manifest) {
      throw std::runtime_error("cannot write the manifest");
    }
    std::printf("%s: %zu chunks, %llu scans, %llu imu samples, %llu points "
                "(clamped %llu, intensity changed %llu, max error %.4f mm)\n",
                out_dir.string().c_str(), chunks.size(),
                static_cast<unsigned long long>(total_scans),
                static_cast<unsigned long long>(total_imus),
                static_cast<unsigned long long>(quant.points),
                static_cast<unsigned long long>(quant.clamped),
                static_cast<unsigned long long>(quant.intensity_changed),
                quant.max_error_m * 1000.0);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
  return 0;
}
