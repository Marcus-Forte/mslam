#include "mslam/slam/PointCloudIO.hh"

#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/recorder/scan_player.hh"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <limits>
#include <ostream>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace mslam {
namespace {

enum class Encoding { Ascii, LittleEndian, BigEndian };
enum class ScalarType {
  Int8,
  UInt8,
  Int16,
  UInt16,
  Int32,
  UInt32,
  Float32,
  Float64
};

struct Property {
  std::string name;
  ScalarType type;
  bool is_list = false;
  ScalarType count_type = ScalarType::UInt8;
};

struct Element {
  std::string name;
  std::size_t count = 0;
  std::vector<Property> properties;
};

ScalarType parseScalarType(const std::string &name) {
  if (name == "char" || name == "int8") {
    return ScalarType::Int8;
  }
  if (name == "uchar" || name == "uint8") {
    return ScalarType::UInt8;
  }
  if (name == "short" || name == "int16") {
    return ScalarType::Int16;
  }
  if (name == "ushort" || name == "uint16") {
    return ScalarType::UInt16;
  }
  if (name == "int" || name == "int32") {
    return ScalarType::Int32;
  }
  if (name == "uint" || name == "uint32") {
    return ScalarType::UInt32;
  }
  if (name == "float" || name == "float32") {
    return ScalarType::Float32;
  }
  if (name == "double" || name == "float64") {
    return ScalarType::Float64;
  }
  throw std::runtime_error("Unsupported PLY property type: " + name);
}

std::size_t scalarSize(ScalarType type) {
  switch (type) {
  case ScalarType::Int8:
  case ScalarType::UInt8:
    return 1;
  case ScalarType::Int16:
  case ScalarType::UInt16:
    return 2;
  case ScalarType::Int32:
  case ScalarType::UInt32:
  case ScalarType::Float32:
    return 4;
  case ScalarType::Float64:
    return 8;
  }
  throw std::runtime_error("Invalid PLY property type");
}

double readBinaryScalar(std::istream &input, ScalarType type,
                        Encoding encoding) {
  std::array<unsigned char, 8> bytes{};
  const auto size = scalarSize(type);
  input.read(reinterpret_cast<char *>(bytes.data()),
             static_cast<std::streamsize>(size));
  if (!input) {
    throw std::runtime_error("Unexpected end of PLY data");
  }

  std::uint64_t bits = 0;
  for (std::size_t i = 0; i < size; ++i) {
    const auto byte_index =
        encoding == Encoding::LittleEndian ? i : size - i - 1;
    bits |= static_cast<std::uint64_t>(bytes[byte_index]) << (8 * i);
  }

  switch (type) {
  case ScalarType::Int8:
    return std::bit_cast<std::int8_t>(static_cast<std::uint8_t>(bits));
  case ScalarType::UInt8:
    return static_cast<std::uint8_t>(bits);
  case ScalarType::Int16:
    return std::bit_cast<std::int16_t>(static_cast<std::uint16_t>(bits));
  case ScalarType::UInt16:
    return static_cast<std::uint16_t>(bits);
  case ScalarType::Int32:
    return std::bit_cast<std::int32_t>(static_cast<std::uint32_t>(bits));
  case ScalarType::UInt32:
    return static_cast<std::uint32_t>(bits);
  case ScalarType::Float32:
    return std::bit_cast<float>(static_cast<std::uint32_t>(bits));
  case ScalarType::Float64:
    return std::bit_cast<double>(bits);
  }
  throw std::runtime_error("Invalid PLY property type");
}

double readAsciiScalar(std::istream &input) {
  std::string token;
  if (!(input >> token)) {
    throw std::runtime_error("Unexpected end of PLY data");
  }
  std::size_t parsed = 0;
  const double value = std::stod(token, &parsed);
  if (parsed != token.size()) {
    throw std::runtime_error("Invalid numeric value in PLY data: " + token);
  }
  return value;
}

double readScalar(std::istream &input, ScalarType type, Encoding encoding) {
  return encoding == Encoding::Ascii ? readAsciiScalar(input)
                                     : readBinaryScalar(input, type, encoding);
}

std::size_t readListCount(std::istream &input, ScalarType type,
                          Encoding encoding) {
  const double count = readScalar(input, type, encoding);
  if (!std::isfinite(count) || count < 0.0 ||
      count >= static_cast<double>(std::numeric_limits<std::size_t>::max()) ||
      count != static_cast<double>(static_cast<std::size_t>(count))) {
    throw std::runtime_error("Invalid list count in PLY data");
  }
  return static_cast<std::size_t>(count);
}

} // namespace

PointCloud readPlyPointCloud(const std::filesystem::path &path) {
  return readPlyPointCloudWithComments(path).cloud;
}

PlyPointCloudFile
readPlyPointCloudWithComments(const std::filesystem::path &path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    throw std::runtime_error("Failed to open PLY file: " + path.string());
  }

  std::string line;
  if (!std::getline(input, line)) {
    throw std::runtime_error("Invalid PLY file header: " + path.string());
  }
  if (!line.empty() && line.back() == '\r') {
    line.pop_back();
  }
  if (line != "ply") {
    throw std::runtime_error("Invalid PLY file header: " + path.string());
  }

  Encoding encoding = Encoding::Ascii;
  bool has_encoding = false;
  bool has_vertex = false;
  bool has_end_header = false;
  std::vector<Element> elements;
  Element *current_element = nullptr;
  std::vector<std::string> comments;

  while (std::getline(input, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    std::istringstream header_line(line);
    std::string keyword;
    header_line >> keyword;
    if (keyword == "format") {
      std::string format;
      std::string version;
      header_line >> format >> version;
      if (version != "1.0") {
        throw std::runtime_error("Unsupported PLY format version: " + version);
      }
      if (format == "ascii") {
        encoding = Encoding::Ascii;
      } else if (format == "binary_little_endian") {
        encoding = Encoding::LittleEndian;
      } else if (format == "binary_big_endian") {
        encoding = Encoding::BigEndian;
      } else {
        throw std::runtime_error("Unsupported PLY format: " + format);
      }
      has_encoding = true;
    } else if (keyword == "element") {
      Element element;
      header_line >> element.name >> element.count;
      if (!header_line) {
        throw std::runtime_error("Invalid PLY element declaration");
      }
      has_vertex = has_vertex || element.name == "vertex";
      elements.push_back(std::move(element));
      current_element = &elements.back();
    } else if (keyword == "property") {
      if (current_element == nullptr) {
        throw std::runtime_error("PLY property declared without an element");
      }
      std::string type_or_list;
      header_line >> type_or_list;
      Property property;
      if (type_or_list == "list") {
        std::string count_type;
        std::string value_type;
        header_line >> count_type >> value_type >> property.name;
        property.is_list = true;
        property.count_type = parseScalarType(count_type);
        property.type = parseScalarType(value_type);
      } else {
        header_line >> property.name;
        property.type = parseScalarType(type_or_list);
      }
      if (!header_line) {
        throw std::runtime_error("Invalid PLY property declaration");
      }
      current_element->properties.push_back(std::move(property));
    } else if (keyword == "comment") {
      // The text after "comment " as written, not re-split on blanks.
      comments.push_back(line.size() > 8 ? line.substr(8) : std::string());
    } else if (keyword == "end_header") {
      has_end_header = true;
      break;
    }
  }

  if (!has_encoding || !has_vertex || !has_end_header) {
    throw std::runtime_error(
        "PLY header is missing format, vertex element, or end_header");
  }

  const auto vertex = std::find_if(
      elements.begin(), elements.end(),
      [](const Element &element) { return element.name == "vertex"; });
  bool has_x = false;
  bool has_y = false;
  bool has_z = false;
  for (const auto &property : vertex->properties) {
    has_x = has_x || property.name == "x";
    has_y = has_y || property.name == "y";
    has_z = has_z || property.name == "z";
  }
  if (!has_x || !has_y || !has_z) {
    throw std::runtime_error("PLY vertex element must have x, y, and z");
  }
  PointCloud cloud;
  cloud.reserve(vertex->count);

  for (const auto &element : elements) {
    for (std::size_t row = 0; row < element.count; ++row) {
      Point point{};
      for (const auto &property : element.properties) {
        if (property.is_list) {
          const auto count =
              readListCount(input, property.count_type, encoding);
          for (std::size_t i = 0; i < count; ++i) {
            (void)readScalar(input, property.type, encoding);
          }
          continue;
        }
        const double value = readScalar(input, property.type, encoding);
        if (element.name == "vertex") {
          if (property.name == "x") {
            point.x = static_cast<float>(value);
          } else if (property.name == "y") {
            point.y = static_cast<float>(value);
          } else if (property.name == "z") {
            point.z = static_cast<float>(value);
          } else if (property.name == "intensity") {
            point.intensity = static_cast<float>(value);
          }
        }
      }
      if (element.name == "vertex") {
        cloud.push_back(point);
      }
    }
  }
  return {std::move(cloud), std::move(comments)};
}

PointCloud readPbscanPointCloud(const std::filesystem::path &path) {
  msensor::ScanPlayer player{path};
  PointCloud cloud;
  while (player.next()) {
    const auto &entry = player.getLastEntry();
    if (entry.entry_case() != sensors::RecordingEntry::kScan) {
      continue;
    }
    const auto scan = msensor::fromProtobuf(entry.scan());
    cloud.insert(cloud.end(), scan.points.begin(), scan.points.end());
  }
  return cloud;
}

PointCloud readPbscanFirstScans(const std::filesystem::path &path,
                                std::size_t num_scans, float min_distance) {
  PointCloud cloud;
  if (num_scans == 0) {
    return cloud;
  }
  msensor::ScanPlayer player{path};
  const bool range_test = min_distance >= 0.0F;
  const float min_distance_squared = min_distance * min_distance;
  std::size_t scans_read = 0;
  while (scans_read < num_scans && player.next()) {
    const auto &entry = player.getLastEntry();
    if (entry.entry_case() != sensors::RecordingEntry::kScan) {
      continue;
    }
    ++scans_read;
    const auto scan = msensor::fromProtobuf(entry.scan());
    for (const auto &point : scan.points) {
      if (point.x == 0.0F && point.y == 0.0F && point.z == 0.0F) {
        continue;
      }
      const float squared =
          point.x * point.x + point.y * point.y + point.z * point.z;
      if (!range_test || squared >= min_distance_squared) {
        cloud.push_back(point);
      }
    }
  }
  return cloud;
}

void replayRecording(
    const std::filesystem::path &path,
    const std::function<void(const msensor::IMUData &)> &on_imu,
    const std::function<void(Scan &&)> &on_scan) {
  msensor::ScanPlayer player{path};
  while (player.next()) {
    const auto &entry = player.getLastEntry();
    if (entry.entry_case() == sensors::RecordingEntry::kImu) {
      on_imu(msensor::fromProtobuf(entry.imu()));
    } else if (entry.entry_case() == sensors::RecordingEntry::kScan) {
      on_scan(msensor::fromProtobuf(entry.scan()));
    }
  }
}

PointCloud readPointCloud(const std::filesystem::path &path) {
  const auto extension = path.extension().string();
  if (extension == ".ply") {
    return readPlyPointCloud(path);
  }
  if (extension == ".pbscan") {
    return readPbscanPointCloud(path);
  }
  throw std::runtime_error("Unsupported point cloud file (expected .ply or "
                           ".pbscan): " +
                           path.string());
}

namespace {

static_assert(std::endian::native == std::endian::little,
              "the PLY writer dumps points as little-endian floats");
static_assert(sizeof(Point) == 4 * sizeof(float) &&
                  std::is_trivially_copyable_v<Point>,
              "Point must be four packed floats to be written as a PLY row");

constexpr std::string_view k_ply_format_line =
    "ply\nformat binary_little_endian 1.0\n";
constexpr std::string_view k_ply_properties =
    "\nproperty float x\nproperty float y\nproperty float z\n"
    "property float intensity\nend_header\n";

// The `comment` lines of a header, after the format line. A line end inside a
// comment would end it early and the rest would be read as a header line.
std::string plyCommentLines(std::span<const std::string> comments) {
  std::string lines;
  for (const auto &comment : comments) {
    if (comment.find_first_of("\r\n") != std::string::npos) {
      throw std::invalid_argument("a PLY comment must not contain a line end");
    }
    lines += "comment ";
    lines += comment;
    lines += '\n';
  }
  return lines;
}

std::string plyHeader(std::size_t num_points,
                      std::span<const std::string> comments) {
  return std::string(k_ply_format_line) + plyCommentLines(comments) +
         "element vertex " + std::to_string(num_points) +
         std::string(k_ply_properties);
}

} // namespace

std::uintmax_t plyFileSize(std::size_t num_points,
                           std::span<const std::string> comments) {
  return plyHeader(num_points, comments).size() +
         static_cast<std::uintmax_t>(num_points) * sizeof(Point);
}

std::uintmax_t writePlyPointCloud(std::ostream &out,
                                  std::span<const PointCloud> chunks,
                                  std::span<const std::string> comments) {
  std::size_t num_points = 0;
  for (const auto &chunk : chunks) {
    num_points += chunk.size();
  }
  const std::string header = plyHeader(num_points, comments);
  out.write(header.data(), static_cast<std::streamsize>(header.size()));
  for (const auto &chunk : chunks) {
    out.write(reinterpret_cast<const char *>(chunk.data()),
              static_cast<std::streamsize>(chunk.size() * sizeof(Point)));
  }
  out.flush();
  if (!out) {
    throw std::runtime_error("failed to write PLY point cloud");
  }
  return header.size() +
         static_cast<std::uintmax_t>(num_points) * sizeof(Point);
}

std::uintmax_t writePlyPointCloud(const std::filesystem::path &path,
                                  const PointCloud &cloud,
                                  std::span<const std::string> comments) {
  (void)plyCommentLines(comments); // refuse a bad comment before creating it
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  if (!out) {
    throw std::runtime_error("cannot open " + path.string() + " for writing");
  }
  return writePlyPointCloud(out, std::span<const PointCloud>(&cloud, 1),
                            comments);
}

namespace {

// The count field: the number, then blanks up to the fixed width.
std::string plyCountField(std::uint64_t count) {
  std::string field = std::to_string(count);
  field.resize(PlyPointCloudWriter::kCountWidth, ' ');
  return field;
}

// Refuses a bad comment before the file is created.
const std::filesystem::path &
pathOfCheckedComments(const std::filesystem::path &path,
                      std::span<const std::string> comments) {
  (void)plyCommentLines(comments);
  return path;
}

} // namespace

PlyPointCloudWriter::PlyPointCloudWriter(const std::filesystem::path &path,
                                         std::span<const std::string> comments)
    : path_(path), out_(pathOfCheckedComments(path, comments),
                        std::ios::binary | std::ios::trunc) {
  if (!out_) {
    throw std::runtime_error("cannot open " + path.string() + " for writing");
  }
  const std::string prefix = std::string(k_ply_format_line) +
                             plyCommentLines(comments) + "element vertex ";
  count_offset_ = prefix.size();
  header_size_ = prefix.size() + kCountWidth + k_ply_properties.size();
  out_ << prefix << plyCountField(0) << k_ply_properties;
  if (!out_) {
    throw std::runtime_error("failed to write PLY header to " + path.string());
  }
}

void PlyPointCloudWriter::write(std::span<const Point> points) {
  if (finished_) {
    throw std::runtime_error("PLY writer already finished: " + path_.string());
  }
  if (points.size() > kMaxPoints - count_) {
    throw std::runtime_error("PLY point count would exceed the " +
                             std::to_string(kMaxPoints) +
                             " its header field holds: " + path_.string());
  }
  out_.write(reinterpret_cast<const char *>(points.data()),
             static_cast<std::streamsize>(points.size() * sizeof(Point)));
  if (!out_) {
    throw std::runtime_error("failed to write PLY points to " + path_.string());
  }
  count_ += points.size();
}

std::uintmax_t PlyPointCloudWriter::finish() {
  if (finished_) {
    throw std::runtime_error("PLY writer already finished: " + path_.string());
  }
  finished_ = true;
  out_.seekp(static_cast<std::streamoff>(count_offset_));
  out_ << plyCountField(count_);
  out_.close();
  if (!out_) {
    throw std::runtime_error("failed to finish PLY file " + path_.string());
  }
  return header_size_ + static_cast<std::uintmax_t>(count_) * sizeof(Point);
}

} // namespace mslam
