#include "mslam/slam/PlyIO.hh"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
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

struct Header {
  Encoding encoding = Encoding::Ascii;
  std::vector<Element> elements;
  std::vector<std::string> comments;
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

// The next header line, without the '\r' of a CRLF file.
bool readHeaderLine(std::istream &input, std::string &line) {
  if (!std::getline(input, line)) {
    return false;
  }
  if (!line.empty() && line.back() == '\r') {
    line.pop_back();
  }
  return true;
}

// The rest of a `format` line.
Encoding parseFormat(std::istream &line) {
  std::string format;
  std::string version;
  line >> format >> version;
  if (version != "1.0") {
    throw std::runtime_error("Unsupported PLY format version: " + version);
  }
  if (format == "ascii") {
    return Encoding::Ascii;
  }
  if (format == "binary_little_endian") {
    return Encoding::LittleEndian;
  }
  if (format == "binary_big_endian") {
    return Encoding::BigEndian;
  }
  throw std::runtime_error("Unsupported PLY format: " + format);
}

// The rest of an `element` line.
Element parseElement(std::istream &line) {
  Element element;
  line >> element.name >> element.count;
  if (!line) {
    throw std::runtime_error("Invalid PLY element declaration");
  }
  return element;
}

// The rest of a `property` line.
Property parseProperty(std::istream &line) {
  std::string type_or_list;
  line >> type_or_list;
  Property property;
  if (type_or_list == "list") {
    std::string count_type;
    std::string value_type;
    line >> count_type >> value_type >> property.name;
    property.is_list = true;
    property.count_type = parseScalarType(count_type);
    property.type = parseScalarType(value_type);
  } else {
    line >> property.name;
    property.type = parseScalarType(type_or_list);
  }
  if (!line) {
    throw std::runtime_error("Invalid PLY property declaration");
  }
  return property;
}

// The header up to and including `end_header`; unknown keywords are skipped.
Header readHeader(std::istream &input, const std::filesystem::path &path) {
  std::string line;
  if (!readHeaderLine(input, line) || line != "ply") {
    throw std::runtime_error("Invalid PLY file header: " + path.string());
  }

  Header header;
  bool has_encoding = false;
  bool has_vertex = false;
  bool has_end_header = false;
  while (readHeaderLine(input, line)) {
    std::istringstream fields(line);
    std::string keyword;
    fields >> keyword;
    if (keyword == "format") {
      header.encoding = parseFormat(fields);
      has_encoding = true;
    } else if (keyword == "element") {
      header.elements.push_back(parseElement(fields));
      has_vertex = has_vertex || header.elements.back().name == "vertex";
    } else if (keyword == "property") {
      if (header.elements.empty()) {
        throw std::runtime_error("PLY property declared without an element");
      }
      header.elements.back().properties.push_back(parseProperty(fields));
    } else if (keyword == "comment") {
      // The text after "comment " as written, not re-split on blanks.
      header.comments.push_back(line.size() > 8 ? line.substr(8)
                                                : std::string());
    } else if (keyword == "end_header") {
      has_end_header = true;
      break;
    }
  }

  if (!has_encoding || !has_vertex || !has_end_header) {
    throw std::runtime_error(
        "PLY header is missing format, vertex element, or end_header");
  }
  return header;
}

// The first `vertex` element (readHeader() saw one), with x, y and z.
const Element &vertexElement(const Header &header) {
  const auto vertex = std::find_if(
      header.elements.begin(), header.elements.end(),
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
  return *vertex;
}

void setCoordinate(Point &point, const std::string &name, double value) {
  if (name == "x") {
    point.x = static_cast<float>(value);
  } else if (name == "y") {
    point.y = static_cast<float>(value);
  } else if (name == "z") {
    point.z = static_cast<float>(value);
  } else if (name == "intensity") {
    point.intensity = static_cast<float>(value);
  }
}

void setNormal(Eigen::Vector3f &normal, const std::string &name, double value) {
  if (name == "nx") {
    normal.x() = static_cast<float>(value);
  } else if (name == "ny") {
    normal.y() = static_cast<float>(value);
  } else if (name == "nz") {
    normal.z() = static_cast<float>(value);
  }
}

bool hasNormals(const Element &vertex) {
  const auto has = [&vertex](std::string_view name) {
    return std::any_of(vertex.properties.begin(), vertex.properties.end(),
                       [name](const Property &property) {
                         return !property.is_list && property.name == name;
                       });
  };
  return has("nx") && has("ny") && has("nz");
}

struct Vertex {
  Point point{};
  Eigen::Vector3f normal = Eigen::Vector3f::Zero();
};

// One row of @p element; the vertex is filled from a vertex row only.
Vertex readRow(std::istream &input, const Element &element, Encoding encoding) {
  const bool is_vertex = element.name == "vertex";
  Vertex vertex;
  for (const auto &property : element.properties) {
    if (property.is_list) {
      const auto count = readListCount(input, property.count_type, encoding);
      for (std::size_t i = 0; i < count; ++i) {
        (void)readScalar(input, property.type, encoding);
      }
      continue;
    }
    const double value = readScalar(input, property.type, encoding);
    if (is_vertex) {
      setCoordinate(vertex.point, property.name, value);
      setNormal(vertex.normal, property.name, value);
    }
  }
  return vertex;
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
  Header header = readHeader(input, path);

  PointCloud cloud;
  std::vector<Eigen::Vector3f> normals;
  const Element &vertices = vertexElement(header);
  cloud.reserve(vertices.count);
  const bool with_normals = hasNormals(vertices);
  for (const auto &element : header.elements) {
    for (std::size_t row = 0; row < element.count; ++row) {
      const Vertex vertex = readRow(input, element, header.encoding);
      if (element.name == "vertex") {
        cloud.push_back(vertex.point);
        if (with_normals) {
          normals.push_back(vertex.normal);
        }
      }
    }
  }
  return {std::move(cloud), std::move(header.comments), std::move(normals)};
}

namespace {

static_assert(std::endian::native == std::endian::little,
              "the PLY writer dumps points as little-endian floats");
static_assert(sizeof(Point) == 4 * sizeof(float) &&
                  std::is_trivially_copyable_v<Point>,
              "Point must be four packed floats to be written as a PLY row");

constexpr std::string_view k_ply_format_line =
    "ply\nformat binary_little_endian 1.0\n";
constexpr std::string_view k_ply_point_properties =
    "\nproperty float x\nproperty float y\nproperty float z\n"
    "property float intensity\n";
constexpr std::string_view k_ply_normal_properties =
    "property float nx\nproperty float ny\nproperty float nz\n";
constexpr std::string_view k_ply_color_properties =
    "property uchar red\nproperty uchar green\nproperty uchar blue\n";
constexpr std::string_view k_ply_end_header = "end_header\n";

static_assert(sizeof(Rgb) == 3 && std::is_trivially_copyable_v<Rgb>,
              "Rgb must be three packed bytes to be written in a PLY row");
constexpr std::size_t k_colored_row_size = sizeof(Point) + sizeof(Rgb);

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

// The lines after the element line.
std::string plyProperties(std::string_view after_the_point) {
  std::string properties(k_ply_point_properties);
  properties += after_the_point;
  properties += k_ply_end_header;
  return properties;
}

std::string plyHeader(std::size_t num_points,
                      std::span<const std::string> comments,
                      bool with_normals = false) {
  return std::string(k_ply_format_line) + plyCommentLines(comments) +
         "element vertex " + std::to_string(num_points) +
         plyProperties(with_normals ? k_ply_normal_properties
                                    : std::string_view());
}

// The binary PLY of @p chunks, in order, with @p normals if there are any.
std::uintmax_t writePly(std::ostream &out,
                        std::span<const std::span<const Point>> chunks,
                        std::span<const std::string> comments,
                        std::span<const Eigen::Vector3f> normals = {}) {
  std::size_t num_points = 0;
  for (const auto &chunk : chunks) {
    num_points += chunk.size();
  }
  if (!normals.empty() && normals.size() != num_points) {
    throw std::invalid_argument("a PLY takes one normal per point, or none");
  }
  const std::string header = plyHeader(num_points, comments, !normals.empty());
  out.write(header.data(), static_cast<std::streamsize>(header.size()));
  std::size_t row_size = sizeof(Point);
  if (normals.empty()) {
    for (const auto &chunk : chunks) {
      out.write(reinterpret_cast<const char *>(chunk.data()),
                static_cast<std::streamsize>(chunk.size() * sizeof(Point)));
    }
  } else {
    auto normal = normals.begin();
    for (const auto &chunk : chunks) {
      for (const Point &point : chunk) {
        const std::array<float, 7> row{
            point.x,     point.y,     point.z,    point.intensity,
            normal->x(), normal->y(), normal->z()};
        out.write(reinterpret_cast<const char *>(row.data()), sizeof(row));
        ++normal;
      }
    }
    row_size = sizeof(std::array<float, 7>);
  }
  out.flush();
  if (!out) {
    throw std::runtime_error("failed to write PLY point cloud");
  }
  return header.size() + static_cast<std::uintmax_t>(num_points) * row_size;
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
  const std::vector<std::span<const Point>> views(chunks.begin(), chunks.end());
  return writePly(out, views, comments);
}

std::uintmax_t
writePlyPointCloud(std::ostream &out,
                   std::span<const std::shared_ptr<const PointCloud>> chunks,
                   std::span<const std::string> comments,
                   std::span<const Eigen::Vector3f> normals) {
  std::vector<std::span<const Point>> views;
  views.reserve(chunks.size());
  for (const auto &chunk : chunks) {
    if (chunk) {
      views.emplace_back(*chunk);
    }
  }
  return writePly(out, views, comments, normals);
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
                                         std::span<const std::string> comments,
                                         PlyColors colors)
    : path_(path), colors_(colors), out_(pathOfCheckedComments(path, comments),
                                         std::ios::binary | std::ios::trunc) {
  if (!out_) {
    throw std::runtime_error("cannot open " + path.string() + " for writing");
  }
  const std::string prefix = std::string(k_ply_format_line) +
                             plyCommentLines(comments) + "element vertex ";
  count_offset_ = prefix.size();
  const std::string properties =
      plyProperties(colors == PlyColors::PerPoint ? k_ply_color_properties
                                                  : std::string_view());
  header_size_ = prefix.size() + kCountWidth + properties.size();
  out_ << prefix << plyCountField(0) << properties;
  if (!out_) {
    throw std::runtime_error("failed to write PLY header to " + path.string());
  }
}

void PlyPointCloudWriter::write(std::span<const Point> points,
                                std::span<const Rgb> colors) {
  if (finished_) {
    throw std::runtime_error("PLY writer already finished: " + path_.string());
  }
  if (points.size() > kMaxPoints - count_) {
    throw std::runtime_error("PLY point count would exceed the " +
                             std::to_string(kMaxPoints) +
                             " its header field holds: " + path_.string());
  }
  if (colors.size() != (colors_ == PlyColors::PerPoint ? points.size() : 0)) {
    throw std::invalid_argument(
        "a coloured PLY takes one colour per point, another one none");
  }
  if (colors_ == PlyColors::None) {
    out_.write(reinterpret_cast<const char *>(points.data()),
               static_cast<std::streamsize>(points.size() * sizeof(Point)));
  } else {
    rows_.resize(points.size() * k_colored_row_size);
    char *row = rows_.data();
    for (std::size_t i = 0; i < points.size(); ++i) {
      std::memcpy(row, &points[i], sizeof(Point));
      std::memcpy(row + sizeof(Point), &colors[i], sizeof(Rgb));
      row += k_colored_row_size;
    }
    out_.write(rows_.data(), static_cast<std::streamsize>(rows_.size()));
  }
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
  return header_size_ +
         static_cast<std::uintmax_t>(count_) *
             (colors_ == PlyColors::None ? sizeof(Point) : k_colored_row_size);
}

} // namespace mslam
