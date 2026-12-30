#include "mslam/slam/Trajectory.hh"

#include "mslam/slam/Transform.hh"
#include "mslam/slam/TumTrajectory.hh"
#include "mslam/utils/CommandLine.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace mslam {

namespace {

constexpr std::string_view k_byte_order_mark = "\xEF\xBB\xBF"; // UTF-8

std::string_view trim(std::string_view text) {
  const auto is_space = [](char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
  };
  while (!text.empty() && is_space(text.front())) {
    text.remove_prefix(1);
  }
  while (!text.empty() && is_space(text.back())) {
    text.remove_suffix(1);
  }
  return text;
}

// Takes the first line off @p text and returns it trimmed.
std::string_view takeLine(std::string_view &text) {
  const auto end = text.find('\n');
  const auto line = trim(text.substr(0, end));
  text.remove_prefix(end == std::string_view::npos ? text.size() : end + 1);
  return line;
}

std::vector<std::string_view> splitFields(std::string_view line) {
  std::vector<std::string_view> fields;
  std::size_t start = 0;
  while (true) {
    const auto comma = line.find(',', start);
    if (comma == std::string_view::npos) {
      fields.push_back(trim(line.substr(start)));
      return fields;
    }
    fields.push_back(trim(line.substr(start, comma - start)));
    start = comma + 1;
  }
}

[[noreturn]] void fail(const std::string &source, std::size_t line,
                       const std::string &message) {
  throw std::runtime_error(source + ":" + std::to_string(line) + ": " +
                           message);
}

constexpr std::array k_columns = {"timestamp_ns", "x",     "y",  "z",
                                  "roll",         "pitch", "yaw"};
constexpr std::size_t k_num_columns = k_columns.size();

// Where the required columns are in a CSV.
struct CsvColumns {
  std::array<std::size_t, k_num_columns> position; ///< field of each column
  std::size_t min_fields = 0; ///< fields a row needs to have them all
};

CsvColumns findColumns(std::string_view header_line,
                       const std::string &source) {
  if (header_line.starts_with(k_byte_order_mark)) {
    header_line.remove_prefix(k_byte_order_mark.size());
  }

  constexpr auto k_missing = std::numeric_limits<std::size_t>::max();
  CsvColumns columns;
  columns.position.fill(k_missing);
  const auto header = splitFields(header_line);
  for (std::size_t i = 0; i < header.size(); ++i) {
    for (std::size_t c = 0; c < k_num_columns; ++c) {
      if (header[i] == k_columns[c]) {
        if (columns.position[c] != k_missing) {
          fail(source, 1,
               std::string("column '") + k_columns[c] +
                   "' appears twice in the header");
        }
        columns.position[c] = i;
      }
    }
  }
  for (std::size_t c = 0; c < k_num_columns; ++c) {
    if (columns.position[c] == k_missing) {
      fail(source, 1,
           std::string("header has no column '") + k_columns[c] + "'");
    }
    columns.min_fields = std::max(columns.min_fields, columns.position[c] + 1);
  }
  return columns;
}

// One data line of the CSV; @p source and @p line_number name it in errors.
TrajectoryRow parseCsvRow(std::string_view line, const CsvColumns &columns,
                          const std::string &source, std::size_t line_number) {
  const auto fields = splitFields(line);
  if (fields.size() < columns.min_fields) {
    fail(source, line_number,
         "expected at least " + std::to_string(columns.min_fields) +
             " fields, found " + std::to_string(fields.size()));
  }

  TrajectoryRow row;
  const auto stamp_field = fields[columns.position[0]];
  const auto stamp = cli::parseNumber<std::uint64_t>(stamp_field);
  if (!stamp) {
    fail(source, line_number,
         "malformed timestamp_ns '" + std::string(stamp_field) + "'");
  }
  row.timestamp_ns = *stamp;
  double *const values[] = {&row.x,    &row.y,     &row.z,
                            &row.roll, &row.pitch, &row.yaw};
  for (std::size_t c = 1; c < k_num_columns; ++c) {
    const auto field = fields[columns.position[c]];
    const auto value = cli::parseNumber<double>(field);
    if (!value || !std::isfinite(*value)) {
      fail(source, line_number,
           std::string("malformed ") + k_columns[c] + " '" +
               std::string(field) + "'");
    }
    *values[c - 1] = *value;
  }
  return row;
}

// The first line of the input that is not blank, without a byte order mark.
std::string_view firstContentLine(std::string_view text) {
  if (text.starts_with(k_byte_order_mark)) {
    text.remove_prefix(k_byte_order_mark.size());
  }
  while (!text.empty()) {
    const auto line = takeLine(text);
    if (!line.empty()) {
      return line;
    }
  }
  return {};
}

// The mode named after `# deskew = ` in the `#` lines of a TUM file.
std::optional<DeskewMode> tumDeskewMode(std::string_view text) {
  constexpr std::string_view k_key = "deskew =";
  while (!text.empty()) {
    auto line = takeLine(text);
    if (!line.starts_with('#')) {
      continue;
    }
    line = trim(line.substr(1));
    if (line.starts_with(k_key)) {
      line = trim(line.substr(k_key.size()));
      const auto token_end = line.find_first_of(": \t");
      return parseDeskewMode(line.substr(0, token_end));
    }
  }
  return std::nullopt;
}

Trajectory fromTum(const std::string &text, const std::string &source) {
  std::istringstream tum(text);
  Trajectory trajectory;
  trajectory.setStamp(TrajectoryStamp::ScanEnd);
  trajectory.setDeskewMode(tumDeskewMode(text));
  for (const StampedPose &pose : readTumTrajectory(tum, source)) {
    if (pose.stamp_ns < 0) {
      throw std::runtime_error(source + ": negative timestamp");
    }
    TrajectoryRow row;
    row.timestamp_ns = static_cast<std::uint64_t>(pose.stamp_ns);
    row.x = pose.pose.translation().x();
    row.y = pose.pose.translation().y();
    row.z = pose.pose.translation().z();
    row.rotation = Eigen::Matrix3d(pose.pose.linear());
    trajectory.add(row); // readTumTrajectory() guarantees increasing stamps
  }
  return trajectory;
}

std::ifstream openTrajectory(const std::filesystem::path &path) {
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open trajectory " + path.string());
  }
  return file;
}

} // namespace

Eigen::Affine3d TrajectoryRow::pose() const {
  if (!rotation.has_value()) {
    return toAffine(x, y, z, roll, pitch, yaw);
  }
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  pose.linear() = *rotation;
  pose.translation() = Eigen::Vector3d(x, y, z);
  return pose;
}

bool Trajectory::add(const TrajectoryRow &row) {
  if (!index_.try_emplace(row.timestamp_ns, rows_.size()).second) {
    return false;
  }
  rows_.push_back(row);
  return true;
}

std::optional<std::size_t> Trajectory::find(std::uint64_t timestamp_ns) const {
  const auto it = index_.find(timestamp_ns);
  if (it == index_.end()) {
    return std::nullopt;
  }
  return it->second;
}

std::optional<std::size_t>
Trajectory::findNearest(std::uint64_t timestamp_ns, std::uint64_t max_diff_ns,
                        std::span<const char> used) const {
  const auto is_free = [&used](std::size_t index) {
    return index >= used.size() || used[index] == 0;
  };
  std::optional<std::size_t> below;
  std::optional<std::size_t> above;
  std::uint64_t below_diff = 0;
  std::uint64_t above_diff = 0;

  const auto first_not_below = index_.lower_bound(timestamp_ns);
  for (auto it = first_not_below;
       it != index_.end() && it->first - timestamp_ns <= max_diff_ns; ++it) {
    if (is_free(it->second)) {
      above = it->second;
      above_diff = it->first - timestamp_ns;
      break;
    }
  }
  for (auto it = first_not_below;
       it != index_.begin() &&
       timestamp_ns - std::prev(it)->first <= max_diff_ns;
       --it) {
    const auto &entry = *std::prev(it);
    if (is_free(entry.second)) {
      below = entry.second;
      below_diff = timestamp_ns - entry.first;
      break;
    }
  }
  if (below && above) {
    return below_diff <= above_diff ? below : above;
  }
  return below ? below : above;
}

std::optional<Eigen::Affine3d>
Trajectory::poseAt(std::uint64_t timestamp_ns, std::uint64_t max_gap_ns) const {
  const auto above = index_.lower_bound(timestamp_ns);
  if (above == index_.end()) {
    return std::nullopt;
  }
  const Eigen::Affine3d last = rows_[above->second].pose();
  if (above->first == timestamp_ns) {
    return last;
  }
  if (above == index_.begin()) {
    return std::nullopt;
  }
  const auto below = std::prev(above);
  const std::uint64_t gap_ns = above->first - below->first;
  if (gap_ns > max_gap_ns) {
    return std::nullopt;
  }
  const Eigen::Affine3d first = rows_[below->second].pose();
  const double share = static_cast<double>(timestamp_ns - below->first) /
                       static_cast<double>(gap_ns);
  const Eigen::Quaterniond from(Eigen::Matrix3d(first.linear()));
  const Eigen::Quaterniond to(Eigen::Matrix3d(last.linear()));
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  pose.linear() = from.slerp(share, to).toRotationMatrix();
  pose.translation() =
      (1.0 - share) * first.translation() + share * last.translation();
  return pose;
}

Trajectory parseTrajectoryCsv(std::istream &input, const std::string &source) {
  std::string text;
  if (!std::getline(input, text)) {
    throw std::runtime_error(source + ": empty file, the header row "
                                      "(timestamp_ns,x,y,z,roll,pitch,yaw,...)"
                                      " is required");
  }
  const CsvColumns columns = findColumns(text, source);

  Trajectory trajectory;
  std::vector<std::size_t> row_lines; // file line of each row, for errors
  std::size_t line_number = 1;
  while (std::getline(input, text)) {
    ++line_number;
    if (trim(text).empty()) {
      continue;
    }
    const TrajectoryRow row = parseCsvRow(text, columns, source, line_number);
    if (!trajectory.add(row)) {
      fail(source, line_number,
           "duplicate timestamp_ns " + std::to_string(row.timestamp_ns) +
               " (first on line " +
               std::to_string(row_lines[*trajectory.find(row.timestamp_ns)]) +
               ")");
    }
    row_lines.push_back(line_number);
  }
  return trajectory;
}

Trajectory loadTrajectoryCsv(const std::filesystem::path &path) {
  auto file = openTrajectory(path);
  return parseTrajectoryCsv(file, path.string());
}

Trajectory parseTrajectory(std::istream &input, const std::string &source) {
  const std::string text((std::istreambuf_iterator<char>(input)),
                         std::istreambuf_iterator<char>());
  const auto first = firstContentLine(text);
  if (first.find(',') != std::string_view::npos &&
      first.find("timestamp_ns") != std::string_view::npos) {
    std::istringstream csv(text);
    return parseTrajectoryCsv(csv, source);
  }
  return fromTum(text, source);
}

Trajectory loadTrajectory(const std::filesystem::path &path) {
  auto file = openTrajectory(path);
  return parseTrajectory(file, path.string());
}

std::optional<std::string> trajectoryModeWarning(const Trajectory &trajectory,
                                                 DeskewMode dense_mode) {
  const std::optional<DeskewMode> made = trajectory.deskewMode();
  if (!made || *made == dense_mode) {
    return std::nullopt;
  }

  std::string_view poses;  // what the poses of such a run are, as a clause
  std::string_view option; // the dense_cloud option that builds it
  switch (*made) {
  case DeskewMode::Translation:
    poses = "are the sensor's at the scan end";
    option = "--deskew-translation on";
    break;
  case DeskewMode::RotationOnly:
    poses = "carry the translation of about mid-scan";
    option = "--deskew-translation off";
    break;
  case DeskewMode::Off:
    poses = "are a scan average";
    option = "--no-deskew";
    break;
  }

  std::string_view wrong;
  if (dense_mode == DeskewMode::Translation) {
    wrong = *made == DeskewMode::RotationOnly
                ? "it removes the translation to the scan end, but these "
                  "poses are about mid-scan"
                : "it compensates a motion these poses were not made with";
  } else if (dense_mode == DeskewMode::RotationOnly) {
    wrong = *made == DeskewMode::Translation
                ? "the points keep the translation over the scan, which "
                  "these poses assume removed"
                : "it compensates a rotation these poses were not made with";
  } else { // the dense cloud is not deskewed
    wrong = "the points keep the motion over the scan, which these poses "
            "assume removed";
  }

  std::string message = "the trajectory was made with deskew = ";
  message += toString(*made);
  message += " (its poses ";
  message += poses;
  message += "), but the dense cloud is built with deskew = ";
  message += toString(dense_mode);
  message += ": ";
  message += wrong;
  message += "; ";
  if (dense_mode == DeskewMode::Off) {
    // Off because of --no-deskew or the config; the option of the trajectory's
    // mode is added to the deskewing run, not to --no-deskew.
    message += "leave out --no-deskew and use ";
  } else {
    message += "use ";
  }
  message += option;
  return message;
}

} // namespace mslam
