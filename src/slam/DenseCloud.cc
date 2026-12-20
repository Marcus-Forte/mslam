#include "mslam/slam/DenseCloud.hh"

#include "mslam/slam/Deskew.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/TumTrajectory.hh"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <utility>

namespace mslam {

namespace {

float squaredDistanceToCenter(const Point &point) {
  return point.x * point.x + point.y * point.y + point.z * point.z;
}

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

constexpr const char *k_columns[] = {"timestamp_ns", "x",     "y",  "z",
                                     "roll",         "pitch", "yaw"};
constexpr std::size_t k_num_columns = std::size(k_columns);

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

Trajectory parseTrajectoryCsv(std::istream &input, const std::string &source) {
  std::string text;
  if (!std::getline(input, text)) {
    throw std::runtime_error(source + ": empty file, the header row "
                                      "(timestamp_ns,x,y,z,roll,pitch,yaw,...)"
                                      " is required");
  }
  std::string_view header_line = text;
  if (header_line.starts_with("\xEF\xBB\xBF")) { // UTF-8 byte order mark
    header_line.remove_prefix(3);
  }

  // Position of each required column in the header.
  std::size_t column[k_num_columns];
  std::fill(std::begin(column), std::end(column),
            std::numeric_limits<std::size_t>::max());
  const auto header = splitFields(header_line);
  for (std::size_t i = 0; i < header.size(); ++i) {
    for (std::size_t c = 0; c < k_num_columns; ++c) {
      if (header[i] == k_columns[c]) {
        if (column[c] != std::numeric_limits<std::size_t>::max()) {
          fail(source, 1,
               std::string("column '") + k_columns[c] +
                   "' appears twice in the header");
        }
        column[c] = i;
      }
    }
  }
  std::size_t min_fields = 0;
  for (std::size_t c = 0; c < k_num_columns; ++c) {
    if (column[c] == std::numeric_limits<std::size_t>::max()) {
      fail(source, 1,
           std::string("header has no column '") + k_columns[c] + "'");
    }
    min_fields = std::max(min_fields, column[c] + 1);
  }

  Trajectory trajectory;
  std::vector<std::size_t> row_lines; // file line of each row, for errors
  std::size_t line_number = 1;
  while (std::getline(input, text)) {
    ++line_number;
    if (trim(text).empty()) {
      continue;
    }
    const auto fields = splitFields(text);
    if (fields.size() < min_fields) {
      fail(source, line_number,
           "expected at least " + std::to_string(min_fields) +
               " fields, found " + std::to_string(fields.size()));
    }

    TrajectoryRow row;
    {
      const auto field = fields[column[0]];
      const auto [end, error] = std::from_chars(
          field.data(), field.data() + field.size(), row.timestamp_ns);
      if (field.empty() || error != std::errc{} ||
          end != field.data() + field.size()) {
        fail(source, line_number,
             "malformed timestamp_ns '" + std::string(field) + "'");
      }
    }
    double *const values[] = {&row.x,    &row.y,     &row.z,
                              &row.roll, &row.pitch, &row.yaw};
    for (std::size_t c = 1; c < k_num_columns; ++c) {
      const auto field = fields[column[c]];
      double value = 0.0;
      const auto [end, error] =
          std::from_chars(field.data(), field.data() + field.size(), value);
      if (field.empty() || error != std::errc{} ||
          end != field.data() + field.size() || !std::isfinite(value)) {
        fail(source, line_number,
             std::string("malformed ") + k_columns[c] + " '" +
                 std::string(field) + "'");
      }
      *values[c - 1] = value;
    }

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
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open trajectory " + path.string());
  }
  return parseTrajectoryCsv(file, path.string());
}

namespace {

// The first line of the input that is not blank, without a byte order mark.
std::string_view firstContentLine(std::string_view text) {
  if (text.starts_with("\xEF\xBB\xBF")) {
    text.remove_prefix(3);
  }
  while (!text.empty()) {
    const auto end = text.find('\n');
    const auto line = trim(text.substr(0, end));
    if (!line.empty()) {
      return line;
    }
    if (end == std::string_view::npos) {
      break;
    }
    text.remove_prefix(end + 1);
  }
  return {};
}

// The token after `# deskew = ` in the `#` lines of a TUM file, or "".
std::string tumDeskewMode(std::string_view text) {
  constexpr std::string_view k_key = "deskew =";
  while (!text.empty()) {
    const auto end = text.find('\n');
    auto line = trim(text.substr(0, end));
    if (line.starts_with('#')) {
      line = trim(line.substr(1));
      if (line.starts_with(k_key)) {
        line = trim(line.substr(k_key.size()));
        const auto token_end = line.find_first_of(": \t");
        return std::string(line.substr(0, token_end));
      }
    }
    if (end == std::string_view::npos) {
      break;
    }
    text.remove_prefix(end + 1);
  }
  return {};
}

} // namespace

Trajectory parseTrajectory(std::istream &input, const std::string &source) {
  const std::string text((std::istreambuf_iterator<char>(input)),
                         std::istreambuf_iterator<char>());
  const auto first = firstContentLine(text);
  if (first.find(',') != std::string_view::npos &&
      first.find("timestamp_ns") != std::string_view::npos) {
    std::istringstream csv(text);
    return parseTrajectoryCsv(csv, source);
  }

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

Trajectory loadTrajectory(const std::filesystem::path &path) {
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open trajectory " + path.string());
  }
  return parseTrajectory(file, path.string());
}

std::optional<std::string> trajectoryModeWarning(const Trajectory &trajectory,
                                                 std::string_view dense_mode) {
  struct Mode {
    std::string_view token;
    std::string_view poses;  ///< what the poses of such a run are, as a clause
    std::string_view option; ///< the dense_cloud option that builds it
  };
  static constexpr std::array<Mode, 3> modes{{
      {"translation", "are the sensor's at the scan end",
       "--deskew-translation on"},
      {"rotation-only", "carry the translation of about mid-scan",
       "--deskew-translation off"},
      {"off", "are a scan average", "--no-deskew"},
  }};
  const auto find = [&](std::string_view token) -> const Mode * {
    for (const Mode &mode : modes) {
      if (mode.token == token) {
        return &mode;
      }
    }
    return nullptr;
  };
  const Mode *made = find(trajectory.deskewMode());
  const Mode *built = find(dense_mode);
  if (made == nullptr || built == nullptr || made == built) {
    return std::nullopt;
  }

  std::string_view wrong;
  if (built->token == "translation") {
    wrong = made->token == "rotation-only"
                ? "it removes the translation to the scan end, but these "
                  "poses are about mid-scan"
                : "it compensates a motion these poses were not made with";
  } else if (built->token == "rotation-only") {
    wrong = made->token == "translation"
                ? "the points keep the translation over the scan, which "
                  "these poses assume removed"
                : "it compensates a rotation these poses were not made with";
  } else { // the dense cloud is not deskewed
    wrong = "the points keep the motion over the scan, which these poses "
            "assume removed";
  }

  std::string message = "the trajectory was made with deskew = ";
  message += made->token;
  message += " (its poses ";
  message += made->poses;
  message += "), but the dense cloud is built with deskew = ";
  message += built->token;
  message += ": ";
  message += wrong;
  message += "; ";
  if (built->token == "off") {
    // Off because of --no-deskew or the config; the option of the trajectory's
    // mode is added to the deskewing run, not to --no-deskew.
    message += "leave out --no-deskew and use ";
  } else {
    message += "use ";
  }
  message += made->option;
  return message;
}

DenseCloudParameters
DenseCloudParameters::fromConfig(const SlamConfiguration &config) {
  DenseCloudParameters parameters;
  parameters.with_imu = config.with_imu;
  parameters.imu_extrinsic = config.imu_extrinsic;
  parameters.imu_acceleration_scale = config.imu_acceleration_scale;
  parameters.points_per_second = config.preprocessor.points_per_second;
  parameters.deskew = config.preprocessor.deskew;
  parameters.deskew_translation = config.preprocessor.deskew_translation;
  parameters.min_distance = config.preprocessor.min_distance_to_center;
  parameters.min_intensity = config.preprocessor.min_intensity;
  return parameters;
}

GlobalVoxelFilter::GlobalVoxelFilter(float voxel_size)
    : inverse_voxel_size_(1.0F / voxel_size) {
  if (!std::isfinite(voxel_size) || voxel_size <= 0.0F) {
    throw std::invalid_argument("Voxel size must be finite and positive");
  }
}

void GlobalVoxelFilter::apply(PointCloud &cloud) {
  // floor(v) must fit an int for PointToVoxel() to be defined.
  constexpr float k_limit = 1.0e9F;
  std::size_t kept = 0;
  for (const auto &point : cloud) {
    const float x = point.x * inverse_voxel_size_;
    const float y = point.y * inverse_voxel_size_;
    const float z = point.z * inverse_voxel_size_;
    if (!(std::fabs(x) < k_limit && std::fabs(y) < k_limit &&
          std::fabs(z) < k_limit)) { // also false for NaN
      continue;
    }
    if (occupied_.insert(PointToVoxel(point, inverse_voxel_size_)).second) {
      cloud[kept++] = point;
    }
  }
  cloud.resize(kept);
}

bool DenseScanProcessor::process(
    const Scan &scan, const std::vector<msensor::IMUData> &imu_samples,
    const Eigen::Affine3d &pose, PointCloud &out) {
  return process(scan, imu_samples, pose, DeskewMotion{}, out);
}

bool DenseScanProcessor::process(
    const Scan &scan, const std::vector<msensor::IMUData> &imu_samples,
    const Eigen::Affine3d &pose, const DeskewMotion &motion, PointCloud &out) {
  const PointCloud *source = &scan.points;
  bool deskewed = false;
  // The range test of the points: the translation path has done the minimum
  // already, on the raw points.
  bool min_range_test = parameters_.min_distance >= 0.0F;
  if (translatesScans()) {
    // As Preprocessor::process() with the translation on.
    selectRawPoints(scan.points, parameters_.min_distance, selected_);
    min_range_test = false;
    if (deskewSelected(scan, selected_, imu_samples,
                       parameters_.points_per_second, motion, deskewed_)) {
      deskewed = true;
    } else {
      deskewed_.clear();
      deskewed_.reserve(selected_.size());
      for (const std::uint32_t index : selected_) {
        deskewed_.push_back(scan.points[index]);
      }
    }
    source = &deskewed_;
  } else if (parameters_.deskew && parameters_.points_per_second > 0) {
    // Same condition and same call as Preprocessor::process().
    const double delta_t =
        1.0 / static_cast<double>(parameters_.points_per_second);
    if (deskewInto(scan, imu_samples, delta_t, nullptr, deskewed_)) {
      source = &deskewed_;
      deskewed = true;
    }
  }

  // The comparisons of VoxelFilter::apply() / removePointsNearCenter() /
  // filterByIntensity(); negated so that NaN fails them.
  const float min_distance_squared =
      parameters_.min_distance * parameters_.min_distance;
  const bool max_range_test = parameters_.max_distance > 0.0F;
  const float max_distance_squared =
      parameters_.max_distance * parameters_.max_distance;
  const bool intensity_test = parameters_.min_intensity > 0.0F;

  out.clear();
  out.reserve(source->size());
  for (const auto &point : *source) {
    // A miss: the driver writes (0, 0, 0) for a beam without a return. It would
    // draw a line from the sensor along the trajectory, so it is never kept,
    // whatever the minimum distance.
    if (point.x == 0.0F && point.y == 0.0F && point.z == 0.0F) {
      continue;
    }
    if (min_range_test || max_range_test) {
      const float squared = squaredDistanceToCenter(point);
      if (min_range_test && !(squared >= min_distance_squared)) {
        continue;
      }
      if (max_range_test && !(squared <= max_distance_squared)) {
        continue;
      }
    }
    if (intensity_test && !(point.intensity >= parameters_.min_intensity)) {
      continue;
    }
    out.push_back(point);
  }
  transformCloud(pose, out);
  return deskewed;
}

std::optional<DeskewMotion> chordMotion(const Trajectory &trajectory,
                                        std::size_t row,
                                        double scan_period_ns) {
  if (row == 0 || row >= trajectory.size()) {
    return std::nullopt;
  }
  const TrajectoryRow &current = trajectory.row(row);
  const TrajectoryRow &previous = trajectory.row(row - 1);
  if (current.timestamp_ns <= previous.timestamp_ns) {
    return std::nullopt;
  }
  const double dt_ns =
      static_cast<double>(current.timestamp_ns - previous.timestamp_ns);
  // The previous row is the previous scan only if it is about one period away.
  if (!(dt_ns <= 1.5 * scan_period_ns)) {
    return std::nullopt;
  }
  const Eigen::Affine3d pose = current.pose();
  const Eigen::Matrix3d R = pose.linear();
  const Eigen::Vector3d step =
      pose.translation() - previous.pose().translation();
  DeskewMotion motion;
  motion.velocity_end_body = R.transpose() * step / (dt_ns * 1e-9);
  motion.translate = true;
  if (!motion.velocity_end_body.allFinite()) {
    return std::nullopt;
  }
  return motion;
}

DenseCloudBuilder::DenseCloudBuilder(const DenseCloudParameters &parameters,
                                     const Trajectory &trajectory,
                                     DenseCloudSink sink,
                                     std::shared_ptr<spdlog::logger> logger)
    : parameters_(parameters), trajectory_(trajectory), sink_(std::move(sink)),
      imu_to_lidar_(makeImuToLidar(parameters.imu_extrinsic,
                                   parameters.imu_acceleration_scale)),
      sync_(parameters.with_imu, parameters.points_per_second,
            std::move(logger)),
      processor_(parameters), row_matched_(trajectory.size(), 0) {
  if (parameters_.every == 0) {
    throw std::invalid_argument("every must be at least 1");
  }
  if (trajectory_.stamp() == TrajectoryStamp::ScanEnd &&
      parameters_.points_per_second == 0) {
    throw std::invalid_argument(
        "a trajectory stamped at the scan end (TUM) needs "
        "preprocessor.points_per_second > 0 in the config: without it the end "
        "of a scan is not known");
  }
  if (parameters_.voxel_size > 0.0F) {
    voxel_filter_.emplace(parameters_.voxel_size);
  }
}

void DenseCloudBuilder::pushImu(const msensor::IMUData &imu) {
  sync_.push(imu_to_lidar_ ? imu_to_lidar_->convert(imu) : imu);
  drain(false);
}

void DenseCloudBuilder::pushScan(Scan scan) {
  ++stats_.scans;
  if (scan.points.empty()) {
    return; // bench_slam and the pipeline's callers skip empty scans
  }
  pending_.push_back(std::move(scan));
  drain(false);
}

void DenseCloudBuilder::finish() { drain(true); }

std::size_t DenseCloudBuilder::unmatchedRows() const {
  return static_cast<std::size_t>(
      std::count(row_matched_.begin(), row_matched_.end(), char{0}));
}

void DenseCloudBuilder::drain(bool flush) {
  while (!pending_.empty() && (flush || sync_.covers(pending_.front()))) {
    processFront();
    pending_.pop_front();
  }
}

std::optional<std::pair<std::size_t, bool>>
DenseCloudBuilder::matchRow(const Scan &scan) const {
  if (trajectory_.stamp() == TrajectoryStamp::ScanStart) {
    if (const auto row = trajectory_.find(scan.header.timestamp)) {
      return std::pair{*row, true};
    }
    return std::nullopt;
  }
  const auto end = ImuScanSynchronizer::scanEndTimestamp(
      scan, parameters_.points_per_second);
  if (!end.has_value()) {
    return std::nullopt; // excluded by the constructor
  }
  if (const auto row = trajectory_.find(*end);
      row.has_value() && row_matched_[*row] == 0) {
    return std::pair{*row, true};
  }
  if (const auto row = trajectory_.findNearest(
          *end, parameters_.max_time_diff_ns, row_matched_)) {
    return std::pair{*row, false};
  }
  return std::nullopt;
}

void DenseCloudBuilder::processFront() {
  const Scan &scan = pending_.front();
  // The window is taken for every scan, as the pipeline does, so that each
  // scan gets the samples the pipeline gave it.
  sync_.take(scan, window_);

  const auto match = matchRow(scan);
  if (!match.has_value()) {
    return;
  }
  const std::size_t row = match->first;
  row_matched_[row] = 1;
  ++stats_.scans_with_pose;
  ++(match->second ? stats_.matched_exact : stats_.matched_near);
  if ((stats_.scans_with_pose - 1) % parameters_.every != 0) {
    return;
  }

  ++stats_.scans_used;
  stats_.points_read += scan.points.size();
  const Eigen::Affine3d pose = trajectory_.row(row).pose();
  bool deskewed = false;
  if (processor_.translatesScans()) {
    // The velocity at the scan end from the trajectory; rotation only where the
    // previous row is not the previous scan.
    const double period_ns = static_cast<double>(scan.points.size()) * 1e9 /
                             static_cast<double>(parameters_.points_per_second);
    DeskewMotion motion =
        chordMotion(trajectory_, row, period_ns).value_or(DeskewMotion{});
    if (limitDeskewSpeed(motion)) {
      ++stats_.velocity_clamps;
    }
    deskewed = processor_.process(scan, window_.samples, pose, motion, cloud_);
    if (deskewed) {
      ++(motion.translate ? stats_.scans_translated
                          : stats_.scans_rotation_only);
    }
  } else {
    deskewed = processor_.process(scan, window_.samples, pose, cloud_);
  }
  if (deskewed) {
    ++stats_.scans_deskewed;
  }
  if (voxel_filter_) {
    voxel_filter_->apply(cloud_);
  }
  stats_.points_kept += cloud_.size();
  if (!cloud_.empty()) {
    sink_(cloud_);
  }
}

} // namespace mslam
