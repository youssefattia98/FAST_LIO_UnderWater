#include "preprocess.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using PointField = sensor_msgs::msg::PointField;
using PointCloud2 = sensor_msgs::msg::PointCloud2;

constexpr double kMaximumScanDurationSeconds = 10.0;

std::size_t datatype_size(uint8_t datatype)
{
  switch (datatype)
  {
    case PointField::INT8:
    case PointField::UINT8:
      return 1;
    case PointField::INT16:
    case PointField::UINT16:
      return 2;
    case PointField::INT32:
    case PointField::UINT32:
    case PointField::FLOAT32:
      return 4;
    case PointField::FLOAT64:
      return 8;
    default:
      throw std::invalid_argument("PointCloud2 contains an unsupported field datatype");
  }
}

bool host_is_big_endian()
{
  const uint16_t value = 0x0102;
  return *reinterpret_cast<const uint8_t *>(&value) == 0x01;
}

template<typename T>
T read_scalar(const uint8_t *data, bool source_is_big_endian)
{
  std::array<uint8_t, sizeof(T)> bytes{};
  std::memcpy(bytes.data(), data, sizeof(T));
  if (source_is_big_endian != host_is_big_endian())
    std::reverse(bytes.begin(), bytes.end());
  T value;
  std::memcpy(&value, bytes.data(), sizeof(T));
  return value;
}

double read_numeric_field(
    const uint8_t *point, const PointField &field, bool is_bigendian)
{
  const uint8_t *data = point + field.offset;
  switch (field.datatype)
  {
    case PointField::INT8:
      return static_cast<double>(read_scalar<int8_t>(data, is_bigendian));
    case PointField::UINT8:
      return static_cast<double>(read_scalar<uint8_t>(data, is_bigendian));
    case PointField::INT16:
      return static_cast<double>(read_scalar<int16_t>(data, is_bigendian));
    case PointField::UINT16:
      return static_cast<double>(read_scalar<uint16_t>(data, is_bigendian));
    case PointField::INT32:
      return static_cast<double>(read_scalar<int32_t>(data, is_bigendian));
    case PointField::UINT32:
      return static_cast<double>(read_scalar<uint32_t>(data, is_bigendian));
    case PointField::FLOAT32:
      return static_cast<double>(read_scalar<float>(data, is_bigendian));
    case PointField::FLOAT64:
      return read_scalar<double>(data, is_bigendian);
    default:
      throw std::invalid_argument("PointCloud2 contains an unsupported field datatype");
  }
}

const PointField *find_field(const PointCloud2 &msg, const std::string &name)
{
  const auto field = std::find_if(
      msg.fields.begin(), msg.fields.end(),
      [&name](const PointField &candidate) { return candidate.name == name; });
  return field == msg.fields.end() ? nullptr : &*field;
}

void validate_cloud_layout(const PointCloud2 &msg)
{
  if (msg.width == 0 || msg.height == 0)
    return;
  if (msg.point_step == 0)
    throw std::invalid_argument("PointCloud2 point_step is zero");
  const uint64_t packed_row_size =
      static_cast<uint64_t>(msg.width) * msg.point_step;
  if (msg.row_step < packed_row_size)
    throw std::invalid_argument("PointCloud2 row_step is smaller than one row");
  const uint64_t required_size =
      static_cast<uint64_t>(msg.row_step) * msg.height;
  if (msg.data.size() < required_size)
    throw std::invalid_argument("PointCloud2 data is shorter than its declared layout");
}

void validate_field(const PointCloud2 &msg, const PointField &field)
{
  if (field.count != 1)
    throw std::invalid_argument(
        "PointCloud2 field '" + field.name + "' must contain one scalar");
  const std::size_t size = datatype_size(field.datatype);
  if (static_cast<uint64_t>(field.offset) + size > msg.point_step)
    throw std::invalid_argument(
        "PointCloud2 field '" + field.name + "' lies outside point_step");
}

struct CloudFields
{
  const PointField *x = nullptr;
  const PointField *y = nullptr;
  const PointField *z = nullptr;
  const PointField *intensity = nullptr;
  const PointField *time = nullptr;
  const PointField *transmit_time = nullptr;
};

CloudFields cloud_fields(const PointCloud2 &msg)
{
  CloudFields fields;
  fields.x = find_field(msg, "x");
  fields.y = find_field(msg, "y");
  fields.z = find_field(msg, "z");
  fields.intensity = find_field(msg, "intensity");
  // The Sonar 3D-15 driver publishes echo-reception time in seconds relative
  // to header.stamp. Deliberately do not guess units for unrelated fields such
  // as Ouster's nanosecond `t`.
  fields.time = find_field(msg, "time");
  fields.transmit_time = find_field(msg, "transmit_time");

  if (!fields.x || !fields.y || !fields.z)
    return fields;
  validate_field(msg, *fields.x);
  validate_field(msg, *fields.y);
  validate_field(msg, *fields.z);
  if (fields.intensity) validate_field(msg, *fields.intensity);
  if (fields.time) validate_field(msg, *fields.time);
  if (fields.transmit_time) validate_field(msg, *fields.transmit_time);
  if (fields.transmit_time && !fields.time)
    throw std::invalid_argument(
        "PointCloud2 'transmit_time' requires an echo-reception 'time' field");
  return fields;
}

template<typename Callback>
void for_each_point(const PointCloud2 &msg, Callback callback)
{
  for (std::size_t row = 0; row < msg.height; ++row)
  {
    const std::size_t row_offset = row * msg.row_step;
    for (std::size_t column = 0; column < msg.width; ++column)
      callback(msg.data.data() + row_offset + column * msg.point_step);
  }
}

PointCloudTiming validate_timing_span(PointCloudTiming timing)
{
  if (!timing.has_point_time)
    return timing;
  const double duration =
      timing.end_offset_seconds - timing.begin_offset_seconds;
  if (!std::isfinite(duration) || duration < 0.0 ||
      duration > kMaximumScanDurationSeconds)
    throw std::invalid_argument(
        "PointCloud2 'time' field has an invalid scan duration");
  return timing;
}

}  // namespace

PointCloudTiming Preprocess::process(
    const sensor_msgs::msg::PointCloud2::UniquePtr &msg,
    PointCloudXYZI::Ptr &pcl_out)
{
  const PointCloudTiming timing = default_handler(*msg);
  *pcl_out = pl_surf;
  return timing;
}

PointCloudTiming Preprocess::inspect_timing(const PointCloud2 &msg) const
{
  validate_cloud_layout(msg);
  const CloudFields fields = cloud_fields(msg);
  PointCloudTiming timing;
  if (!fields.x || !fields.y || !fields.z || !fields.time)
    return timing;

  double minimum = std::numeric_limits<double>::infinity();
  double maximum = -std::numeric_limits<double>::infinity();
  for_each_point(msg, [&](const uint8_t *point) {
    const double x = read_numeric_field(point, *fields.x, msg.is_bigendian);
    const double y = read_numeric_field(point, *fields.y, msg.is_bigendian);
    const double z = read_numeric_field(point, *fields.z, msg.is_bigendian);
    const double range_squared = x * x + y * y + z * z;
    if (!std::isfinite(range_squared) || range_squared <= blind * blind)
      return;
    const double reception_time =
        read_numeric_field(point, *fields.time, msg.is_bigendian);
    if (!std::isfinite(reception_time))
      return;
    double acquisition_begin = reception_time;
    if (fields.transmit_time)
    {
      const double transmit_time = read_numeric_field(
          point, *fields.transmit_time, msg.is_bigendian);
      if (!std::isfinite(transmit_time) ||
          reception_time < transmit_time)
        return;
      acquisition_begin = transmit_time;
    }
    minimum = std::min(minimum, acquisition_begin);
    maximum = std::max(maximum, reception_time);
  });
  if (std::isfinite(minimum))
  {
    timing.has_point_time = true;
    timing.begin_offset_seconds = minimum;
    timing.end_offset_seconds = maximum;
  }
  return validate_timing_span(timing);
}

PointCloudTiming Preprocess::default_handler(const PointCloud2 &msg)
{
  pl_surf.clear();
  validate_cloud_layout(msg);

  const std::size_t point_count =
      static_cast<std::size_t>(msg.width) * msg.height;
  if (point_count == 0)
    return {};

  const CloudFields fields = cloud_fields(msg);
  if (!fields.x || !fields.y || !fields.z)
    return {};
  const bool intensity_missing = fields.intensity == nullptr;
  const float fallback_intensity = std::numeric_limits<float>::max();
  pl_surf.reserve(point_count);
  std::vector<double> point_times;
  if (fields.time) point_times.reserve(point_count);
  std::vector<double> transmit_times;
  if (fields.transmit_time) transmit_times.reserve(point_count);

  double minimum_time = std::numeric_limits<double>::infinity();
  double maximum_time = -std::numeric_limits<double>::infinity();
  for_each_point(msg, [&](const uint8_t *point) {
    PointType added_point;
    added_point.normal_x = 0.0F;
    added_point.normal_y = 0.0F;
    added_point.normal_z = 0.0F;
    added_point.x = static_cast<float>(
        read_numeric_field(point, *fields.x, msg.is_bigendian));
    added_point.y = static_cast<float>(
        read_numeric_field(point, *fields.y, msg.is_bigendian));
    added_point.z = static_cast<float>(
        read_numeric_field(point, *fields.z, msg.is_bigendian));
    added_point.intensity = intensity_missing
        ? fallback_intensity
        : static_cast<float>(read_numeric_field(
              point, *fields.intensity, msg.is_bigendian));

    const double range_squared =
        added_point.x * added_point.x + added_point.y * added_point.y +
        added_point.z * added_point.z;
    if (!std::isfinite(range_squared) || range_squared <= blind * blind)
      return;

    double point_time = 0.0;
    double transmit_time = 0.0;
    if (fields.time)
    {
      point_time = read_numeric_field(point, *fields.time, msg.is_bigendian);
      if (!std::isfinite(point_time))
        return;
      transmit_time = point_time;
      if (fields.transmit_time)
      {
        transmit_time = read_numeric_field(
            point, *fields.transmit_time, msg.is_bigendian);
        if (!std::isfinite(transmit_time) || point_time < transmit_time)
          return;
      }
      minimum_time = std::min(minimum_time, transmit_time);
      maximum_time = std::max(maximum_time, point_time);
    }
    added_point.curvature = 0.0F;
    pl_surf.push_back(std::move(added_point));
    if (fields.time) point_times.push_back(point_time);
    if (fields.transmit_time) transmit_times.push_back(transmit_time);
  });

  PointCloudTiming timing;
  if (fields.time && std::isfinite(minimum_time))
  {
    timing.has_point_time = true;
    timing.begin_offset_seconds = minimum_time;
    timing.end_offset_seconds = maximum_time;
    validate_timing_span(timing);
    for (std::size_t index = 0; index < pl_surf.size(); ++index)
    {
      pl_surf.points[index].curvature = static_cast<float>(
          (point_times[index] - minimum_time) * 1000.0);
      if (fields.transmit_time)
      {
        // PointXYZINormal's normal fields are unused by the front end before
        // deskew. Carry the transmission epoch beside curvature's reception
        // epoch, then clear both markers after acoustic compensation.
        pl_surf.points[index].normal_x = static_cast<float>(
            (transmit_times[index] - minimum_time) * 1000.0);
        pl_surf.points[index].normal_y = 1.0F;
      }
    }
    std::stable_sort(
        pl_surf.points.begin(), pl_surf.points.end(),
        [](const PointType &left, const PointType &right) {
          return left.curvature < right.curvature;
        });
  }
  else
  {
    for (auto &point : pl_surf.points) point.curvature = 0.0F;
  }
  return timing;
}
