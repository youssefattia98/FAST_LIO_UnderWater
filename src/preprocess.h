#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

using PointType = pcl::PointXYZINormal;
using PointCloudXYZI = pcl::PointCloud<PointType>;

struct PointCloudTiming
{
  bool has_point_time = false;
  double begin_offset_seconds = 0.0;
  double end_offset_seconds = 0.0;
};

class Preprocess
{
public:
  PointCloudTiming process(
      const sensor_msgs::msg::PointCloud2::UniquePtr &msg,
      PointCloudXYZI::Ptr &pcl_out);

  // Read only the acquisition interval. This lets the ingress watermark hold
  // at the true beginning of a scan while the full conversion runs on the
  // preprocessing worker.
  PointCloudTiming inspect_timing(
      const sensor_msgs::msg::PointCloud2 &msg) const;

  double blind = 0.01;

private:
  PointCloudTiming default_handler(
      const sensor_msgs::msg::PointCloud2 &msg);
  PointCloudXYZI pl_surf;
};
