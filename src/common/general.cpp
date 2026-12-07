#include <pcl_ros_wrapper/common/general.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/distances.h>
#include <pcl/io/ply_io.h>
#include <pcl/io/pcd_io.h>
#include <rclcpp/logging.hpp>

#include <cmath>

pcl_ros_wrapper::PointCloudT::Ptr pcl_ros_wrapper::common::pcl_from_ply(
  const std::string& plyPath)
{
  auto plyCloud = std::make_shared<PointCloudT>();
  RCLCPP_INFO(rclcpp::get_logger("pcl_ros_wrapper"),
              "pcl_from_ply() - Reading from path: %s",
              plyPath.c_str());
  if (pcl::io::loadPLYFile(plyPath, *plyCloud) == -1) {
    RCLCPP_FATAL(rclcpp::get_logger("pcl_ros_wrapper"),
                 "pcl_from_ply() - unable to load mesh, exiting...");
    throw std::runtime_error("pcl_from_ply() - unable to load wall mesh");
  }
  return plyCloud;
}

void pcl_ros_wrapper::common::save_to_pcd(const std::string&      plyPath,
                                          const PointCloudT::Ptr& cloud)
{
  pcl::io::savePCDFileASCII(plyPath, *cloud);
}

pcl_ros_wrapper::PointCloudT::Ptr pcl_ros_wrapper::common::load_pcl_or_die(
  const std::string& infile)
{
  const auto has_suffix = [](const std::string& str, const std::string& suffix) {
    return str.size() >= suffix.size()
           && str.compare(str.size() - suffix.size(), suffix.size(), suffix) == 0;
  };

  if (has_suffix(infile, ".ply")) { return pcl_from_ply(infile); }

  if (has_suffix(infile, ".pcd")) {
    auto           pointcloud = std::make_shared<PointCloudT>();
    pcl::PCDReader reader;
    reader.read(infile, *pointcloud);
    return pointcloud;
  }

  throw std::runtime_error("Unable to read pointcloud: " + infile);
}

sensor_msgs::msg::PointCloud2 pcl_ros_wrapper::common::toPointcloud2(
  const PointCloudT&           cloud,
  const std_msgs::msg::Header& header)
{
  sensor_msgs::msg::PointCloud2 outputMessage;
  pcl::toROSMsg(cloud, outputMessage);
  outputMessage.header = header;
  return outputMessage;
}

pcl_ros_wrapper::PointCloudT::Ptr pcl_ros_wrapper::common::fromPointcloud2(
  const sensor_msgs::msg::PointCloud2& msg)
{
  PointCloudT raw;
  pcl::fromROSMsg(msg, raw);

  auto output    = std::make_shared<PointCloudT>();
  output->header = raw.header;
  output->reserve(raw.size());
  for (const auto& point : raw.points) {
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
      output->push_back(point);
    }
  }

  output->width    = static_cast<std::uint32_t>(output->size());
  output->height   = 1;
  output->is_dense = true;
  return output;
}

bool pcl_ros_wrapper::common::point_is_in_pointcloud(const PointCloudT::Ptr& cloud,
                                                     const pcl::PointXYZ&    point,
                                                     const float             epsilon_dist)
{
  for (const auto& pt : *cloud) {
    if (pcl::euclideanDistance(pt, point) < epsilon_dist) return true;
  }
  return false;
}

pcl_ros_wrapper::common::point_with_index pcl_ros_wrapper::common::closest_point(
  const PointCloudT::Ptr& cloud,
  const pcl::PointXYZ     point)
{
  point_with_index closest;
  double           min_dist = 1e9;
  int              i        = 0;
  for (const auto& pt : cloud->points) {
    double dist = pcl::euclideanDistance(pt, point);
    ++i;
    if (dist < min_dist) {
      min_dist      = dist;
      closest.point = pt;
      closest.index = i;
    }
  }
  return closest;
}
