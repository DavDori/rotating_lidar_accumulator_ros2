#include "rotating_lidar_accumulator/point_cloud_buffer.hpp"

#include <iostream>

#include "rotating_lidar_accumulator/utils/conversion_ros2.hpp"

namespace rla {

bool PointCloudBuffer::addScan(const sensor_msgs::msg::LaserScan& msg,
                               uint32_t scan_duration,
                               const Eigen::Affine3f& lidar_pose) {
    utils::ScanInfo info;
    info.rel_scan_start = scan_duration * static_cast<uint32_t>(idx_);
    info.ring_id = static_cast<uint16_t>(idx_);
    info.scan_duration = scan_duration;
    std::cout << "Converting scan" << std::endl;
    auto cloud = utils::convertLaserScanToPointCloud(msg, info);
    if (!cloud) {
        std::cout << "Failed converting scan" << std::endl;
        return false;
    }
    std::cout << "Creating layer scan" << std::endl;
    auto layer = ScanLayer::create(std::move(*cloud), lidar_pose);
    if (!layer) {
        std::cout << "Failed creating layer scan" << std::endl;
        return false;
    }
    // Scans are added in sequence, use the current pose to apply interpolation
    // to the scan as it provides the pose of the last point.
    std::cout << "Interpolating last layer" << std::endl;
    if (!scans_.empty()) {
        scans_.back().interpolateCloud(lidar_pose);
    }
    std::cout << "Adding new layer" << std::endl;
    scans_.emplace_back(std::move(*layer));
    ++idx_;
    std::cout << "Finished addScan" << std::endl;
    return true;
}

/*
Clear the buffer of all accumulated scans
*/
void PointCloudBuffer::reset() {
    scans_.clear();
    idx_ = 0;
}

void PointCloudBuffer::enableOrganizedPointcloud(
    const utils::PointCloudOrganizationParams& p) {
    organized_params_ = p;
    enable_organize_ = true;
}

void PointCloudBuffer::disableOrganizedPointcloud() {
    enable_organize_ = false;
}

// GETTERS
// ---------------------------------------------------------------------------------

/*
Merge all pointclouds stored in the buffer so far
*/
pcl::PointCloud<core::PointXYZIRT>::Ptr PointCloudBuffer::getTotalPointcloud() {
    auto merged_pointcloud =
        std::make_shared<pcl::PointCloud<core::PointXYZIRT>>();

    // Estimate total size and reserve space to optimize performance
    size_t total_points = 0;
    for (const auto& scan_layer : scans_) {
        total_points += scan_layer.size();
    }
    merged_pointcloud->reserve(total_points);

    // Merge all point clouds (scans) from the buffer
    for (auto& scan_layer : scans_) {
        if (scan_layer.isInterpolated()) {
            *merged_pointcloud += scan_layer.cloud();
        }
    }
    return merged_pointcloud;
}

/*
Merge all pointclouds and returns a pointcloud2 message for ros2. Depending on
the settings, the pointcloud can be organized or not.
*/
sensor_msgs::msg::PointCloud2 PointCloudBuffer::getTotalPointcloudROS(
    std::string frame_id) {
    pcl::PointCloud<core::PointXYZIRT>::Ptr pc = getTotalPointcloud();
    sensor_msgs::msg::PointCloud2 cloud_msg;

    if (enable_organize_) {
        cloud_msg = organizePointCloud2(pc, organized_params_);
    } else {
        pcl::toROSMsg(*pc, cloud_msg);
    }
    cloud_msg.header.stamp = utils::toROS2(stamp_);
    cloud_msg.header.frame_id = frame_id;
    return cloud_msg;
}
}  // namespace rla