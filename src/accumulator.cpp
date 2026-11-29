#include "scan_accumulator/accumulator.hpp"

#include "scan_accumulator/utils/conversion_ros2.hpp"

namespace sa {

Accumulator::Result Accumulator::addScan(
    const sensor_msgs::msg::LaserScan& msg, uint32_t scan_duration,
    const Eigen::Affine3f& initial_lidar_pose,
    const Eigen::Affine3f& final_lidar_pose) {
    utils::ScanInfo info;
    info.rel_scan_start = scan_duration * static_cast<uint32_t>(this->size());
    info.ring_id = static_cast<uint16_t>(this->size());
    info.scan_duration = scan_duration;

    auto cloud = utils::convertLaserScanToPointCloud(msg, info);
    if (!cloud) {
        return Result::FAILED_SCAN2CLOUD_CONV;
    }
    auto layer = ScanLayer::create(std::move(*cloud), initial_lidar_pose);
    if (!layer) {
        return Result::FAILED_LAYER_CREATION;
    }

    layer->interpolateCloud(final_lidar_pose);
    if (scans_.empty()) {
        stamp_ = utils::fromROS2(msg.header.stamp);
    }
    scans_.push_back(std::move(*layer));
    return Result::SUCCESS;
}

void Accumulator::reset() {
    scans_.clear();
    stamp_.reset();
}

pcl::PointCloud<core::PointXYZIRT> Accumulator::cloud() const {
    pcl::PointCloud<core::PointXYZIRT> merged_pointcloud;

    // Estimate total size and reserve space to optimize performance
    size_t total_points = 0;
    for (const auto& scan_layer : scans_) {
        total_points += scan_layer.size();
    }
    merged_pointcloud.reserve(total_points);

    // Merge all point clouds (scans) from the buffer
    for (const auto& scan_layer : scans_) {
        if (scan_layer.isInterpolated()) {
            merged_pointcloud += scan_layer.cloud();
        }
    }
    return merged_pointcloud;
}

}  // namespace sa