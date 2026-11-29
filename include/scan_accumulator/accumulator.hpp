#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <optional>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <vector>

#include "scan_accumulator/core/timestamp.hpp"
#include "scan_accumulator/scan_layer.hpp"
namespace sa {
class Accumulator {
   public:
    enum class Result {
        FAILED_SCAN2CLOUD_CONV,
        FAILED_LAYER_CREATION,
        FAILED_TIME_CONTINUITY,
        SUCCESS
    };
    Accumulator() = default;
    ~Accumulator() = default;
    Accumulator(const Accumulator&) = delete;
    Accumulator& operator=(const Accumulator&) = delete;
    Accumulator(Accumulator&&) = delete;
    Accumulator& operator=(Accumulator&&) = delete;

    [[nodiscard]] Result addScan(const sensor_msgs::msg::LaserScan& msg,
                                 uint32_t scan_duration,
                                 const Eigen::Affine3f& initial_lidar_pose,
                                 const Eigen::Affine3f& final_lidar_pose);
    void reset();
    [[nodiscard]] pcl::PointCloud<core::PointXYZIRT> cloud() const;

    [[nodiscard]] size_t size() const { return scans_.size(); }

    [[nodiscard]] const std::optional<core::Timestamp>& timestamp() const {
        return stamp_;
    }

   private:
    std::vector<ScanLayer> scans_;
    std::optional<core::Timestamp> stamp_;
};

[[nodiscard]] constexpr const char* toString(Accumulator::Result r) noexcept {
    switch (r) {
        case Accumulator::Result::SUCCESS:
            return "success";
        case Accumulator::Result::FAILED_SCAN2CLOUD_CONV:
            return "scan to cloud conversion failed";
        case Accumulator::Result::FAILED_LAYER_CREATION:
            return "layer creation failed";
        case Accumulator::Result::FAILED_TIME_CONTINUITY:
            return "time discontinuity";
    }
    return "unknown";
}
}  // namespace sa