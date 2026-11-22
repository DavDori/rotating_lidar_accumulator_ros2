#pragma once

#include <pcl/point_cloud.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "rotating_lidar_accumulator/core/custom_point_type.hpp"

namespace rla {
class ScanLayer {
    using Affine = Eigen::Transform<float, 3, Eigen::Affine>;

   public:
    /**
     * @brief Create a ScanLayer object.
     * @param scan Point cloud from the 2D LiDAR. Assume that the points are
     * ordered in ascending time.
     * @param lidar_pose Transformation of the lidar turret at which the first
     * point in the scan was recorded.
     * @return The object created if not empty scan, std::nullopt otherwise.
     */
    [[nodiscard]] static std::optional<ScanLayer> create(
        pcl::PointCloud<core::PointXYZIRT>&& scan,
        const Eigen::Affine3f& lidar_pose);

    ScanLayer(const ScanLayer&) = delete;
    ScanLayer& operator=(const ScanLayer&) = delete;

    /**
     * @brief Move constructor for ScanLayer object.
     */
    ScanLayer(ScanLayer&&) = default;

    /**
     * @brief Move assignment constructor for ScanLayer object.
     */
    ScanLayer& operator=(ScanLayer&&) = default;

    /**
     * @brief Destructor for ScanLayer object.
     */
    ~ScanLayer() = default;

    /**
     * @brief Uses the pose of the lidar to interpolate the pointcloud.
     * @param pose_end Transformation with respect to the last point in the
     * point cloud. It is in the same reference frame of the scan transformation
     * `pose_`.
     * @note After the interpolation, the cloud is in the `pose_` reference
     * frame.
     */
    void interpolateCloud(const Eigen::Affine3f& pose_end);

    /**
     * @brief Return the point cloud in its current state.
     */
    [[nodiscard]] const pcl::PointCloud<core::PointXYZIRT>& cloud() const {
        return cloud_;
    }

    /**
     * @brief Return the initial transformation of the scan.
     */
    [[nodiscard]] const Eigen::Affine3f& startPose() const { return pose_; }

    /**
     * @brief Return the starting time of the scan with respect to the point
     * cloud accumulation.
     */
    [[nodiscard]] uint32_t startTime() const { return cloud_.front().t; }

    /**
     * @brief Return the last point's time of the scan with respect to the point
     * cloud accumulation.
     */
    [[nodiscard]] uint32_t endTime() const { return cloud_.back().t; }

    /**
     * @brief Return the size of the point cloud.
     */
    [[nodiscard]] size_t size() const { return cloud_.size(); }

    /**
     * @brief Return true if the cloud has been interpolated.
     */
    [[nodiscard]] bool isInterpolated() const { return is_interpolated_; }

   private:
    /**
     * @brief Constructor for ScanLayer object.
     * @param scan Point cloud from the 2D LiDAR.
     * @param lidar_pose Transformation of the lidar turret at which the first
     * point in the scan was recorded.
     */
    ScanLayer(pcl::PointCloud<core::PointXYZIRT>&& scan,
              const Eigen::Affine3f& lidar_pose);

    bool is_interpolated_{
        false};  //!< The cloud can be interpolated so to
                 //!< correct the rotation of the turret within
                 //!< the scan. This tracks the cloud status.
    pcl::PointCloud<core::PointXYZIRT> cloud_;  //!< Point cloud for this layer.
    Eigen::Affine3f pose_;  //!< Transformation of the lidar turret at which the
                            //!< first point in the scan was recorded.
};
}  // namespace rla