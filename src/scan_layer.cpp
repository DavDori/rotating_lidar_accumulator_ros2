#include "rotating_lidar_accumulator/scan_layer.hpp"

#include <algorithm>
#include <cassert>
namespace rla {

namespace {

Eigen::Affine3f blend(const Eigen::Affine3f& lo, const Eigen::Affine3f& hi,
                      uint32_t t_lo, uint32_t t_hi, uint32_t t) {
    if (t_hi == t_lo) {
        return lo;
    }
    // Caller guarantees lo.stamp < hi.stamp, so the denominator is > 0.
    assert(t_lo < t_hi);
    const float ratio = static_cast<float>(static_cast<double>((t - t_lo)) /
                                           static_cast<double>((t_hi - t_lo)));

    const Eigen::Quaternionf q_lo(lo.linear());
    const Eigen::Quaternionf q_hi(hi.linear());

    Eigen::Affine3f out = Eigen::Affine3f::Identity();
    out.linear() = q_lo.slerp(ratio, q_hi).toRotationMatrix();
    out.translation() =
        lo.translation() + ratio * (hi.translation() - lo.translation());
    return out;
}

void transformInPlace(core::PointXYZIRT& p, const Eigen::Affine3f& pose) {
    const Eigen::Vector3f r = pose * Eigen::Vector3f(p.x, p.y, p.z);
    p.x = r.x();
    p.y = r.y();
    p.z = r.z();
}

}  // namespace

std::optional<ScanLayer> ScanLayer::create(
    pcl::PointCloud<core::PointXYZIRT>&& scan,
    const Eigen::Affine3f& lidar_pose) {
    if (scan.empty()) {
        return std::nullopt;
    }
    const auto [min_it, max_it] = std::minmax_element(
        scan.begin(), scan.end(),
        [](const auto& a, const auto& b) { return a.t < b.t; });

    // Every t must lie within [front.t, back.t].
    if (scan.front().t != min_it->t || scan.back().t != max_it->t) {
        return std::nullopt;
    }

    return ScanLayer(std::move(scan), lidar_pose);
}

ScanLayer::ScanLayer(pcl::PointCloud<core::PointXYZIRT>&& scan,
                     const Eigen::Affine3f& lidar_pose)
    : cloud_(std::move(scan)), pose_(lidar_pose) {}

void ScanLayer::interpolateCloud(const Eigen::Affine3f& pose_end) {
    // Guard against double interpolation as it is not intended.
    if (is_interpolated_) {
        return;
    }
    const uint32_t t_lo = this->startTime();
    const uint32_t t_hi = this->endTime();
    for (auto& p : cloud_) {
        const auto point_pose = blend(pose_, pose_end, t_lo, t_hi, p.t);
        transformInPlace(p, point_pose);
    }
    is_interpolated_ = true;
}

}  // namespace rla