#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <tf2_eigen/tf2_eigen.hpp>

#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"
#include "scan_accumulator/accumulator.hpp"
#include "scan_accumulator/core/duration.hpp"
#include "scan_accumulator/core/timestamp.hpp"
#include "scan_accumulator/utils/conversion_ros2.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class AccumulatorNode : public rclcpp::Node {
   public:
    AccumulatorNode() : Node("accumulator_node") {
        declare_parameter("topic.in.scan", "/scan");
        declare_parameter("topic.out.cloud", "/turret/cloud");

        declare_parameter("topic.in.lidar_frame_id", "trip/lidar_pitch_link");
        declare_parameter("pointcloud.base_frame_id", "lidar_base");

        declare_parameter("pointcloud.max_scans", 4);

        std::string topic_in_scan = get_parameter("topic.in.scan").as_string();
        std::string topic_out_cloud =
            get_parameter("topic.out.cloud").as_string();

        lidar_frame_id_ = get_parameter("topic.in.lidar_frame_id").as_string();
        base_frame_id_ = get_parameter("pointcloud.base_frame_id").as_string();

        max_num_scans_ = static_cast<uint16_t>(
            get_parameter("pointcloud.max_scans").as_int());

        // Set Quality Of Service for subscribers as sensor to prioritize the
        // most recent message, and improve reliability + low latency
        auto sensor_qos = rclcpp::QoS(rclcpp::SensorDataQoS());
        // Initialize subscriptions
        laser_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            topic_in_scan, sensor_qos,
            std::bind(&AccumulatorNode::laserCallback, this,
                      std::placeholders::_1));

        point_cloud_pub_ =
            create_publisher<sensor_msgs::msg::PointCloud2>(topic_out_cloud, 5);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ =
            std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        std::ostringstream general_params;
        general_params << "\n--- Parameters ---\n"
                       << "  - Topic in scan: " << topic_in_scan << "\n"
                       << "  - Topic out pointcloud: " << topic_out_cloud
                       << "\n"
                       << "  - Pointcloud output frame id: " << base_frame_id_
                       << "\n"
                       << "  - Scan input frame id: " << lidar_frame_id_ << "\n"
                       << "  - Collecting up to: "
                       << static_cast<int>(max_num_scans_) << " scans" << "\n";

        RCLCPP_INFO(this->get_logger(), "%s", general_params.str().c_str());
        RCLCPP_INFO(this->get_logger(),
                    "AccumulatorNode initialized successfully.");
    }

   private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        point_cloud_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::string base_frame_id_;
    std::string lidar_frame_id_;

    std::optional<sa::core::Timestamp> last_stamp_;
    std::optional<sa::core::Duration> scan_time_;
    sa::Accumulator accumulator_;
    mutable std::mutex mutex_;
    uint16_t max_num_scans_;

    //--CALLBACKS------------------------------------------------------------------------

    void laserCallback(const sensor_msgs::msg::LaserScan& msg) {
        RCLCPP_INFO_ONCE(this->get_logger(), "Received a laser scan message");
        // Look up for the transformation between target_frame and turtle2
        // frames and send velocity commands for turtle2 to reach target_frame
        if (!last_stamp_) {
            // Use first scan to have a reference of the delta time between
            // scans.
            last_stamp_ = sa::utils::fromROS2(msg.header.stamp);
            return;
        }

        uint32_t scan_duration =
            static_cast<uint32_t>(msg.scan_time * 1'000'000.0f);
        if (scan_duration == 0) {
            if (!scan_time_) {
                scan_time_ =
                    sa::utils::fromROS2(msg.header.stamp) - *last_stamp_;
            }
            scan_duration = static_cast<uint32_t>(
                scan_time_->getTimeInSeconds() * 1'000'000.0);
        }

        sa::core::Timestamp scan_initial_stamp =
            sa::utils::fromROS2(msg.header.stamp);

        auto initial_lidar_pose = getTf2(scan_initial_stamp);
        if (!initial_lidar_pose) {
            RCLCPP_ERROR(get_logger(), "Failed to get initial lidar pose");
            return;
        }

        sa::core::Timestamp scan_final_stamp =
            scan_initial_stamp +
            sa::core::Duration(static_cast<int64_t>(msg.scan_time) *
                               sa::core::BILLION);

        auto final_lidar_pose = getTf2(scan_final_stamp);
        if (!final_lidar_pose) {
            RCLCPP_ERROR(get_logger(), "Failed to get final lidar pose");
            return;
        }

        sa::Accumulator::Result res;
        size_t num_scans;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            res = accumulator_.addScan(msg, scan_duration, *initial_lidar_pose,
                                       *final_lidar_pose);
            num_scans = accumulator_.size();
            if (res != sa::Accumulator::Result::SUCCESS) {
                RCLCPP_ERROR(get_logger(), "addScan failed: %s", toString(res));
                accumulator_.reset();
                return;
            }
            if (num_scans > max_num_scans_) {
                publishPointcloud();
                accumulator_.reset();
            }
        }
    }

    std::optional<Eigen::Affine3f> getTf2(const sa::core::Timestamp& stamp) {
        try {
            geometry_msgs::msg::TransformStamped t =
                tf_buffer_->lookupTransform(base_frame_id_, lidar_frame_id_,
                                            sa::utils::toROS2(stamp),
                                            rclcpp::Duration(0, 10000000));
            return tf2::transformToEigen(t).cast<float>();
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "Could not transform %s to %s: %s",
                        lidar_frame_id_.c_str(), base_frame_id_.c_str(),
                        ex.what());
            return std::nullopt;
        }
    }

    void publishPointcloud() {
        auto cloud = accumulator_.cloud();
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(cloud, msg);

        msg.header.frame_id = base_frame_id_;
        auto stamp = accumulator_.timestamp();
        if (!stamp) {
            RCLCPP_ERROR(this->get_logger(),
                         "Could not get the accumulated cloud's stamp");
            return;
        }
        msg.header.stamp = sa::utils::toROS2(*stamp);
        point_cloud_pub_->publish(msg);
    }
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<AccumulatorNode>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}