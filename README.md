# 2D LiDAR scan accumulator for ROS 2

A ROS 2 node that turns the scans of a 2D LiDAR mounted on a rotating (back-and-forth) turret into a 3D point cloud.

The node subscribes to `sensor_msgs/msg/LaserScan`, looks up the LiDAR pose in TF for each scan, stacks the scans as layers, and publishes the accumulated cloud as `sensor_msgs/msg/PointCloud2`.

## Features

- Builds a 3D point cloud from consecutive 2D scans.
- Deskews each scan by interpolating the LiDAR pose over the scan duration, so turret motion during a scan doesn't smear the points.
- Publishes `PointCloud2` with intensity, ring and per-point time fields.

## Dependencies

- [ROS 2 Humble](https://docs.ros.org/en/humble/index.html), including TF2
- [Eigen3](https://eigen.tuxfamily.org)
- [PCL](https://pointclouds.org/)

## Requirements on the input

- A TF transform from the LiDAR frame to the output frame must be available for the time of each scan. It is what encodes the turret rotation, so it has to be published at a rate high enough to follow the motion.
- Scans must include `intensities`, with the same length as `ranges`. Scans without them are rejected.
- Scan duration is taken from `scan_time`. If a driver leaves it at 0, the node estimates it from the stamps of the first two scans.

## Supported setups

The node works with different mounting configurations of a rotating 2D LiDAR. Two examples:

The LiDAR is tilted by 15° and rotates around the vertical axis. The result looks like the cloud of a mechanical 3D LiDAR (for example a Velodyne Puck VLP-32).

<p float="left">
    <img src="./docs/conf0.gif" alt="Tilted LiDAR rotating around the vertical axis" width="55%"/>
    <img src="./docs/conf0.png" alt="Resulting point cloud" width="43.3%"/>
</p>

The LiDAR rotates around the x-axis in an up-and-down motion. This gives a much denser cloud along the extra rotation axis.

<p float="left">
    <img src="./docs/conf1.gif" alt="LiDAR nodding around the x-axis" width="55%"/>
    <img src="./docs/conf1.png" alt="Resulting point cloud" width="43.3%"/>
</p>

## Parameters

| Parameter | Description | Default |
|---|---|---|
| `topic.in.scan` | Input `LaserScan` topic. | `/scan` |
| `topic.out.cloud` | Output `PointCloud2` topic. | `/turret/cloud` |
| `mech.lidar_frame_id` | Frame the LiDAR is attached to, and in which scans are measured. | `trip/lidar_pitch_link` |
| `pointcloud.frame_id` | Frame of the output cloud. | `lidar_base` |
| `pointcloud.max_scans` | Number of scans to collect before publishing a cloud. | `4` |


## Topics

### Subscribed

| Topic | Type | Description |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | Raw 2D LiDAR scans. |

The subscription uses `rclcpp::SensorDataQoS`.

### Published

| Topic | Type | Description |
|---|---|---|
| `/turret/cloud` | `sensor_msgs/msg/PointCloud2` | Accumulated 3D point cloud. |

Each point has these fields:

| Field | Type | Meaning |
|---|---|---|
| `x`, `y`, `z` | `float32` | Position in `pointcloud.frame_id`. |
| `intensity` | `float32` | Intensity from the scan. |
| `ring` | `uint16` | Index of the scan (layer) the point came from, within one cloud. |
| `t` | `uint32` | Time of the point in microseconds, relative to the cloud's header stamp. |

The header stamp is the stamp of the first scan in the cloud. Rays with invalid ranges (NaN, infinite, or outside `range_min`/`range_max`) are dropped, so the cloud is unorganized.