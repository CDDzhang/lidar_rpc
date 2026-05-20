//
// Created by cc on 2026/5/9.
//
#ifndef LIDAR_RPC_NODE_H
#define LIDAR_RPC_NODE_H

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "rpc_client.h"

/**
 * LidarRpcNode — 从 UE 拉取点云 / 位姿并发布到 ROS。
 *
 * ─── Frame 关系 ───
 *   world  ←(dynamic, from getLidarPose)←  lidar
 *
 * 服务端发的点云已经是「世界坐标系 (world)」下的绝对坐标 (= UE 中 BeginPlay
 * 时 Owner Actor 的世界位姿快照)。因此:
 *   - 点云 PointCloud2.frame_id = "world" — RViz 直接画即可。
 *   - lidar 的 TF (相对 world) 表示雷达自身的位姿, 仅用于可视化雷达姿态;
 *     它不会影响点云渲染。
 *
 * ─── UE → ROS 坐标系 ───
 * UE: 左手系 X-前 Y-右 Z-上
 * ROS: 右手系 X-前 Y-左 Z-上
 * 只需翻 Y 即可 (position: y → -y; quaternion: qx → -qx, qz → -qz)。
 */
class LidarRpcNode : public rclcpp::Node
{
public:
    LidarRpcNode();
    ~LidarRpcNode() override;

private:
    void on_timer();

    sensor_msgs::msg::PointCloud2 make_pointcloud2(
        const std::vector<float>& interleaved_xyz,
        const rclcpp::Time& stamp) const;

    void publish_tf(const LidarPose& pose, const rclcpp::Time& stamp);

    // ─── 参数 ───
    std::string host_;
    int         port_;
    double      publish_rate_hz_;
    double      rpc_timeout_s_;

    std::string lidar_frame_id_;   // 雷达自身 (子)
    std::string world_frame_id_;   // 父 frame / RViz fixed frame / 点云所在的 frame

    std::string topic_;
    bool        publish_tf_;
    bool        flip_y_for_ros_;

    // ─── 资源 ───
    std::unique_ptr<LidarRpcClient> rpc_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;

    int last_npts_ = -1;
};

#endif //LIDAR_RPC_NODE_H
