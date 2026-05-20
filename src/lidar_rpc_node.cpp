#include "lidar_rpc_node.h"

#include <cstring>
#include <chrono>
#include <functional>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/point_field.hpp>

using namespace std::chrono_literals;

LidarRpcNode::LidarRpcNode()
    : rclcpp::Node("lidar_rpc_node")
{
    // ─── 参数声明 ───
    host_            = declare_parameter<std::string>("host", "127.0.0.1");
    port_            = declare_parameter<int>("port", 41452);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 20.0);
    rpc_timeout_s_   = declare_parameter<double>("rpc_timeout_s", 2.0);

    // Frame 命名: 两层结构 world ← lidar
    lidar_frame_id_  = declare_parameter<std::string>("lidar_frame_id", "lidar");
    world_frame_id_  = declare_parameter<std::string>("world_frame_id", "world");

    topic_           = declare_parameter<std::string>("topic", "lidar/points");
    publish_tf_      = declare_parameter<bool>("publish_tf", true);
    flip_y_for_ros_  = declare_parameter<bool>("flip_y_for_ros", true);

    RCLCPP_INFO(get_logger(),
        "Connecting to UE Lidar @ %s:%d (timeout=%.1fs)",
        host_.c_str(), port_, rpc_timeout_s_);

    // ─── RPC 客户端 ───
    rpc_ = std::make_unique<LidarRpcClient>(
        host_, static_cast<uint16_t>(port_), rpc_timeout_s_);

    if (rpc_->ping())
    {
        RCLCPP_INFO(get_logger(), "RPC ping OK");
    }
    else
    {
        RCLCPP_WARN(get_logger(),
            "RPC ping failed - check UE is running and RpcPort matches");
    }

    auto cfg_result = rpc_->get_lidar_config();
    if (cfg_result.first)
    {
        const auto& cfg = cfg_result.second;
        RCLCPP_INFO(get_logger(),
            "Lidar config: ch=%d vfov=[%.1f,%.1f] pps=%.0f rot=%.1fHz "
            "hfov=[%.1f,%.1f] range=%.1fm",
            cfg.num_channels, cfg.vfov_lower_deg, cfg.vfov_upper_deg,
            cfg.points_per_second, cfg.rotation_freq_hz,
            cfg.hfov_start_deg, cfg.hfov_end_deg, cfg.range_m);
    }

    // ─── ROS 接口 ───
    rclcpp::QoS qos(rclcpp::KeepLast(5));
    qos.reliable();
    qos.durability_volatile();

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(topic_, qos);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // ─── 定时器 ───
    const auto period = std::chrono::duration<double>(
        1.0 / std::max(publish_rate_hz_, 0.1));
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::milliseconds>(period),
        std::bind(&LidarRpcNode::on_timer, this));
}

LidarRpcNode::~LidarRpcNode()
{
    if (rpc_) rpc_->close();
}

void LidarRpcNode::on_timer()
{
    auto raw = rpc_->get_lidar_data();
    if (raw.empty() || raw.size() % 3 != 0)
    {
        return;
    }

    // ─── UE → ROS 坐标转换 ───
    // 点云已经在世界系下 (米); 把整个世界系从 UE 左手系翻到 ROS 右手系
    // 只需翻 Y 的符号。位姿在下面 publish_tf 里做相同处理。
    if (flip_y_for_ros_)
    {
        for (size_t i = 1; i < raw.size(); i += 3)
        {
            raw[i] = -raw[i];
        }
    }

    const rclcpp::Time stamp = now();

    // ─── 发布点云 ───
    // 注意: frame_id = world_frame_id_, 不是 lidar_frame_id_。
    // 服务端发的就是世界系下的绝对坐标, RViz 不应该再乘以 lidar 的 TF。
    auto msg = make_pointcloud2(raw, stamp);
    pub_->publish(msg);

    // ─── 发布 lidar 在 world 下的 TF (仅用于可视化雷达自身姿态) ───
    if (publish_tf_)
    {
        auto pose_result = rpc_->get_lidar_pose();
        if (pose_result.first)
        {
            publish_tf(pose_result.second, stamp);
        }
        // 拿不到位姿就不发 TF — 但这不会影响点云, 点云挂在 world 上独立呈现。
    }

    const int npts = static_cast<int>(raw.size() / 3);
    if (npts != last_npts_)
    {
        RCLCPP_INFO(get_logger(), "Publishing %d points", npts);
        last_npts_ = npts;
    }
}

sensor_msgs::msg::PointCloud2 LidarRpcNode::make_pointcloud2(
    const std::vector<float>& xyz, const rclcpp::Time& stamp) const
{
    sensor_msgs::msg::PointCloud2 msg;
    const uint32_t N = static_cast<uint32_t>(xyz.size() / 3);

    msg.header.stamp = stamp;
    msg.header.frame_id = world_frame_id_;  // ← 关键: 点云挂在 world 上
    msg.height = 1;
    msg.width  = N;
    msg.is_dense = true;
    msg.is_bigendian = false;
    msg.point_step = 12;            // 3 * float32
    msg.row_step = msg.point_step * N;

    sensor_msgs::msg::PointField fx, fy, fz;
    fx.name = "x"; fx.offset = 0; fx.datatype = sensor_msgs::msg::PointField::FLOAT32; fx.count = 1;
    fy.name = "y"; fy.offset = 4; fy.datatype = sensor_msgs::msg::PointField::FLOAT32; fy.count = 1;
    fz.name = "z"; fz.offset = 8; fz.datatype = sensor_msgs::msg::PointField::FLOAT32; fz.count = 1;
    msg.fields = { fx, fy, fz };

    msg.data.resize(msg.row_step);
    std::memcpy(msg.data.data(), xyz.data(), msg.row_step);

    return msg;
}

void LidarRpcNode::publish_tf(const LidarPose& pose, const rclcpp::Time& stamp)
{
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = world_frame_id_;  // ← 父: world
    t.child_frame_id  = lidar_frame_id_;  // ← 子: lidar (描述雷达自身位姿)

    float x = pose.pos[0], y = pose.pos[1], z = pose.pos[2];
    float qw = pose.quat[0], qx = pose.quat[1], qy = pose.quat[2], qz = pose.quat[3];

    if (flip_y_for_ros_)
    {
        // UE → ROS: 沿 Y 平面镜像
        // 位置:   y → -y
        // 四元数: 共轭变换 q' = M q M (M = diag(1,-1,1) 对应的旋转算子)
        //          → 等价于翻转 qx 和 qz 的符号 (qy / qw 保持)
        y = -y;
        qx = -qx;
        qz = -qz;
    }

    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.translation.z = z;
    t.transform.rotation.w = qw;
    t.transform.rotation.x = qx;
    t.transform.rotation.y = qy;
    t.transform.rotation.z = qz;

    tf_broadcaster_->sendTransform(t);
}


int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LidarRpcNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
