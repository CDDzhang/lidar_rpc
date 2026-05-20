#pragma once

#include <memory>
#include <string>
#include <vector>
#include <utility>
#include <cstdint>

namespace rpc { class client; }   // 前向声明, 隔离 rpclib 头文件

struct LidarConfig
{
    int   num_channels       = 0;
    float vfov_upper_deg     = 0.f;
    float vfov_lower_deg     = 0.f;
    float points_per_second  = 0.f;
    float rotation_freq_hz   = 0.f;
    float hfov_start_deg     = 0.f;
    float hfov_end_deg       = 0.f;
    float range_m            = 0.f;
};

struct LidarPose
{
    float pos[3];           // x, y, z (米)
    float quat[4];          // w, x, y, z
};

/**
 * UE LidarRpcServer 的 C++ 客户端封装。
 * 内部用 rpclib 实现, 失败一次会自动重连一次再重试。
 */
class LidarRpcClient
{
public:
    LidarRpcClient(const std::string& host, uint16_t port, double timeout_s);
    ~LidarRpcClient();

    bool ping();

    /** 返回交错的 [x0,y0,z0, x1,y1,z1, ...]; 失败或空帧返回空 vector */
    std::vector<float> get_lidar_data();

    /** first=成功标志, second=Pose; 失败时 first=false */
    std::pair<bool, LidarPose>   get_lidar_pose();
    std::pair<bool, LidarConfig> get_lidar_config();

    void close();

private:
    void connect();

    std::string host_;
    uint16_t    port_;
    double      timeout_s_;
    std::unique_ptr<rpc::client> client_;
};