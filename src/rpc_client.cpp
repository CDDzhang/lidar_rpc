#include "rpc_client.h"

// rpclib 头文件
#include <rpc/client.h>
#include <rpc/rpc_error.h>

#include <iostream>

LidarRpcClient::LidarRpcClient(const std::string& host, uint16_t port, double timeout_s)
    : host_(host), port_(port), timeout_s_(timeout_s)
{
    connect();
}

LidarRpcClient::~LidarRpcClient() { close(); }

void LidarRpcClient::connect()
{
    client_.reset();
    client_ = std::make_unique<rpc::client>(host_, port_);
    client_->set_timeout(static_cast<int64_t>(timeout_s_ * 1000.0));
}

void LidarRpcClient::close()
{
    if (client_)
    {
        client_.reset();
    }
}

namespace
{
    // 通用重试包装: 第一次失败重连一次再试
    template <typename F>
    auto try_call(LidarRpcClient* self, F&& fn) -> decltype(fn())
    {
        try
        {
            return fn();
        }
        catch (const rpc::rpc_error& e)
        {
            std::cerr << "[rpc_client] rpc_error: " << e.what() << "\n";
        }
        catch (const std::exception& e)
        {
            std::cerr << "[rpc_client] std::exception: " << e.what()
                      << " — reconnecting\n";
            // 通常是 timeout 或断线, 重连后再试一次
            try
            {
                // self 的私有 connect() 走友元会很麻烦, 用 close + 让下一次调用触发重建
                self->close();
            }
            catch (...) {}
        }
        return decltype(fn()){};   // 失败返回默认构造的值
    }
}

bool LidarRpcClient::ping()
{
    if (!client_) connect();
    try
    {
        return client_->call("ping").as<bool>();
    }
    catch (const std::exception& e)
    {
        std::cerr << "[rpc_client] ping failed: " << e.what() << "\n";
        try { connect(); } catch (...) { return false; }
        try { return client_->call("ping").as<bool>(); }
        catch (...) { return false; }
    }
}

std::vector<float> LidarRpcClient::get_lidar_data()
{
    if (!client_) { try { connect(); } catch (...) { return {}; } }
    try
    {
        return client_->call("getLidarData").as<std::vector<float>>();
    }
    catch (const std::exception& e)
    {
        std::cerr << "[rpc_client] getLidarData failed: " << e.what()
                  << " — reconnecting\n";
        try { connect(); } catch (...) { return {}; }
        try { return client_->call("getLidarData").as<std::vector<float>>(); }
        catch (...) { return {}; }
    }
}

    std::pair<bool, LidarPose> LidarRpcClient::get_lidar_pose()
{
    LidarPose p{};
    if (!client_)
    {
        try { connect(); }
        catch (...) { return std::make_pair(false, p); }
    }
    try
    {
        auto v = client_->call("getLidarPose").as<std::vector<float>>();
        if (v.size() != 7)
            return std::make_pair(false, p);
        p.pos[0] = v[0]; p.pos[1] = v[1]; p.pos[2] = v[2];
        p.quat[0] = v[3]; p.quat[1] = v[4]; p.quat[2] = v[5]; p.quat[3] = v[6];
        return std::make_pair(true, p);
    }
    catch (const std::exception& e)
    {
        std::cerr << "[rpc_client] getLidarPose failed: " << e.what() << "\n";
        try { connect(); } catch (...) {}
        return std::make_pair(false, p);
    }
}

    std::pair<bool, LidarConfig> LidarRpcClient::get_lidar_config()
{
    LidarConfig c{};
    if (!client_)
    {
        try { connect(); }
        catch (...) { return std::make_pair(false, c); }
    }
    try
    {
        auto v = client_->call("getLidarConfig").as<std::vector<float>>();
        if (v.size() < 8)
            return std::make_pair(false, c);
        c.num_channels       = static_cast<int>(v[0]);
        c.vfov_upper_deg     = v[1];
        c.vfov_lower_deg     = v[2];
        c.points_per_second  = v[3];
        c.rotation_freq_hz   = v[4];
        c.hfov_start_deg     = v[5];
        c.hfov_end_deg       = v[6];
        c.range_m            = v[7];
        return std::make_pair(true, c);
    }
    catch (const std::exception& e)
    {
        std::cerr << "[rpc_client] getLidarConfig failed: " << e.what() << "\n";
        return std::make_pair(false, c);
    }
}