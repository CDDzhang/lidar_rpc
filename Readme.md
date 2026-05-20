# UE Lidar → ROS2 Bridge (Foxy + C++)

把 UE5 的 `LidarRpcServer` 数据桥接到 ROS2 Foxy, 在 RViz2 中可视化。

## 系统要求

- Ubuntu 20.04
- ROS2 Foxy
- rpclib (msgpack-rpc 客户端)

## 安装 rpclib

UE 那边用的就是 rpclib, 客户端用同一个库最稳:

```bash
git clone https://github.com/rpclib/rpclib.git
cd rpclib
mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j$(nproc)
sudo make install
sudo ldconfig
```

## ROS 依赖

```bash
source /opt/ros/foxy/setup.bash
sudo apt install ros-foxy-rviz2 ros-foxy-tf2-ros ros-foxy-tf2
```

## 编译

```bash
cd ue_lidar_ws
colcon build --symlink-install
source install/setup.bash
```

## 网络配置 (远程 UE)

### UE 端 (Windows / 另一台 Linux)

1. 防火墙放行 41452 入站 TCP
2. 确认 UE 运行后能从外部 telnet:
```bash
   # 在 ROS 这台机器上
   telnet <UE机器IP> 41452
```
能连上就 OK (按 Ctrl+] 然后 quit 退出)

### ROS2 端

修改 `config/lidar_params.yaml` 里的 `host` 字段为 UE 机器 IP, 或者通过 launch 参数:

```bash
ros2 launch lidar_rpc lidar_rviz.launch.py host:=192.168.1.100
```

## 运行

```bash
# 用 yaml 配置的默认 IP
ros2 launch lidar_rpc lidar_rviz.launch.py

# 临时指定 IP
ros2 launch ue_lidar_bridge lidar_rviz.launch.py host:=192.168.1.100 port:=41452

# 不要 RViz, 只跑桥接
ros2 launch ue_lidar_bridge lidar_rviz.launch.py rviz:=false
```

## 调试

```bash
# 检查发布频率
ros2 topic hz /lidar/points

# 看一帧数据
ros2 topic echo /lidar/points --once | head -50

# 看 TF 树
ros2 run tf2_tools view_frames
evince frames.pdf
```

## 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `host` | `192.168.1.100` | UE 主机 IP |
| `port` | `41452` | UE RPC 端口 |
| `publish_rate_hz` | `20.0` | ROS 发布频率 |
| `rpc_timeout_s` | `2.0` | 单次 RPC 超时 |
| `frame_id` | `lidar` | 点云 frame |
| `parent_frame_id` | `map` | TF 父 frame |
| `flip_y_for_ros` | `true` | UE 左手系 → ROS 右手系 |
