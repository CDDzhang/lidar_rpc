cmake_minimum_required(VERSION 3.5)
project(lidar_rpc)

# C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ─── ROS2 依赖 ───
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)

# ─── rpclib (本地 thirdparty 版本) ───
set(RPCLIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/rpclib)
set(RPCLIB_INCLUDE ${RPCLIB_DIR}/include)
set(RPCLIB_LIB ${RPCLIB_DIR}/lib/librpc.a)

if(NOT EXISTS ${RPCLIB_LIB})
  message(FATAL_ERROR "rpclib static lib not found at ${RPCLIB_LIB}")
endif()

# ─── 可执行文件: 关键! 三个源文件都要列上 ───
add_executable(lidar_rpc_node
        src/lidar_rpc_node.cpp
        src/rpc_client.cpp
)

target_include_directories(lidar_rpc_node PRIVATE
        include
        ${RPCLIB_INCLUDE}
)

ament_target_dependencies(lidar_rpc_node
        rclcpp
        sensor_msgs
        geometry_msgs
        std_msgs
        tf2
        tf2_ros
        tf2_msgs
)

target_link_libraries(lidar_rpc_node
        ${RPCLIB_LIB}
        pthread
)

# ─── 安装 ───
install(TARGETS lidar_rpc_node
        DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
        DESTINATION share/${PROJECT_NAME}
)

ament_package()