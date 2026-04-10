cmake_minimum_required(VERSION 3.8)
project(mpp_cam_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. 寻找 ROS 2 核心包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)

# 👑 新增：寻找系统底层的 RGA 库
find_library(RGA_LIBRARY rga)
if(NOT RGA_LIBRARY)
  message(FATAL_ERROR "librga not found! 请确保安装了 rockchip rga 库")
endif()

add_executable(mpp_cam_node mpp_cam_node.cpp)

target_include_directories(mpp_cam_node PUBLIC
  ${OpenCV_INCLUDE_DIRS}
  # RGA 的头文件通常在 /usr/include/rga 或系统默认路径
  /usr/include/rga
)

target_link_libraries(mpp_cam_node
  ${OpenCV_LIBS}
  ${RGA_LIBRARY} # 👑 链接 RGA 库
)

ament_target_dependencies(mpp_cam_node rclcpp sensor_msgs cv_bridge)

# 5. 安装规则
install(TARGETS
  mpp_cam_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
