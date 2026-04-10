cmake_minimum_required(VERSION 3.8)
project(xvf3800_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# 寻找 libusb
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED libusb-1.0)

add_executable(xvf_control_node src/xvf_control_node.cpp)

target_include_directories(xvf_control_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${LIBUSB_INCLUDE_DIRS}
)

target_link_libraries(xvf_control_node
  ${LIBUSB_LIBRARIES}
)

ament_target_dependencies(xvf_control_node rclcpp std_msgs)

install(TARGETS
  xvf_control_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
