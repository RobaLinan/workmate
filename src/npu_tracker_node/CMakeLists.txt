cmake_minimum_required(VERSION 3.8) # ROS 2 推荐 3.8 以上
project(npu_tracker_node)

# 1. 强制使用 C++14 或 C++17 (ROS 2 Humble 需要 C++17)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# ==========================================
# 👑 2. 引入 ROS 2 Ament 编译体系 (你之前漏掉的核心)
# ==========================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 自定义消息：人脸识别结果（/face_recognition）
rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/FaceRecognition.msg"
    DEPENDENCIES std_msgs
)

# ==========================================
# 3. 引入第三方依赖
# ==========================================
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)

# 引入 RKNN 的底层工具库
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/ 3rdparty.out)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/utils/ utils.out)

# ==========================================
# 4. 声明你的节点可执行文件
# ==========================================
file(GLOB SRCS ${CMAKE_CURRENT_SOURCE_DIR}/*.cc)

# 注意：目标名不能叫 ${PROJECT_NAME}，与 rosidl_generate_interfaces 生成的接口目标重名；
# 用 OUTPUT_NAME 保持可执行文件名仍为 npu_tracker_node（ros2 run/launch 不变）
add_executable(npu_tracker_node_exe
    npu_tracker_node.cpp
    postprocess.cc
    rknpu2/yolov5.cc
)
set_target_properties(npu_tracker_node_exe PROPERTIES OUTPUT_NAME npu_tracker_node)

# 包含头文件目录
target_include_directories(npu_tracker_node_exe PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${LIBRKNNRT_INCLUDES}
)

# ==========================================
# 5. 链接所有库 (RKNN、OpenCV、ROS 2)
# ==========================================
target_link_libraries(npu_tracker_node_exe
    imageutils
    fileutils
    imagedrawing
    dl
    /usr/lib/librknnrt.so
    ${OpenCV_LIBS}
    Threads::Threads
)

# 👑 绑定 ROS 2 依赖
ament_target_dependencies(npu_tracker_node_exe
    rclcpp
    sensor_msgs
	std_msgs
	cv_bridge
	ament_index_cpp
)

# ==========================================
# 4.6 人脸检测节点（RetinaFace，NPU，5 点关键点）
#     使用 rknn_api 2.5 头文件（face_retina/rknn25_include），与 2.5 运行时匹配
# ==========================================
add_executable(face_retina_node
    face_retina_node.cpp
    face_retina/retinaface.cc
    face_retina/arcface.cc
    face_retina/face_align.cc
    face_retina/face_gallery.cc
    face_retina/face_pending.cc
    face_retina/face_events.cc
)

target_include_directories(face_retina_node PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/utils
    ${CMAKE_CURRENT_SOURCE_DIR}/face_retina
    ${CMAKE_CURRENT_SOURCE_DIR}/face_retina/rknn25_include
)

target_link_libraries(face_retina_node
    imageutils
    fileutils
    /usr/lib/librknnrt.so
    dl
    ${OpenCV_LIBS}
    Threads::Threads
)

# imageutils 静态链接了 3rdparty libturbojpeg.a，其 jpeg_* 符号不能导出到动态符号表，
# 否则会遮蔽系统 libjpeg.so.8，导致 OpenCV 的 cv::imwrite() 在 jpeg_CreateCompress 崩溃
# （--exclude-libs,ALL：静态库符号全部隐藏，仅可执行内部使用）
target_link_options(face_retina_node PRIVATE -Wl,--exclude-libs,ALL)

ament_target_dependencies(face_retina_node
    rclcpp
    sensor_msgs
    std_msgs
    cv_bridge
    ament_index_cpp
)

# 人脸识别消息类型支持（npu_tracker_node/msg/FaceRecognition）
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(face_retina_node "${cpp_typesupport_target}")

# ==========================================
# 6. 👑 ROS 2 专属安装规则 (Install Rules)
# ==========================================
# 必须把可执行文件安装到 ROS 2 的环境目录 (lib/包名) 下，ros2 run 才能找到！
install(TARGETS npu_tracker_node_exe face_retina_node
  DESTINATION lib/${PROJECT_NAME}
)

# 把你的模型文件安装到 ROS 2 的共享数据目录 (share/包名) 下
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/model/
  DESTINATION share/${PROJECT_NAME}/model
)
file(GLOB RKNN_FILES "${CMAKE_CURRENT_SOURCE_DIR}/model/*.rknn")
install(FILES ${RKNN_FILES} 
  DESTINATION share/${PROJECT_NAME}
)

# ==========================================
# 7. 收尾：声明这是一个 Ament 包
# ==========================================
ament_export_dependencies(rosidl_default_runtime)

ament_package()
