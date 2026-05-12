cmake_minimum_required(VERSION 3.8)
project(kinect)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ROS2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(OpenCV REQUIRED)

# ImiSDK
set(IMISDK_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/ImiSDK-Linux-1.8.1)

if(NOT EXISTS ${IMISDK_ROOT})
  message(FATAL_ERROR "ImiSDK not found at: ${IMISDK_ROOT}")
endif()

# Includes
include_directories(
  include
  ${IMISDK_ROOT}/include
  ${IMISDK_ROOT}/Examples/src/Common
  ${OpenCV_INCLUDE_DIRS}
)

# Libraries path
link_directories(${IMISDK_ROOT}/libs)

# ImiSDK libs
set(IMI_LIBS
  ImiCamera
  iminect
  ImiSkeletonAdapter2
  imisensor
  imilog
  1180Driver
  3000Driver
  OpenNI2
)

# =========================
# RGBD NODE
# =========================
add_executable(imi_rgbd_node src/imi_rgbd_node.cpp)

ament_target_dependencies(imi_rgbd_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
  camera_info_manager
)

target_link_libraries(imi_rgbd_node
  ${OpenCV_LIBRARIES}
  ${IMI_LIBS}
)

target_include_directories(imi_rgbd_node PRIVATE
  ${IMISDK_ROOT}/include
  ${OpenCV_INCLUDE_DIRS}
)

# =========================
# RGB NODE
# =========================
add_executable(imi_rgb_node src/imi_rgb_node.cpp)

ament_target_dependencies(imi_rgb_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
  camera_info_manager
)

target_link_libraries(imi_rgb_node
  ${OpenCV_LIBRARIES}
  ${IMI_LIBS}
)

target_include_directories(imi_rgb_node PRIVATE
  ${IMISDK_ROOT}/include
  ${OpenCV_INCLUDE_DIRS}
)

# =========================
# DEPTH NODE
# =========================
add_executable(imi_depth_node src/imi_depth_node.cpp)

ament_target_dependencies(imi_depth_node
  rclcpp
  sensor_msgs
  std_msgs
)

target_link_libraries(imi_depth_node
  ${IMI_LIBS}
)

target_include_directories(imi_depth_node PRIVATE
  ${IMISDK_ROOT}/include
)

# =========================
# CAMERA RGB NODE
# =========================
add_executable(imi_cam_node src/imi_cam_node.cpp)

ament_target_dependencies(imi_cam_node
  rclcpp
  sensor_msgs
  std_msgs
)

target_link_libraries(imi_cam_node
  ${IMI_LIBS}
)

target_include_directories(imi_cam_node PRIVATE
  ${IMISDK_ROOT}/include
)

# =========================
# KINECT NODE (SEU PRINCIPAL)
# =========================
add_executable(imi_kinect_node src/imi_kinect_node.cpp)

ament_target_dependencies(imi_kinect_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
  camera_info_manager
)

target_link_libraries(imi_kinect_node
  ${OpenCV_LIBRARIES}
  ${IMI_LIBS}
)

target_include_directories(imi_kinect_node PRIVATE
  ${IMISDK_ROOT}/include
  ${OpenCV_INCLUDE_DIRS}
)

# =========================
# INSTALL
# =========================
install(TARGETS
  imi_rgb_node
  imi_depth_node
  imi_kinect_node
  imi_rgbd_node
  imi_cam_node
  DESTINATION lib/${PROJECT_NAME}
)

# Launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

# Package
install(FILES
  package.xml
  DESTINATION share/${PROJECT_NAME}
)

# Export
ament_export_dependencies(
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
  camera_info_manager
)

ament_package()