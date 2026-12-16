cmake_minimum_required(VERSION 3.5)
project(ros_to_tcp)

# C++ 표준 설정
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 메시지/서비스 의존성
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
# Janus 송출용 이미지 토픽을 받기 위해 sensor_msgs/Image를 사용합니다.
find_package(sensor_msgs REQUIRED)
# ROS image message를 OpenCV cv::Mat으로 변환하기 위해 cv_bridge를 사용합니다.
find_package(cv_bridge REQUIRED)
# OpenCV VideoWriter를 통해 GStreamer pipeline으로 frame을 밀어 넣습니다.
find_package(OpenCV REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

#######################################################
## include 및 빌드 설정
#######################################################


add_executable(${PROJECT_NAME}_node
  src/ros_to_tcp_node.cpp
  src/ros_to_tcp_bridge.cpp
  src/navigationTelemetry.cpp
  src/robotStatus.cpp
)

target_include_directories(${PROJECT_NAME}_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${JSONCPP_INCLUDE_DIRS}
)

ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  std_msgs
  nav_msgs
  geometry_msgs
  action_msgs
  # sensor_msgs/cv_bridge는 ROS image topic -> OpenCV frame 변환에 필요합니다.
  sensor_msgs
  cv_bridge
  tf2
  tf2_ros
  tf2_geometry_msgs
  visualization_msgs
  ament_index_cpp
)

target_link_libraries(${PROJECT_NAME}_node
  ${JSONCPP_LIBRARIES}
  # OpenCV_LIBS 안에 videoio/imgproc 등이 포함되며,
  # cv::VideoWriter와 cv::resize 사용에 필요합니다.
  ${OpenCV_LIBS}
  pthread
)

target_link_directories(${PROJECT_NAME}_node PUBLIC
  ${JSONCPP_LIBRARY_DIRS}
)


#######################################################
## 설치 설정
#######################################################

install(TARGETS ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(FILES src/config.json
  DESTINATION share/${PROJECT_NAME}
)

#######################################################
## 패키지 선언
#######################################################

ament_package()
