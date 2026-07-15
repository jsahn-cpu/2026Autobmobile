cmake_minimum_required(VERSION 3.8)
project(automobile_sensors)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -O2)
endif()

set(CMAKE_CXX_STANDARD 17)

# ── 공통 의존성 ──────────────────────────────────────────────────
find_package(ament_cmake  REQUIRED)
find_package(rclcpp       REQUIRED)
find_package(sensor_msgs  REQUIRED)
find_package(std_msgs     REQUIRED)
find_package(cv_bridge    REQUIRED)
find_package(OpenCV       REQUIRED)

include_directories(include)

# ── 헬퍼 매크로 ─────────────────────────────────────────────────
# 단일 cpp → 실행파일 + 설치
macro(add_sensor_node target src)
  add_executable(${target} ${src})
  ament_target_dependencies(${target} rclcpp sensor_msgs std_msgs)
  install(TARGETS ${target} DESTINATION lib/${PROJECT_NAME})
endmacro()

# ── 카메라 노드 (OpenCV + cv_bridge) ────────────────────────────
foreach(cam front rear)
  add_executable(camera_${cam}_node src/camera_${cam}_node.cpp)
  ament_target_dependencies(camera_${cam}_node
    rclcpp sensor_msgs std_msgs cv_bridge OpenCV)
  install(TARGETS camera_${cam}_node DESTINATION lib/${PROJECT_NAME})
endforeach()

# ── Arduino 브릿지 ───────────────────────────────────────────────
add_sensor_node(arduino_bridge_node src/arduino_bridge_node.cpp)

# ── 초음파 6채널 ─────────────────────────────────────────────────
foreach(us
    front_left front_center front_right
    rear_left  rear_center  rear_right)
  add_sensor_node(ultrasonic_${us}_node src/ultrasonic_${us}_node.cpp)
endforeach()

# ── 모터 3채널 ───────────────────────────────────────────────────
foreach(mot left right)
  add_sensor_node(motor_${mot}_node src/motor_${mot}_node.cpp)
endforeach()

# 조향 모터는 별도 구현이므로 직접 등록
add_sensor_node(motor_steering_node src/motor_steering_node.cpp)

# ── RPLiDAR SDK (있을 때만 빌드) ────────────────────────────────
# SDK: git clone https://github.com/Slamtec/rplidar_sdk ~/rplidar_sdk && make
# 빌드: cmake .. -DRPLIDAR_SDK_PATH=~/rplidar_sdk
set(RPLIDAR_SDK_PATH "$ENV{HOME}/rplidar_sdk"
    CACHE PATH "SLAMTEC RPLiDAR SDK 루트 경로")

if(EXISTS "${RPLIDAR_SDK_PATH}/sdk/include/rplidar.h")
  message(STATUS "RPLiDAR SDK 발견: ${RPLIDAR_SDK_PATH}")
  add_executable(lidar_node src/lidar_node.cpp)
  target_include_directories(lidar_node PRIVATE
    ${RPLIDAR_SDK_PATH}/sdk/include
    ${RPLIDAR_SDK_PATH}/sdk/include/hal)
  target_link_directories(lidar_node PRIVATE
    ${RPLIDAR_SDK_PATH}/output/Linux/Release)
  target_link_libraries(lidar_node rplidar_sdk pthread)
  ament_target_dependencies(lidar_node rclcpp sensor_msgs)
  install(TARGETS lidar_node DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING
    "RPLiDAR SDK 미발견 → lidar_node 빌드 스킵.\n"
    "  cmake .. -DRPLIDAR_SDK_PATH=<경로>  로 지정하세요.")
endif()

# ── launch 파일 설치 ─────────────────────────────────────────────
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch)

ament_package()
