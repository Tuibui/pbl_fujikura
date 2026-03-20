cmake_minimum_required(VERSION 3.8)
project(detect_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)

find_package(PkgConfig REQUIRED)
pkg_check_modules(GST REQUIRED
  gstreamer-1.0
  gstreamer-video-1.0
  gstreamer-app-1.0
)

include_directories(
  include
  ${GST_INCLUDE_DIRS}
)

add_executable(detect_node src/detect_node.cpp)
ament_target_dependencies(detect_node rclcpp std_msgs)

target_link_libraries(detect_node
  ${OpenCV_LIBS}
  ${GST_LIBRARIES}
  Boost::system
)

add_executable(serial_bridge_node src/serial_bridge_node.cpp)
ament_target_dependencies(serial_bridge_node rclcpp std_msgs)

install(TARGETS
  detect_node
  serial_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

ament_package()
