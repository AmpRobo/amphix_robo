cmake_minimum_required(VERSION 3.20)
project(amphix_forge_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(autoware_perception_msgs REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED IMPORTED_TARGET jsoncpp)
pkg_check_modules(MOSQUITTO REQUIRED IMPORTED_TARGET libmosquitto)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(OpenSSL REQUIRED COMPONENTS Crypto)
find_package(ZLIB REQUIRED)
find_package(Threads REQUIRED)

# Protocol, LAN discovery, the MQTT client, the robot model and image compression. Free of any ROS dependency
# so it can be unit tested on its own.
add_library(amphix_forge_bridge_core STATIC
  src/protocol.cpp
  src/discovery.cpp
  src/mqtt_link.cpp
  src/robot_model.cpp
  src/model_publisher.cpp
  src/image_encoder.cpp
)
target_include_directories(amphix_forge_bridge_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
)
target_include_directories(amphix_forge_bridge_core SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(amphix_forge_bridge_core PUBLIC
  PkgConfig::JSONCPP
  PkgConfig::MOSQUITTO
  tinyxml2::tinyxml2
  Threads::Threads
)
target_link_libraries(amphix_forge_bridge_core PRIVATE
  OpenSSL::Crypto
  ZLIB::ZLIB
  opencv_core
  opencv_imgproc
  opencv_imgcodecs
)

add_executable(amphix_forge_bridge
  src/bridge_node.cpp
  src/image_streamer.cpp
)
target_link_libraries(amphix_forge_bridge PRIVATE
  amphix_forge_bridge_core
  ament_index_cpp::ament_index_cpp
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${autoware_perception_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
)

install(
  TARGETS amphix_forge_bridge
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_link_libraries(test_protocol amphix_forge_bridge_core)

  ament_add_gtest(test_discovery test/test_discovery.cpp)
  target_link_libraries(test_discovery amphix_forge_bridge_core)

  ament_add_gtest(test_robot_model test/test_robot_model.cpp)
  target_link_libraries(test_robot_model amphix_forge_bridge_core ZLIB::ZLIB)

  ament_add_gtest(test_image_encoder test/test_image_encoder.cpp)
  target_include_directories(test_image_encoder SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_image_encoder amphix_forge_bridge_core opencv_core opencv_imgcodecs)

  # Start a private mosquitto broker on a free port; skipped when mosquitto is not installed.
  ament_add_gtest(test_mqtt_link test/test_mqtt_link.cpp TIMEOUT 60)
  target_link_libraries(test_mqtt_link amphix_forge_bridge_core)

  ament_add_gtest(test_model_publisher test/test_model_publisher.cpp TIMEOUT 60)
  target_link_libraries(test_model_publisher amphix_forge_bridge_core)

  find_package(ament_lint_auto REQUIRED)
  # This workspace formats with its own .clang-format and carries no per-file
  # copyright blocks, so the ament equivalents would only fight it.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
