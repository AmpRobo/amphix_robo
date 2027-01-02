cmake_minimum_required(VERSION 3.20)
project(asr_sdm_robot_layout LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(urdfdom REQUIRED)

add_library(asr_sdm_robot_layout STATIC
  src/robot_layout.cpp
  src/robot_layout_subscription.cpp
)
set_target_properties(asr_sdm_robot_layout PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(asr_sdm_robot_layout PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)
target_link_libraries(asr_sdm_robot_layout PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  urdfdom::urdfdom_model
)

install(TARGETS asr_sdm_robot_layout
  EXPORT asr_sdm_robot_layoutTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(asr_sdm_robot_layoutTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp std_msgs urdfdom)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_robot_layout test/test_robot_layout.cpp)
  target_link_libraries(test_robot_layout asr_sdm_robot_layout)
  ament_add_gtest(test_robot_layout_subscription test/test_robot_layout_subscription.cpp)
  target_link_libraries(test_robot_layout_subscription asr_sdm_robot_layout)
endif()

ament_package()
