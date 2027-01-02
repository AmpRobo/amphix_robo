cmake_minimum_required(VERSION 3.20)
project(amphix_behavior_planner LANGUAGES C CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# The search runs against the clock. Unoptimized, the model is 20 to 100 times slower, and the
# robot hesitates where it could go first.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(asr_sdm_planning_msgs REQUIRED)
find_package(autoware_perception_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(asr_sdm_body_model REQUIRED)
find_package(asr_sdm_robot_layout REQUIRED)
find_package(hyp_despot REQUIRED)

# The model runs on the CPU only. A CUDA build of hyp_despot still carries relocatable device
# code, which has to be device-linked into every executable (see the hyp_despot README).
if(hyp_despot_WITH_CUDA)
  # Same nvcc lookup as hyp_despot: CUDA in the usual place but not on PATH.
  if(NOT DEFINED CMAKE_CUDA_COMPILER
    AND NOT DEFINED ENV{CUDACXX}
    AND EXISTS /usr/local/cuda/bin/nvcc)
    set(CMAKE_CUDA_COMPILER /usr/local/cuda/bin/nvcc)
  endif()
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    # Same default as hyp_despot; the device link needs the architectures it was built for.
    set(CMAKE_CUDA_ARCHITECTURES "75;86;87;89")
  endif()
  enable_language(CUDA)
  message(STATUS "amphix_behavior_planner: hyp_despot was built with CUDA, device-linking "
    "executables (architectures: ${CMAKE_CUDA_ARCHITECTURES})")
endif()

function(amphix_behavior_planner_link_solver target)
  if(hyp_despot_WITH_CUDA)
    set_target_properties(${target} PROPERTIES
      CUDA_RESOLVE_DEVICE_SYMBOLS ON
      LINKER_LANGUAGE CUDA)
  endif()
endfunction()

# POMDP model, intention belief and planner. No ROS dependency, so it can be tested on its own.
add_library(amphix_behavior_planner_core STATIC
  src/reference_path.cpp
  src/body_prediction.cpp
  src/velocity_pomdp.cpp
  src/intention_belief.cpp
  src/behavior_planner.cpp
  src/detour_planner.cpp
)
target_include_directories(amphix_behavior_planner_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
)
target_link_libraries(amphix_behavior_planner_core PUBLIC
  hyp_despot::hyp_despot
  Eigen3::Eigen
  asr_sdm_body_model::asr_sdm_body_model
)

add_executable(behavior_planner_node src/behavior_planner_node.cpp)
target_link_libraries(behavior_planner_node PRIVATE
  amphix_behavior_planner_core
  asr_sdm_robot_layout::asr_sdm_robot_layout
  ${asr_sdm_planning_msgs_TARGETS}
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${autoware_perception_msgs_TARGETS}
)
amphix_behavior_planner_link_solver(behavior_planner_node)

install(
  TARGETS behavior_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/fake_objects_publisher.py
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

  ament_add_gtest(test_reference_path test/test_reference_path.cpp)
  target_link_libraries(test_reference_path amphix_behavior_planner_core)
  amphix_behavior_planner_link_solver(test_reference_path)

  ament_add_gtest(test_velocity_pomdp test/test_velocity_pomdp.cpp)
  target_link_libraries(test_velocity_pomdp amphix_behavior_planner_core)
  amphix_behavior_planner_link_solver(test_velocity_pomdp)

  ament_add_gtest(test_intention_belief test/test_intention_belief.cpp)
  target_link_libraries(test_intention_belief amphix_behavior_planner_core)
  amphix_behavior_planner_link_solver(test_intention_belief)

  ament_add_gtest(test_detour_planner test/test_detour_planner.cpp)
  target_link_libraries(test_detour_planner amphix_behavior_planner_core)
  amphix_behavior_planner_link_solver(test_detour_planner)

  # Runs the HyP-DESPOT search on a few scenarios (about 0.2 s each).
  ament_add_gtest(test_behavior_planner test/test_behavior_planner.cpp TIMEOUT 120)
  target_link_libraries(test_behavior_planner amphix_behavior_planner_core)
  amphix_behavior_planner_link_solver(test_behavior_planner)

  find_package(ament_lint_auto REQUIRED)
  # This workspace formats with its own .clang-format and carries no per-file
  # copyright blocks, so the ament equivalents would only fight it.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
