cmake_minimum_required(VERSION 3.8)
project(asr_sdm_trajectory_optimizer)

if(NOT CMAKE_CXX_STANDARD)
  # asr_sdm_lbfgs_solver requires C++17.
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -O3 -g")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(asr_sdm_esdf_map REQUIRED)
find_package(asr_sdm_lbfgs_solver REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/bspline_optimizer.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  asr_sdm_lbfgs_solver
)

# NOTE:
# asr_sdm_esdf_map currently exports a broken imported target
# (asr_sdm_esdf_map::obj_generator). Using ament_target_dependencies() for it
# triggers a CMake error even though this library only needs headers.
if(DEFINED asr_sdm_esdf_map_INCLUDE_DIRS)
  target_include_directories(${PROJECT_NAME} PUBLIC ${asr_sdm_esdf_map_INCLUDE_DIRS})
endif()

if(TARGET Eigen3::Eigen)
  target_link_libraries(${PROJECT_NAME} Eigen3::Eigen)
else()
  target_include_directories(${PROJECT_NAME} PUBLIC ${EIGEN3_INCLUDE_DIR})
endif()

target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBS})

# The quintic Hermite trajectory and its space-time optimizer need neither the
# ESDF map nor OpenCV, so they form a library of their own that tests can link
# without the planning stack. Downstream packages get it through the exported
# targets together with ${PROJECT_NAME}.
add_library(asr_sdm_hermite_optimizer SHARED
  src/quintic_hermite_traj.cpp
  src/hermite_optimizer.cpp
)

target_include_directories(asr_sdm_hermite_optimizer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(asr_sdm_hermite_optimizer
  rclcpp
  asr_sdm_lbfgs_solver
)

if(TARGET Eigen3::Eigen)
  target_link_libraries(asr_sdm_hermite_optimizer Eigen3::Eigen)
else()
  target_include_directories(asr_sdm_hermite_optimizer PUBLIC ${EIGEN3_INCLUDE_DIR})
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hermite_optimizer test/test_hermite_optimizer.cpp)
  target_link_libraries(test_hermite_optimizer asr_sdm_hermite_optimizer)
endif()

install(TARGETS ${PROJECT_NAME} asr_sdm_hermite_optimizer
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(rclcpp asr_sdm_esdf_map asr_sdm_lbfgs_solver)

ament_package()
