cmake_minimum_required(VERSION 3.20)
project(asr_sdm_body_model LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# Called in the planning cycles of its users, which are not usable unoptimized either.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(asr_sdm_body_model STATIC src/body_model.cpp)
set_target_properties(asr_sdm_body_model PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(asr_sdm_body_model PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)
target_link_libraries(asr_sdm_body_model PUBLIC Eigen3::Eigen)

install(TARGETS asr_sdm_body_model
  EXPORT asr_sdm_body_modelTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(asr_sdm_body_modelTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(asr_sdm_head_following_control REQUIRED)
  ament_add_gtest(test_body_model test/test_body_model.cpp)
  target_link_libraries(test_body_model
    asr_sdm_body_model
    asr_sdm_head_following_control::front_unit_following_controller_3d_core
  )
endif()

ament_package()
