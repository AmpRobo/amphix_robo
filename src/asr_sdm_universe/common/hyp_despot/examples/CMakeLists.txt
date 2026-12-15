# Upstream HyP-DESPOT example planners. Each one links the static hyp_despot
# library and performs the CUDA device link itself.

function(hyp_despot_add_example name)
  cmake_parse_arguments(ARG "" "" "SOURCES;INCLUDES" ${ARGN})
  add_executable(${name} ${ARG_SOURCES})
  target_include_directories(${name} PRIVATE ${ARG_INCLUDES})
  target_link_libraries(${name} PRIVATE ${PROJECT_NAME})
  target_compile_options(${name} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-w>
    $<$<COMPILE_LANGUAGE:CUDA>:-w>
  )
  set_target_properties(${name} PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    CUDA_SEPARABLE_COMPILATION ON
    CUDA_RESOLVE_DEVICE_SYMBOLS ON
  )
  install(TARGETS ${name} RUNTIME DESTINATION lib/${PROJECT_NAME})
endfunction()

hyp_despot_add_example(hyp_despot_mars
  SOURCES
    ma_rock_sample/ma_rock_sample/main.cu
    ma_rock_sample/ma_rock_sample/ma_rock_sample.cpp
    ma_rock_sample/base/base_ma_rock_sample.cpp
    ma_rock_sample/GPU_MA_RS/GPU_base_ma_rock_sample.cu
    ma_rock_sample/GPU_MA_RS/GPU_ma_rock_sample.cu
  INCLUDES
    ${CMAKE_CURRENT_SOURCE_DIR}/ma_rock_sample
    ${CMAKE_CURRENT_SOURCE_DIR}/ma_rock_sample/GPU_MA_RS
    ${CMAKE_CURRENT_SOURCE_DIR}/ma_rock_sample/ma_rock_sample
    ${CMAKE_CURRENT_SOURCE_DIR}/ma_rock_sample/base
)

hyp_despot_add_example(hyp_despot_unknav
  SOURCES
    unknown_navigation/Unc_Navigation/main.cu
    unknown_navigation/Unc_Navigation/UncNavigation.cpp
    unknown_navigation/base/base_unc_navigation.cpp
    unknown_navigation/GPU_Unk_nav/GPU_base_unc_navigation.cu
    unknown_navigation/GPU_Unk_nav/GPU_UncNavigation.cu
  INCLUDES
    ${CMAKE_CURRENT_SOURCE_DIR}/unknown_navigation
    ${CMAKE_CURRENT_SOURCE_DIR}/unknown_navigation/base
    ${CMAKE_CURRENT_SOURCE_DIR}/unknown_navigation/GPU_Unk_nav
    ${CMAKE_CURRENT_SOURCE_DIR}/unknown_navigation/Unc_Navigation
)
