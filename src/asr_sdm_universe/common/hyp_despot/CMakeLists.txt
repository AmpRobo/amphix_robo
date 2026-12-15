cmake_minimum_required(VERSION 3.20)
project(hyp_despot LANGUAGES C CXX)

# ---------------------------------------------------------------------------
# CPU / GPU build selection
#
# HYP_DESPOT_CUDA:
#   OFF  (default) CPU-only library, never uses CUDA.
#   AUTO builds the GPU (HyP-DESPOT) solver when a CUDA compiler is found, and
#        the CPU-only library otherwise.
#   ON   requires CUDA and fails without it.
# A CUDA build still runs on machines without a GPU: the planner detects that
# at startup and plans on the CPU.
#   colcon build --packages-select hyp_despot --cmake-args -DHYP_DESPOT_CUDA=AUTO
# ---------------------------------------------------------------------------
set(HYP_DESPOT_CUDA "OFF" CACHE STRING "Build the GPU solver: OFF (CPU only), AUTO or ON")
set_property(CACHE HYP_DESPOT_CUDA PROPERTY STRINGS OFF AUTO ON)
if(NOT HYP_DESPOT_CUDA MATCHES "^(OFF|AUTO|ON)$")
  message(FATAL_ERROR "HYP_DESPOT_CUDA must be OFF, AUTO or ON (got '${HYP_DESPOT_CUDA}').")
endif()

set(HYP_DESPOT_WITH_CUDA OFF)
if(NOT HYP_DESPOT_CUDA STREQUAL "OFF")
  # Let colcon find nvcc when CUDA is installed in the usual place but not on PATH.
  if(NOT DEFINED CMAKE_CUDA_COMPILER AND NOT DEFINED ENV{CUDACXX}
     AND EXISTS /usr/local/cuda/bin/nvcc)
    set(CMAKE_CUDA_COMPILER /usr/local/cuda/bin/nvcc)
  endif()

  include(CheckLanguage)
  check_language(CUDA)
  if(CMAKE_CUDA_COMPILER)
    set(HYP_DESPOT_WITH_CUDA ON)
  elseif(HYP_DESPOT_CUDA STREQUAL "ON")
    message(FATAL_ERROR "HYP_DESPOT_CUDA=ON but no CUDA compiler was found.")
  endif()
endif()

if(HYP_DESPOT_WITH_CUDA)
  # GPU architectures to generate code for. CUDA 13 dropped everything below
  # sm_75, so the upstream sm_60 default no longer works. 75 = Turing,
  # 86 = Ampere desktop, 87 = Jetson Orin, 89 = Ada. Override with
  # -DCMAKE_CUDA_ARCHITECTURES=<list> (or "native" on a machine with a GPU).
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES 75 86 87 89)
  endif()
  enable_language(CUDA)
  find_package(CUDAToolkit REQUIRED)
  message(STATUS "hyp_despot: CUDA ${CMAKE_CUDA_COMPILER_VERSION} found, building the GPU solver "
    "(architectures: ${CMAKE_CUDA_ARCHITECTURES})")
else()
  message(STATUS "hyp_despot: building the CPU-only solver (HYP_DESPOT_CUDA=${HYP_DESPOT_CUDA})")
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(HYP_DESPOT_WITH_CUDA AND NOT CMAKE_CUDA_STANDARD)
  set(CMAKE_CUDA_STANDARD 17)
  set(CMAKE_CUDA_STANDARD_REQUIRED ON)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)

option(HYP_DESPOT_BUILD_EXAMPLES
  "Build the upstream example planners (multi-agent RockSample, unknown navigation; need CUDA)" OFF)

# ---------------------------------------------------------------------------
# Sources
# ---------------------------------------------------------------------------
# Host code, built in both modes.
set(HYP_DESPOT_CPU_SOURCES
  src/interface/pomdp.cpp
  src/interface/world.cpp
  src/interface/belief.cpp
  src/interface/lower_bound.cpp
  src/interface/upper_bound.cpp
  src/interface/default_policy.cpp
  src/interface/policy_graph.cpp
  src/core/particle_belief.cpp
  src/core/globals.cpp
  src/core/builtin_lower_bounds.cpp
  src/core/mdp.cpp
  src/core/node.cpp
  src/core/builtin_policy.cpp
  src/core/builtin_policygraph.cpp
  src/core/pomdp_world.cpp
  src/core/solver.cpp
  src/core/builtin_upper_bounds.cpp
  src/logger.cpp
  src/planner.cpp
  src/evaluator.cpp
  src/pomdpx/parser/function.cpp
  src/pomdpx/parser/parser.cpp
  src/pomdpx/parser/variable.cpp
  src/pomdpx/pomdpx.cpp
  src/random_streams.cpp
  src/plannerbase.cpp
  src/solver/aems.cpp
  src/solver/despot.cpp
  src/solver/pomcp.cpp
  src/solver/baseline_solver.cpp
  src/solver/hyp_despot_exploration.cpp
  src/GPUcore/shared_node.cpp
  src/util/coord.cpp
  src/util/dirichlet.cpp
  src/util/exec_tracker.cpp
  src/util/floor.cpp
  src/util/gamma.cpp
  src/util/logging.cpp
  src/util/random.cpp
  src/util/seeds.cpp
  src/util/util.cpp
  src/util/tinyxml/tinystr.cpp
  src/util/tinyxml/tinyxml.cpp
  src/util/tinyxml/tinyxmlerror.cpp
  src/util/tinyxml/tinyxmlparser.cpp
)

# CUDA files whose host parts the CPU code needs. Their CUDA-only code is
# guarded by __CUDACC__, so without CUDA they are compiled as plain C++.
set(HYP_DESPOT_MIXED_SOURCES
  src/GPUcore/thread_globals.cu
  src/GPUcore/GPUnode.cu
)

# GPU solver (HyP-DESPOT), CUDA builds only.
set(HYP_DESPOT_CUDA_SOURCES
  src/Parallel_planner.cu
  src/GPUinterface/GPUdefault_policy.cu
  src/GPUinterface/GPUpomdp.cu
  src/GPUinterface/GPUlower_bound.cu
  src/GPUinterface/GPUupper_bound.cu
  src/GPUcore/GPUbuiltin_lower_bound.cu
  src/GPUcore/GPUbuiltin_policy.cu
  src/GPUcore/GPUpolicy_graph.cu
  src/GPUcore/GPUbuiltin_upper_bound.cu
  src/GPUcore/GPUconfig.cu
  src/GPUcore/GPUhistory.cu
  src/GPUcore/GPUglobals.cu
  src/GPUutil/GPUmemorypool.cu
  src/GPUutil/GPUseeds.cu
  src/GPUutil/GPUutil.cu
  src/GPUutil/GPUcoord.cu
  src/GPUutil/GPUrandom.cu
  src/GPUrandom_streams.cu
  src/solver/Hyp_despot.cu
)

if(HYP_DESPOT_WITH_CUDA)
  set(HYP_DESPOT_SOURCES
    ${HYP_DESPOT_CPU_SOURCES} ${HYP_DESPOT_MIXED_SOURCES} ${HYP_DESPOT_CUDA_SOURCES})
else()
  set_source_files_properties(${HYP_DESPOT_MIXED_SOURCES} PROPERTIES LANGUAGE CXX)
  set(HYP_DESPOT_SOURCES
    ${HYP_DESPOT_CPU_SOURCES} ${HYP_DESPOT_MIXED_SOURCES} src/cpu_only/gpu_stubs.cpp)
endif()

# ---------------------------------------------------------------------------
# hyp_despot library
#
# CUDA builds use relocatable device code: user POMDP models provide __device__
# functions that the solver kernels call, so the final device link happens in
# the consuming executable (which must enable CUDA_SEPARABLE_COMPILATION).
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME} STATIC ${HYP_DESPOT_SOURCES})
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC Threads::Threads)

if(HYP_DESPOT_WITH_CUDA)
  set_target_properties(${PROJECT_NAME} PROPERTIES CUDA_SEPARABLE_COMPILATION ON)
  target_link_libraries(${PROJECT_NAME} PUBLIC CUDA::cudart)
  target_compile_definitions(${PROJECT_NAME} PUBLIC HYP_DESPOT_WITH_CUDA=1)
else()
  target_compile_definitions(${PROJECT_NAME} PUBLIC HYP_DESPOT_WITH_CUDA=0)
endif()

# Legacy code base: keep the build output readable.
target_compile_options(${PROJECT_NAME} PRIVATE
  $<$<COMPILE_LANGUAGE:CXX>:-w>
  $<$<COMPILE_LANGUAGE:CUDA>:-w>
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include/${PROJECT_NAME}
)

if(HYP_DESPOT_BUILD_EXAMPLES)
  if(HYP_DESPOT_WITH_CUDA)
    add_subdirectory(examples)
  else()
    message(WARNING "hyp_despot: the examples need CUDA (GPU models); skipping them.")
  endif()
endif()

if(BUILD_TESTING)
  # CPU-only Tiger POMDP solved with DESPOT; runs in both build modes.
  add_executable(${PROJECT_NAME}_tiger_smoke test/tiger_smoke.cpp)
  target_link_libraries(${PROJECT_NAME}_tiger_smoke PRIVATE ${PROJECT_NAME})
  if(HYP_DESPOT_WITH_CUDA)
    set_target_properties(${PROJECT_NAME}_tiger_smoke PROPERTIES
      CUDA_RESOLVE_DEVICE_SYMBOLS ON
      LINKER_LANGUAGE CUDA)
  endif()

  find_package(ament_cmake_test REQUIRED)
  ament_add_test(${PROJECT_NAME}_tiger_smoke
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "$<TARGET_FILE:${PROJECT_NAME}_tiger_smoke>"
    TIMEOUT 120
  )
endif()

# Tell consumers which flavour they got: find_package(hyp_despot) sets
# hyp_despot_WITH_CUDA to ON (GPU solver) or OFF (CPU-only), so packages with
# GPU models can check it before enabling CUDA and compiling their Dvc_* code.
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/hyp_despot-extras.cmake"
  "set(hyp_despot_WITH_CUDA ${HYP_DESPOT_WITH_CUDA})\n")

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include/${PROJECT_NAME})
ament_export_dependencies(Threads)
if(HYP_DESPOT_WITH_CUDA)
  ament_export_dependencies(CUDAToolkit)
endif()

ament_package(CONFIG_EXTRAS "${CMAKE_CURRENT_BINARY_DIR}/hyp_despot-extras.cmake")
