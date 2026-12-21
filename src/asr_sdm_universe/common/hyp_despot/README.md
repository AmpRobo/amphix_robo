# hyp_despot

ROS 2 (ament_cmake) packaging of [HyP-DESPOT](https://github.com/AdaCompNUS/HyP-DESPOT),
a hybrid CPU/GPU parallel online POMDP planner built on
[DESPOT](https://github.com/AdaCompNUS/despot). This is a plain C++/CUDA library
with no nodes, messages, or rclcpp dependency. CUDA is optional and off by default:
the default build is the CPU DESPOT solver.

> Cai, P., Luo, Y., Hsu, D. and Lee, W.S., *HyP-DESPOT: A Hybrid Parallel Algorithm
> for Online Planning under Uncertainty*. RSS 2018.

Imported from upstream commit `5ce81f0` (2024-01-04).

## CPU / GPU selection

The `HYP_DESPOT_CUDA` CMake option picks the build. **The default is `OFF`: CPU only.**

- **`OFF` (default)**: a CPU-only library that never uses CUDA. It includes the CPU solvers
  (DESPOT, POMCP, AEMS) and the multi-threaded CPU tree search. Requesting GPU mode
  (`--GPU 1` or `Globals::config.useGPU`) prints a warning and plans on the CPU.
- **`AUTO`**: looks for a CUDA compiler (`nvcc` on `PATH`, `CUDACXX`, or
  `/usr/local/cuda/bin/nvcc`). If it finds one, it builds the full library with the
  HyP-DESPOT GPU solver. If not, it builds the CPU-only library.
- **`ON`**: builds the GPU solver, and fails if CUDA is missing.

```bash
colcon build --packages-select hyp_despot --cmake-args -DHYP_DESPOT_CUDA=AUTO
```

At run time, a CUDA build also checks for a usable GPU in `Planner::PrepareGPU()`. If there is
no device or driver, it prints a warning and plans on the CPU instead of failing. If the
requested GPU id does not exist, it uses GPU 0.

Tested with CUDA 13.2 and GCC 13 on Ubuntu 24.04 / Jazzy.

## Build

```bash
colcon build --packages-select hyp_despot   # CPU only
```

CMake options:

| Option | Default | Meaning |
| --- | --- | --- |
| `HYP_DESPOT_CUDA` | `OFF` | `OFF`: CPU only. `AUTO`: GPU solver if CUDA is found. `ON`: require CUDA. |
| `CMAKE_CUDA_ARCHITECTURES` | `75;86;87;89` | CUDA builds only. GPU code targets (Turing, Ampere, Jetson Orin, Ada). Use `native` on a GPU machine for faster builds. CUDA 13 no longer supports anything below `75`. |
| `HYP_DESPOT_BUILD_EXAMPLES` | `OFF` | Build the upstream examples `hyp_despot_mars` (multi-agent RockSample) and `hyp_despot_unknav` (navigation in a partially known map) into `lib/hyp_despot/`. Needs a CUDA build; skipped with a warning otherwise. |

```bash
colcon build --packages-select hyp_despot \
  --cmake-args -DHYP_DESPOT_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=native -DHYP_DESPOT_BUILD_EXAMPLES=ON
ros2 run hyp_despot hyp_despot_mars --GPU false --CPU true --num_thread 4 -t 0.2 -s 20
```

`colcon test --packages-select hyp_despot` runs a CPU Tiger POMDP smoke test
([test/tiger_smoke.cpp](test/tiger_smoke.cpp)) in both build modes. It is also a
minimal example of a CPU-only model and planner.

## Using it from another package

`hyp_despot` is a **static** library. `find_package(hyp_despot)` sets `hyp_despot_WITH_CUDA`
(`ON`/`OFF`), and the target also defines `HYP_DESPOT_WITH_CUDA=1/0` for C++ code.

In a CUDA build the library contains relocatable device code. GPU models supply
`__device__` functions that the solver kernels call, so the CUDA device link happens in
your executable. That holds even for a CPU-only model. Enable CUDA before you create the
target:

```cmake
project(my_planner LANGUAGES CXX)
find_package(hyp_despot REQUIRED)

if(hyp_despot_WITH_CUDA)
  enable_language(CUDA)   # set CMAKE_CUDA_ARCHITECTURES before this
  add_executable(my_planner src/main.cu src/my_model.cpp src/gpu_my_model.cu)
  set_target_properties(my_planner PROPERTIES
    CUDA_SEPARABLE_COMPILATION ON
    CUDA_RESOLVE_DEVICE_SYMBOLS ON)
else()
  add_executable(my_planner src/main.cpp src/my_model.cpp)
endif()
target_link_libraries(my_planner hyp_despot::hyp_despot)
```

A plain C++ target that links a CUDA build of `hyp_despot` also needs
`LINKER_LANGUAGE CUDA` (see the `hyp_despot_tiger_smoke` target in `CMakeLists.txt`).

`DSPOMDP` keeps the upstream GPU hooks (`InitGPUModel`, `AllocGPUParticles`, ...) as pure
virtual functions. A CPU-only model implements them as empty stubs, as the Tiger test does.

Headers keep the upstream layout, for example `#include <despot/solver/Hyp_despot.h>`.
They are installed under `include/hyp_despot/despot/...`.

See [doc/Build_GPU_POMDP_model_with_CUDA.md](doc/Build_GPU_POMDP_model_with_CUDA.md) for
how to write a GPU POMDP model, and `examples/` for two complete models.

## Changes from upstream

- New ament CMake build. The library is built with C++17/CUDA 17 instead of C++11. The
  x86-only `-march=native -msse2 -mfpmath=sse` flags are gone, so it also builds on aarch64 (Jetson).
- The default GPU architectures moved from `sm_60` to `75;86;87;89`, because CUDA 13 dropped `sm_60`.
- Dropped what the upstream build did not compile: `src/ippc/client.cpp`,
  `src/solver/pomdplite.cpp` and `src/GPUinterface/GPUfunction_interfaces.cu` (and their headers).
  Also dropped the RVO2 sources, which upstream compiled into the library although nothing used them.
- CPU-only build: the host code in `thread_globals.cu` and `GPUnode.cu` now sits outside
  `#ifdef __CUDACC__` guards, so it compiles as C++. `shared_node.cu` (pure host code) became
  `shared_node.cpp`. `DESPOT::CalExplorationValue` moved from `Hyp_despot.cu` to
  `solver/hyp_despot_exploration.cpp`. [src/cpu_only/gpu_stubs.cpp](src/cpu_only/gpu_stubs.cpp)
  provides the GPU entry points in this mode.
- `Planner::PrepareGPU()` falls back to the CPU when no CUDA device is usable.
- Examples: three const-correctness fixes for errors that current nvcc reports
  (`static_cast<const T*>` assigned to a non-const pointer) in `GPU_ma_rock_sample.cu`,
  `GPU_UncNavigation.cu` and `GPU_base_unc_navigation.cu`.

## License

The upstream repository ships no license file, and neither does DESPOT. `package.xml`
lists the license as `TODO`. Check the terms with the authors (AdaCompNUS) before
redistributing.
