// CPU-only build (no CUDA toolkit): stand-ins for the GPU entry points that
// the CPU code references. They are normally defined in Parallel_planner.cu and
// solver/Hyp_despot.cu.
//
// Planner::PrepareGPU() turns GPU mode off, so the solver takes the CPU paths
// and never calls the DESPOT::GPU_* functions below. They abort if reached.

#include <despot/planner.h>
#include <despot/solver/despot.h>
#include <despot/core/globals.h>

#include <cstdlib>
#include <iostream>

namespace despot {

namespace {

[[noreturn]] void NoGpuSupport(const char* function) {
	std::cerr << "[hyp_despot] " << function
		<< " called, but hyp_despot was built without CUDA support." << std::endl;
	std::abort();
}

}  // namespace

void Planner::PrepareGPU() {
	if (Globals::config.useGPU) {
		std::cerr << "[hyp_despot] Built without CUDA support: GPU mode disabled, "
			"planning on the CPU." << std::endl;
		Globals::config.useGPU = false;
	}
}

void Planner::ClearGPU() {}

void DESPOT::PrepareGPUMemory(const DSPOMDP*, int, int) {
	NoGpuSupport("DESPOT::PrepareGPUMemory");
}

void DESPOT::PrepareGPUStreams(const RandomStreams&) {
	NoGpuSupport("DESPOT::PrepareGPUStreams");
}

void DESPOT::ClearGPUMemory(const DSPOMDP*) {
	NoGpuSupport("DESPOT::ClearGPUMemory");
}

void DESPOT::PrintGPUData(int) {
	NoGpuSupport("DESPOT::PrintGPUData");
}

void DESPOT::PrepareGPUDataForRoot(VNode*, const DSPOMDP*,
		const std::vector<int>&, std::vector<State*>&) {
	NoGpuSupport("DESPOT::PrepareGPUDataForRoot");
}

void DESPOT::GPU_Expand_Action(VNode*, ScenarioLowerBound*, ScenarioUpperBound*,
		const DSPOMDP*, RandomStreams&, History&) {
	NoGpuSupport("DESPOT::GPU_Expand_Action");
}

void DESPOT::GPU_InitBounds(VNode*, ScenarioLowerBound*, ScenarioUpperBound*,
		const DSPOMDP*, RandomStreams&, History&) {
	NoGpuSupport("DESPOT::GPU_InitBounds");
}

void DESPOT::GPU_UpdateParticles(VNode*, ScenarioLowerBound*, ScenarioUpperBound*,
		const DSPOMDP*, RandomStreams&, History&) {
	NoGpuSupport("DESPOT::GPU_UpdateParticles");
}

}  // namespace despot
