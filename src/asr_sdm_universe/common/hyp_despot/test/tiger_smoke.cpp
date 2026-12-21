// Smoke test: plan the classic Tiger POMDP with DESPOT on the CPU, using the
// multi-threaded HyP-DESPOT tree search. The model has no GPU implementation,
// so it runs the same way whether or not hyp_despot was built with CUDA.
//
// In a CPU-only build the test also requests GPU mode, to check that the
// planner falls back to the CPU instead of failing.

#include <despot/planner.h>
#include <despot/core/particle_belief.h>
#include <despot/util/memorypool.h>

#include <iostream>
#include <string>
#include <vector>

using namespace despot;

namespace {

enum { LEFT = 0, RIGHT = 1, LISTEN = 2 };
constexpr double kNoise = 0.15;

class TigerState : public State {
public:
	int tiger_position = LEFT;

	std::string text() const override {
		return tiger_position == LEFT ? "LEFT" : "RIGHT";
	}
};

class Tiger : public DSPOMDP {
public:
	bool Step(State& s, double random_num, ACT_TYPE action, double& reward,
			OBS_TYPE& obs) const override {
		TigerState& state = static_cast<TigerState&>(s);
		if (action == LEFT || action == RIGHT) {
			reward = state.tiger_position != action ? 10 : -100;
			state.tiger_position = random_num <= 0.5 ? LEFT : RIGHT;
			obs = 2;
		} else {
			reward = -1;
			obs = random_num <= 1 - kNoise ? state.tiger_position
				: LEFT + RIGHT - state.tiger_position;
		}
		return false;
	}

	int NumActions() const override { return 3; }
	int NumObservations() const override { return 3; }

	double ObsProb(OBS_TYPE obs, const State& s, ACT_TYPE action) const override {
		const TigerState& state = static_cast<const TigerState&>(s);
		if (action == LISTEN)
			return static_cast<int>(obs) == state.tiger_position ? 1 - kNoise : kNoise;
		return obs == 2;
	}

	State* CreateStartState(std::string) const override {
		TigerState* state = static_cast<TigerState*>(Allocate(-1, 1.0));
		state->tiger_position = Random::RANDOM.NextInt(2);
		return state;
	}

	Belief* InitialBelief(const State*, std::string) const override {
		std::vector<State*> particles;
		for (int pos : {LEFT, RIGHT}) {
			TigerState* state = static_cast<TigerState*>(Allocate(-1, 0.5));
			state->tiger_position = pos;
			particles.push_back(state);
		}
		return new ParticleBelief(particles, this);
	}

	double GetMaxReward() const override { return 10; }
	ValuedAction GetBestAction() const override { return ValuedAction(LISTEN, -1); }

	void PrintState(const State& state, std::ostream& out) const override {
		out << state.text() << std::endl;
	}
	void PrintObs(const State&, OBS_TYPE obs, std::ostream& out) const override {
		out << (obs == LEFT ? "LEFT" : obs == RIGHT ? "RIGHT" : "NONE") << std::endl;
	}
	void PrintBelief(const Belief& belief, std::ostream& out) const override {
		out << belief.text() << std::endl;
	}
	void PrintAction(ACT_TYPE action, std::ostream& out) const override {
		out << (action == LEFT ? "Open left" : action == RIGHT ? "Open right" : "Listen")
			<< std::endl;
	}

	State* Allocate(int state_id, double weight) const override {
		TigerState* state = memory_pool_.Allocate();
		state->state_id = state_id;
		state->weight = weight;
		return state;
	}
	State* Copy(const State* particle) const override {
		TigerState* state = memory_pool_.Allocate();
		*state = *static_cast<const TigerState*>(particle);
		state->SetAllocated();
		return state;
	}
	void Free(State* particle) const override {
		memory_pool_.Free(static_cast<TigerState*>(particle));
	}
	int NumActiveParticles() const override { return memory_pool_.num_allocated(); }

	// No GPU model: the HyP-DESPOT GPU hooks are never called on the CPU path.
	Dvc_State* AllocGPUParticles(int, MEMORY_MODE, Dvc_State***) const override { return nullptr; }
	void DeleteGPUParticles(MEMORY_MODE, Dvc_State**) const override {}
	void CopyGPUParticlesFromParent(Dvc_State*, Dvc_State*, int, int*, int, bool,
			Dvc_RandomStreams*, int, void*, int) const override {}
	Dvc_State* CopyParticlesToGPU(Dvc_State*, const std::vector<State*>&, bool) const override {
		return nullptr;
	}
	void CopyParticleIDsToGPU(int*, const std::vector<int>&, void*) const override {}
	void InitGPUModel() override {}
	void InitGPUUpperBound(std::string, std::string) const override {}
	void InitGPULowerBound(std::string, std::string) const override {}
	void DeleteGPUModel() override {}
	void DeleteGPUUpperBound(std::string, std::string) override {}
	void DeleteGPULowerBound(std::string, std::string) override {}
	void CreateMemoryPool() const override {}
	void DestroyMemoryPool(MEMORY_MODE) const override {}
	int ParallelismInStep() const override { return 1; }

private:
	mutable MemoryPool<TigerState> memory_pool_;
};

class TigerPlanner : public Planner {
public:
	DSPOMDP* InitializeModel(option::Option*) override { return new Tiger(); }

	World* InitializeWorld(std::string& world_type, DSPOMDP* model,
			option::Option* options) override {
		return InitializePOMDPWorld(world_type, model, options);
	}

	std::string ChooseSolver() override { return "DESPOT"; }

	void InitializeDefaultParameters() override {
		Globals::config.useGPU = !HYP_DESPOT_WITH_CUDA;  // CPU-only build: exercise the fallback
		Globals::config.use_multi_thread_ = true;
		Globals::config.NUM_THREADS = 4;
		Globals::config.sim_len = 10;
		Globals::config.time_per_move = 0.05;
		Globals::config.num_scenarios = 100;
		Globals::config.search_depth = 20;
		Globals::config.max_policy_sim_len = 20;
		Globals::config.root_seed = 7;
		Globals::config.silence = true;
	}
};

}  // namespace

int main() {
	char arg0[] = "hyp_despot_tiger_smoke";
	char* argv[] = {arg0, nullptr};
	const int rc = TigerPlanner().RunPlanning(1, argv);
	if (rc != 0) {
		std::cerr << "RunPlanning returned " << rc << std::endl;
		return 1;
	}
	if (Globals::config.useGPU) {
		std::cerr << "GPU mode still enabled after planning without a GPU model" << std::endl;
		return 1;
	}
	std::cout << "hyp_despot tiger smoke test passed (built "
		<< (HYP_DESPOT_WITH_CUDA ? "with" : "without") << " CUDA)" << std::endl;
	return 0;
}
