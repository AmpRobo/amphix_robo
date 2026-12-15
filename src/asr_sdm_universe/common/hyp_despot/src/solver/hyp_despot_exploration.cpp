#include <despot/solver/despot.h>
#include <despot/GPUcore/shared_node.h>
#include <despot/core/globals.h>

#include <algorithm>
#include <cmath>

// Exploration bonuses used by the multi-threaded (HyP-)DESPOT search. Moved out
// of Hyp_despot.cu so that the CPU-only build (no CUDA toolkit) can use them.

using namespace std;

namespace despot {

/**
 * Calculate exploration bonuses for v-nodes (applied on weu) and q-nodes (applied on ub)
 */

float DESPOT::CalExplorationValue(int depth) {
	return Globals::config.exploration_constant_o * Initial_root_gap;
}

void DESPOT::CalExplorationValue(Shared_QNode* node) {
	if(Globals::config.exploration_constant>0)
	{
		node->exploration_bonus= Globals::config.exploration_constant *
			sqrt(log(static_cast<Shared_VNode*>(((QNode*)node)->parent())->visit_count_*
					max(((QNode*)node)->parent()->Weight()*
					Globals::config.num_scenarios,1.1))
			/(node->visit_count_*max(((QNode*)node)->Weight()*
					Globals::config.num_scenarios,1.1)));

		node->exploration_bonus*=((QNode*)node)->Weight();
	}
}

void DESPOT::CalExplorationValue(Shared_VNode* node) {
	node->exploration_bonus= Globals::config.exploration_constant *
		sqrt(log(static_cast<Shared_QNode*>(((VNode*)node)->parent())->visit_count_*
				max(((VNode*)node)->parent()->Weight()*
				Globals::config.num_scenarios,1.0))
		/(node->visit_count_*max(((VNode*)node)->Weight()*
				Globals::config.num_scenarios,1.0)));

}

} // namespace despot
