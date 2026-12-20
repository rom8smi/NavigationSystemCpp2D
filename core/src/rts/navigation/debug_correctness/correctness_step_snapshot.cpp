#include "correctness_step_snapshot.hpp"

namespace rts
{
    CorrectnessStepSnapshot::CorrectnessStepSnapshot()
    {
        dynamic_agents = 0;
        overlap_agent_fraction = 0.0f;
        severe_overlap_agent_fraction = 0.0f;
        mean_penetration_ratio = 0.0f;
        mean_closing_speed_ratio = 0.0f;
        shaking_fraction = 0.0f;
        frozen_fraction = 0.0f;
        arrival_fraction = 0.0f;
        unwalkable_agents = 0;
    }
}
