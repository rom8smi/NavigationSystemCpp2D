#ifndef RTS_CORRECTNESS_STEP_SNAPSHOT_HPP
#define RTS_CORRECTNESS_STEP_SNAPSHOT_HPP

namespace rts
{
    struct CorrectnessStepSnapshot
    {
        int dynamic_agents;
        float overlap_agent_fraction;
        float severe_overlap_agent_fraction;
        float mean_penetration_ratio;
        float mean_closing_speed_ratio;
        float shaking_fraction;
        float frozen_fraction;
        float arrival_fraction;
        int unwalkable_agents;

        CorrectnessStepSnapshot();
    };
}

#endif
