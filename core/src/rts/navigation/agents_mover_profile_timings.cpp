#include "agents_mover_profile_timings.hpp"

namespace rts
{
    AgentsMoverProfileTimings::AgentsMoverProfileTimings()
    {
        Clear();
    }

    void AgentsMoverProfileTimings::Clear()
    {
        repath_ms = 0.0f;
        calculate_path_velocities_ms = 0.0f;
        find_neighbours_ms = 0.0f;
        calculate_velocities_from_neighbours_ms = 0.0f;
    }
}
