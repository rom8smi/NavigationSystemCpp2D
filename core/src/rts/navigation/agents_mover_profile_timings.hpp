#ifndef RTS_AGENTS_MOVER_PROFILE_TIMINGS_HPP
#define RTS_AGENTS_MOVER_PROFILE_TIMINGS_HPP

namespace rts
{
    struct AgentsMoverProfileTimings
    {
        float repath_ms;
        float calculate_path_velocities_ms;
        float find_neighbours_ms;
        float calculate_velocities_from_neighbours_ms;

        AgentsMoverProfileTimings();
        void Clear();
    };
}

#endif
