#ifndef RTS_DEBUG_PERFORMANCE_AGENTS_MOVER_HPP
#define RTS_DEBUG_PERFORMANCE_AGENTS_MOVER_HPP

#include "rts/navigation/agents_mover.hpp"
#include "rts/file/file.hpp"

namespace rts
{
    struct DebugPerformanceAgentsMover
    {
        int debug_count;
        int debug_count_passed;
        float total_time_passed;
        int number_of_debug_steps;
        int number_of_debug_steps_to_finish;
        bool is_file_open;
        File file;

        DebugPerformanceAgentsMover();
        void start(int p_debug_count, int p_max_debug_steps);
        void update(
            AgentsMover &system,
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            float largestAgentRadius,
            NavMesh &navMesh,
            Pathfinding &pathfinding,
            float delta);
        void process_debug(
            AgentsMover &system,
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            float largestAgentRadius,
            NavMesh &navMesh,
            Pathfinding &pathfinding,
            float delta);
        void process_regular(
            AgentsMover &system,
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            float largestAgentRadius,
            NavMesh &navMesh,
            Pathfinding &pathfinding,
            float delta);
        void finish();
    };
}

#endif
