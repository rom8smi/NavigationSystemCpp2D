#include "debug_performance_agents_mover.hpp"
#include "rts/debug/debug.hpp"
#include <chrono>

namespace rts
{
    DebugPerformanceAgentsMover::DebugPerformanceAgentsMover()
    {
        debug_count = 3;
        debug_count_passed = 0;
        total_time_passed = 0.0f;
        number_of_debug_steps = 0;
        number_of_debug_steps_to_finish = 15000;
        is_file_open = false;
    }

    void DebugPerformanceAgentsMover::start(int p_debug_count, int p_max_debug_steps)
    {
        debug_count = p_debug_count > 0 ? p_debug_count : 1;
        debug_count_passed = 0;
        total_time_passed = 0.0f;
        number_of_debug_steps = 0;
        number_of_debug_steps_to_finish = p_max_debug_steps;

        file.open("DebugAgentsMover.dat");
        file.write("# time repath calculate_path_velocities find_neighbours calculate_velocities_from_neighbours \n");
        is_file_open = true;
    }

    void DebugPerformanceAgentsMover::update(
        AgentsMover &system,
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        float largestAgentRadius,
        NavMesh &navMesh,
        Pathfinding &pathfinding,
        float delta)
    {
        debug_count_passed++;
        total_time_passed += delta;

        if (number_of_debug_steps < number_of_debug_steps_to_finish && debug_count_passed > debug_count)
        {
            debug_count_passed -= debug_count;
            number_of_debug_steps++;

            process_debug(
                system,
                agents,
                agentPositions,
                agentTypes,
                largestAgentRadius,
                navMesh,
                pathfinding,
                delta);

            if (number_of_debug_steps >= number_of_debug_steps_to_finish)
            {
                finish();
            }
        }
        else
        {
            process_regular(
                system,
                agents,
                agentPositions,
                agentTypes,
                largestAgentRadius,
                navMesh,
                pathfinding,
                delta);
        }
    }

    void DebugPerformanceAgentsMover::process_debug(
        AgentsMover &system,
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        float largestAgentRadius,
        NavMesh &navMesh,
        Pathfinding &pathfinding,
        float delta)
    {
        system.collect_profile_timings = true;
        system.MoveAgents(
            agents,
            agentPositions,
            agentTypes,
            largestAgentRadius,
            navMesh,
            pathfinding,
            delta);
        system.collect_profile_timings = false;

        file.write(
            to_string(total_time_passed) + " " +
            to_string(system.last_profile_timings.repath_ms) + " " +
            to_string(system.last_profile_timings.calculate_path_velocities_ms) + " " +
            to_string(system.last_profile_timings.find_neighbours_ms) + " " +
            to_string(system.last_profile_timings.calculate_velocities_from_neighbours_ms) + "\n");

        float debug_steps_fraction = (100.0f * number_of_debug_steps) / number_of_debug_steps_to_finish;
        Debug::log(to_string(debug_steps_fraction));
    }

    void DebugPerformanceAgentsMover::process_regular(
        AgentsMover &system,
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        float largestAgentRadius,
        NavMesh &navMesh,
        Pathfinding &pathfinding,
        float delta)
    {
        system.MoveAgents(
            agents,
            agentPositions,
            agentTypes,
            largestAgentRadius,
            navMesh,
            pathfinding,
            delta);
    }

    void DebugPerformanceAgentsMover::finish()
    {
        if (is_file_open)
        {
            file.close();
            is_file_open = false;
        }
    }
}
