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
        auto stopwatch = std::chrono::high_resolution_clock::now();

        system.Repath(agents, agentPositions, agentTypes, pathfinding, navMesh);

        float t1 = std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - stopwatch).count();

        system.CalculatePathVelocities(agents, agentPositions, navMesh);

        float t2 = std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - stopwatch).count();

        float t_find_neighbours = 0.0f;
        float t3 = t2;
        if (agentPositions.size() < 3)
        {
            system.CalculateVelocitiesDirect(agents, agentPositions, agentTypes, navMesh, delta);
        }
        else
        {
            system.BuildSpatialGrid(agents, agentPositions, agentTypes, largestAgentRadius);
            t3 = std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - stopwatch).count();
            t_find_neighbours = t3 - t2;

            system.CalculateVelocitiesWithSpatialGrid(agents, agentPositions, agentTypes, navMesh, delta);
        }

        float t4 = std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - stopwatch).count();

        float t_repath = t1;
        float t_calculate_path_velocities = t2 - t1;
        float t_calculate_velocities_from_neighbours = t4 - t3;

        file.write(
            to_string(total_time_passed) + " " +
            to_string(t_repath) + " " +
            to_string(t_calculate_path_velocities) + " " +
            to_string(t_find_neighbours) + " " +
            to_string(t_calculate_velocities_from_neighbours) + "\n");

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
