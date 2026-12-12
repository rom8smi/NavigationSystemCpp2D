#include "navigation_system.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    void NavigationSystem::ready(const vector<AgentType> &p_agent_types, bool p_run_tests)
    {
        use_debug_agents_mover = false;
        use_debug_nav_mesh = false;
        nav_mesh_updated = false;
        nav_mesh_rebuild_needed = false;
        nav_mesh_rebuild_reason = "";

        agentTypes = p_agent_types;

        largestAgentRadius = 0.0f;
        int agent_types_count = agentTypes.size();
        for (int i = 0; i < agent_types_count; i++)
        {
            largestAgentRadius = MathUtils::max(largestAgentRadius, agentTypes[i].radius);
        }

        if (use_debug_agents_mover)
        {
            debug_agents_mover.ready();
        }

        if (use_debug_nav_mesh)
        {
            debug_nav_mesh.ready(p_run_tests);
        }
    }

    void NavigationSystem::create_nav_mesh(vector<Obstacle> &p_obstacles, float worldSize, const string &p_reason)
    {
        float halfWorldSize = 0.5f * worldSize;
        worldBounds = Aabb{
            .minX = -halfWorldSize,
            .maxX = halfWorldSize,
            .minY = -halfWorldSize,
            .maxY = halfWorldSize};
        paddedWorldBounds = worldBounds;
        create_nav_mesh(p_obstacles, paddedWorldBounds, p_reason);
    }

    void NavigationSystem::create_nav_mesh(vector<Obstacle> &p_obstacles, Aabb &p_bounds, const string &p_reason)
    {
        paddedWorldBounds = p_bounds;
        if (use_debug_nav_mesh)
        {
            debug_nav_mesh.Create(navMesh, p_obstacles, p_bounds, p_reason);
        }
        else
        {
            navMesh.Create(p_obstacles, p_bounds, p_reason);
        }
        nav_mesh_updated = true;
        nav_mesh_rebuild_needed = false;
        nav_mesh_rebuild_reason = "";
        agentsMover.force_walkable_check_next_step = true;
    }

    void NavigationSystem::request_nav_mesh_rebuild(const string &p_reason)
    {
        nav_mesh_rebuild_needed = true;
        nav_mesh_rebuild_reason = p_reason;
    }

    void NavigationSystem::rebuild_nav_mesh_if_needed()
    {
        if (nav_mesh_rebuild_needed)
        {
            string reason = nav_mesh_rebuild_reason;
            create_nav_mesh(obstacles, paddedWorldBounds, reason);
            pathfinding.CreateNodes(navMesh);
        }
    }

    void NavigationSystem::process(float delta)
    {
        rebuild_nav_mesh_if_needed();

        if (use_debug_agents_mover)
        {
            debug_agents_mover.process(
                agentsMover,
                agents,
                agentPositions,
                agentTypes,
                largestAgentRadius,
                navMesh,
                pathfinding,
                delta);
        }
        else
        {
            agentsMover.MoveAgents(
                agents,
                agentPositions,
                agentTypes,
                largestAgentRadius,
                navMesh,
                pathfinding,
                delta);
        }
    }

    void NavigationSystem::AddAgent(Float2 &position, int agentTypeIndex, int unitIndex, float speed)
    {
        Agent agent{
            .unitIndex = unitIndex,
            .agentTypeIndex = agentTypeIndex,
            .speed = speed,
            .destination = Float2(0.0f, 0.0f),
            .currentWaypointIndex = 0,
            .followingPath = false,
            .searchPathLater = false,
            .destinationUpdateNeeded = false,
            .pathVelocity = Float2(0.0f, 0.0f),
            .localAvoidanceVelocity = Float2(0.0f, 0.0f),
            .powerFactorSum = 0.0f,
            .finalVelocity = Float2(0.0f, 0.0f),
            .remainingPathDistance = 0.0f,
            .pathMovementFailuresCount = 0,
            .density = 0.0f,
            .externalSpeedFlag = false};

        agents.push_back(agent);
        agentPositions.push_back(position);
        agentsMover.force_walkable_check_next_step = true;
    }

    bool NavigationSystem::HasPath(int agentIndex)
    {
        return agents[agentIndex].followingPath ||
               agents[agentIndex].destinationUpdateNeeded ||
               agents[agentIndex].searchPathLater;
    }

    void NavigationSystem::SetDestination(int agentIndex, Float2 &destination)
    {
        agents[agentIndex].destinationUpdateNeeded = true;
        agents[agentIndex].destination = destination;
    }

    void NavigationSystem::SetDestinationInstant(int agentIndex, Float2 &destination)
    {
        rebuild_nav_mesh_if_needed();

        agents[agentIndex].currentWaypointIndex = 0;
        agents[agentIndex].destination = destination;

        Path path = pathfinding.FindPath(agentPositions[agentIndex], destination, navMesh);

        if (path.success)
        {
            agents[agentIndex].waypoints = path.waypoints;
            agents[agentIndex].currentWaypointIndex = 0;
            agents[agentIndex].followingPath = true;
            agents[agentIndex].searchPathLater = false;
        }
        else
        {
            agents[agentIndex].searchPathLater = true;
        }

        agents[agentIndex].pathMovementFailuresCount = 0;
    }

    void NavigationSystem::stop(int agent_index)
    {
        agents[agent_index].followingPath = false;
        agents[agent_index].searchPathLater = false;
        agents[agent_index].destinationUpdateNeeded = false;
        agents[agent_index].currentWaypointIndex = 0;
        agents[agent_index].destination = agentPositions[agent_index];
        agents[agent_index].pathMovementFailuresCount = 0;
        agents[agent_index].remainingPathDistance = 0.0f;
        agents[agent_index].waypoints.clear();
    }

    bool NavigationSystem::has_path_or_destination_update_needed(int agent_index)
    {
        return agents[agent_index].followingPath || agents[agent_index].destinationUpdateNeeded;
    }

    bool NavigationSystem::is_obstacle_part_in_unwalkable_navmesh(Obstacle &obstacle)
    {
        rebuild_nav_mesh_if_needed();

        int corners_count = obstacle.obstacleCorners.size();

        for (int i = 0; i < corners_count; i++)
        {
            if (navMesh.FindUnwalkableTriangleForPoint(obstacle.obstacleCorners[i]) != -1)
            {
                return true;
            }
        }

        for (int i = 0; i < corners_count; i++)
        {
            int i_next = i + 1;
            if (i_next == corners_count)
            {
                i_next = 0;
            }

            if (!navMesh.CanPointsBeReachedInStraightLine(obstacle.obstacleCorners[i], obstacle.obstacleCorners[i_next]))
            {
                return true;
            }
        }

        return false;
    }

    void NavigationSystem::reset()
    {
        nav_mesh_updated = false;
        nav_mesh_rebuild_needed = false;
        nav_mesh_rebuild_reason = "";
        agents.clear();
        agentPositions.clear();
        obstacles.clear();
        unextended_obstacles.clear();
        agentsMover.force_walkable_check_next_step = true;
    }
}
