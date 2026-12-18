#include "agents_mover.hpp"
#include "path_utils.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    rts::AgentsMover::AgentsMover()
    {
        findPathsIndex = 0;
        maxRepathsCount = 40;
        crowd_solver_mode = CrowdSolverMode::HIERARCHICAL_FLOW;
        last_crowd_solver_mode = crowd_solver_mode;
        force_walkable_check_next_step = true;
        last_nav_mesh_topology_version = -1;
        last_nav_mesh_incremental_epoch = -1;
    }

    void AgentsMover::SyncAgentTriangleCacheWithNavMesh(
        vector<Agent> &agents,
        NavMesh &navMesh)
    {
        if (last_nav_mesh_incremental_epoch != navMesh.incremental_epoch ||
            (!navMesh.last_update_was_incremental && last_nav_mesh_topology_version != navMesh.topology_version))
        {
            int agents_count = agents.size();
            for (int i = 0; i < agents_count; i++)
            {
                agents[i].current_triangle = -1;
            }
            last_nav_mesh_incremental_epoch = navMesh.incremental_epoch;
            last_nav_mesh_topology_version = navMesh.topology_version;
        }
        else if (last_nav_mesh_topology_version != navMesh.topology_version)
        {
            last_nav_mesh_topology_version = navMesh.topology_version;
        }
    }

    void AgentsMover::MoveAgents(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        float largestAgentRadius,
        NavMesh &navMesh,
        Pathfinding &pathfinding,
        float deltaTime)
    {
        Repath(agents, agentPositions, pathfinding, navMesh);
        CalculatePathVelocities(agents, agentPositions, navMesh);

        if (agents.size() < 3)
        {
            CalculateVelocitiesDirect(agents, agentPositions, agentTypes, navMesh, deltaTime);
        }
        else
        {
            BuildSpatialGrid(agents, agentPositions, agentTypes, largestAgentRadius);
            CalculateVelocitiesWithSpatialGrid(agents, agentPositions, agentTypes, navMesh, deltaTime);
        }
    }

    void AgentsMover::CalculatePathVelocities(vector<Agent> &agents, vector<Float2> &agentPositions, NavMesh &navMesh)
    {
        int agents_count = agents.size();
        bool use_hierarchical = (crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW);
        for (int i = 0; i < agents_count; i++)
        {
            if (!use_hierarchical ||
                !hierarchical_crowd_solver.CalculateFlowFieldPathVelocity(i, agentPositions[i], agents[i], navMesh))
            {
                agents[i].pathVelocity = FollowPath(agentPositions[i], agents[i], navMesh);
            }
        }
    }

    void AgentsMover::BuildSpatialGrid(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        float largestAgentRadius)
    {
        spatial_grid.BuildSpatialGrid(agents, agentPositions, agentTypes, largestAgentRadius);
    }

    void AgentsMover::CalculateVelocitiesDirect(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime)
    {
        SyncAgentTriangleCacheWithNavMesh(agents, navMesh);
        if (crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW)
        {
            hierarchical_crowd_solver.CalculateVelocities(
                spatial_grid,
                agents,
                agentPositions,
                agentTypes,
                navMesh,
                deltaTime,
                false,
                force_walkable_check_next_step);
        }
        else if (crowd_solver_mode == CrowdSolverMode::PBD_CPA)
        {
            pbd_crowd_solver.CalculateVelocities(
                spatial_grid,
                agents,
                agentPositions,
                agentTypes,
                navMesh,
                deltaTime,
                false,
                force_walkable_check_next_step);
        }
        else if (crowd_solver_mode == CrowdSolverMode::DAMPED_FORCE)
        {
            damped_crowd_solver.CalculateVelocitiesDirect(
                spatial_grid,
                agents,
                agentPositions,
                agentTypes,
                navMesh,
                deltaTime,
                force_walkable_check_next_step);
        }
        else
        {
            legacy_crowd_solver.CalculateVelocitiesDirect(
                spatial_grid,
                agents,
                agentPositions,
                agentTypes,
                navMesh,
                deltaTime,
                force_walkable_check_next_step);
        }

        force_walkable_check_next_step = false;
    }

    void AgentsMover::CalculateVelocitiesWithSpatialGrid(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime)
    {
        SyncAgentTriangleCacheWithNavMesh(agents, navMesh);
        if (crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW)
        {
            hierarchical_crowd_solver.CalculateVelocities(
                spatial_grid,
                agents,
                agentPositions,
                agentTypes,
                navMesh,
                deltaTime,
                true,
                force_walkable_check_next_step);
        }
        else if (crowd_solver_mode == CrowdSolverMode::PBD_CPA)
        {
            pbd_crowd_solver.CalculateVelocities(
                spatial_grid,
                agents,
                agentPositions,
                agentTypes,
                navMesh,
                deltaTime,
                true,
                force_walkable_check_next_step);
        }
        else if (crowd_solver_mode == CrowdSolverMode::DAMPED_FORCE)
        {
            damped_crowd_solver.CalculateVelocitiesWithSpatialGrid(
                spatial_grid,
                agents,
                agentPositions,
                agentTypes,
                navMesh,
                deltaTime,
                force_walkable_check_next_step);
        }
        else
        {
            legacy_crowd_solver.CalculateVelocitiesWithSpatialGrid(
                spatial_grid,
                agents,
                agentPositions,
                agentTypes,
                navMesh,
                deltaTime,
                force_walkable_check_next_step);
        }

        force_walkable_check_next_step = false;
    }

    void AgentsMover::Repath(vector<Agent> &agents, vector<Float2> &agentPositions, Pathfinding &pathfinding, NavMesh &navMesh)
    {
        int repathsCount = 0;
        int agents_count = agents.size();
        int effective_max_repaths = MathUtils::max(maxRepathsCount, agents_count / 60);

        if (last_crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW &&
            crowd_solver_mode != CrowdSolverMode::HIERARCHICAL_FLOW)
        {
            for (int i = 0; i < agents_count; i++)
            {
                if (agents[i].followingPath)
                {
                    agents[i].destinationUpdateNeeded = true;
                }
            }
        }
        last_crowd_solver_mode = crowd_solver_mode;

        if (crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW)
        {
            SyncAgentTriangleCacheWithNavMesh(agents, navMesh);
            hierarchical_crowd_solver.PrepareMacroFlowFields(agents, agentPositions, navMesh);
        }

        for (int i = 0; i < agents_count; i++)
        {
            findPathsIndex++;
            if (findPathsIndex >= agents.size())
            {
                findPathsIndex = 0;
            }

            if (agents[findPathsIndex].corner_repath_cooldown > 0)
            {
                agents[findPathsIndex].corner_repath_cooldown--;
            }

            bool skip_astar_for_flow_agent =
                (crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW) &&
                hierarchical_crowd_solver.IsFlowFieldAgent(findPathsIndex);

            if (!skip_astar_for_flow_agent)
            {
                if (agents[findPathsIndex].destinationUpdateNeeded)
            {
                Float2 targetPosition = agents[findPathsIndex].destination;
                Path path = pathfinding.FindPath(agentPositions[findPathsIndex], targetPosition, navMesh);

                if (path.success)
                {
                    agents[findPathsIndex].waypoints = path.waypoints;
                    agents[findPathsIndex].currentWaypointIndex = 0;
                    agents[findPathsIndex].followingPath = true;
                    agents[findPathsIndex].searchPathLater = false;
                }
                else
                {
                    agents[findPathsIndex].searchPathLater = true;
                }

                agents[findPathsIndex].destinationUpdateNeeded = false;
                agents[findPathsIndex].pathMovementFailuresCount = 0;
                agents[findPathsIndex].wall_contact_steps = 0;
                agents[findPathsIndex].corner_repath_cooldown = 0;
                agents[findPathsIndex].waypoint_lookahead_cooldown = 0;
                repathsCount++;

                if (repathsCount >= effective_max_repaths)
                {
                    return;
                }
            }
            else
            {
                int waypointsCount = agents[findPathsIndex].waypoints.size();
                int currentWaypointIndex = agents[findPathsIndex].currentWaypointIndex;
                if (agents[findPathsIndex].followingPath &&
                    currentWaypointIndex >= 0 &&
                    currentWaypointIndex < waypointsCount)
                {
                    Float2 currentPos = agentPositions[findPathsIndex];
                    float remainingPathDistance = (agents[findPathsIndex].waypoints[currentWaypointIndex] - currentPos).length() +
                                                  PathUtils::CalculatePathLength(agents[findPathsIndex].waypoints, currentWaypointIndex);

                    if (remainingPathDistance >= agents[findPathsIndex].remainingPathDistance)
                    {
                        agents[findPathsIndex].pathMovementFailuresCount++;
                    }

                    bool shouldCheckCornerLos = false;
                    if (agents[findPathsIndex].corner_repath_cooldown == 0 &&
                        navMesh.worldBounds.IsInside(currentPos))
                    {
                        if (agents[findPathsIndex].wall_contact_steps >= 3 &&
                            (agents[findPathsIndex].wall_contact_steps == 3 ||
                             (agents[findPathsIndex].wall_contact_steps % 10) == 0))
                        {
                            shouldCheckCornerLos = true;
                        }
                        else if (agents[findPathsIndex].pathMovementFailuresCount > 0 &&
                                 (agents[findPathsIndex].pathMovementFailuresCount % 8) == 0)
                        {
                            shouldCheckCornerLos = true;
                        }
                    }

                    bool waypointBlocked = false;
                    if (shouldCheckCornerLos)
                    {
                        int waypointsCount = agents[findPathsIndex].waypoints.size();
                        if (currentWaypointIndex >= 0 && currentWaypointIndex < waypointsCount)
                        {
                            Float2 targetWaypoint = agents[findPathsIndex].waypoints[currentWaypointIndex];
                            Float2 toWaypoint = targetWaypoint - currentPos;
                            float distToWaypointSqr = toWaypoint.length_squared();
                            if (distToWaypointSqr > 0.25f)
                            {
                                if (!CanReachWaypointInStraightLine(currentPos, targetWaypoint, navMesh))
                                {
                                    waypointBlocked = true;
                                }
                            }
                        }
                    }

                    if (waypointBlocked || agents[findPathsIndex].pathMovementFailuresCount > 50)
                    {
                        Float2 targetPosition = agents[findPathsIndex].destination;
                        Path path = pathfinding.FindPath(currentPos, targetPosition, navMesh);

                        if (path.success)
                        {
                            agents[findPathsIndex].waypoints = path.waypoints;
                            agents[findPathsIndex].currentWaypointIndex = 0;
                            remainingPathDistance = (agents[findPathsIndex].waypoints[0] - currentPos).length() +
                                                    PathUtils::CalculatePathLength(agents[findPathsIndex].waypoints, 0);
                        }

                        agents[findPathsIndex].pathMovementFailuresCount = 0;
                        agents[findPathsIndex].wall_contact_steps = 0;
                        agents[findPathsIndex].waypoint_lookahead_cooldown = 0;
                        if (waypointBlocked)
                        {
                            agents[findPathsIndex].corner_repath_cooldown = 15;
                        }

                        agents[findPathsIndex].remainingPathDistance = remainingPathDistance;
                        repathsCount++;

                        if (repathsCount >= effective_max_repaths)
                        {
                            return;
                        }
                    }
                    else
                    {
                        agents[findPathsIndex].remainingPathDistance = remainingPathDistance;
                    }
                }
                else if (agents[findPathsIndex].searchPathLater)
                {
                    agents[findPathsIndex].pathMovementFailuresCount++;

                    if (agents[findPathsIndex].pathMovementFailuresCount > 100)
                    {
                        Float2 targetPosition = agents[findPathsIndex].destination;
                        Path path = pathfinding.FindPath(agentPositions[findPathsIndex], targetPosition, navMesh);

                        if (path.success)
                        {
                            agents[findPathsIndex].waypoints = path.waypoints;
                            agents[findPathsIndex].currentWaypointIndex = 0;
                            agents[findPathsIndex].followingPath = true;
                            agents[findPathsIndex].searchPathLater = false;
                            agents[findPathsIndex].waypoint_lookahead_cooldown = 0;
                        }

                        agents[findPathsIndex].pathMovementFailuresCount = 0;
                        repathsCount++;

                        if (repathsCount >= effective_max_repaths)
                        {
                            return;
                        }
                    }
                }
            }
            }
        }
    }

    bool AgentsMover::CanReachWaypointInStraightLine(const Float2 &position, const Float2 &targetWaypoint, NavMesh &navMesh)
    {
        Float2 toTarget = targetWaypoint - position;
        float toTargetLenSqr = toTarget.length_squared();
        Float2 pulledTarget = targetWaypoint;
        if (toTargetLenSqr > 0.01f)
        {
            float toTargetLen = MathUtils::sqrt(toTargetLenSqr);
            float pullDistance = MathUtils::min(0.05f, toTargetLen * 0.25f);
            pulledTarget = targetWaypoint - toTarget * (pullDistance / toTargetLen);
        }
        return navMesh.CanPointsBeReachedInStraightLine(position, pulledTarget);
    }

    Float2 AgentsMover::FollowPath(Float2 &position, Agent &agent, NavMesh &navMesh)
    {
        if (!agent.followingPath)
        {
            return Float2(0.0f, 0.0f);
        }

        if (agent.waypoint_lookahead_cooldown > 0)
        {
            agent.waypoint_lookahead_cooldown--;
        }

        int waypointsCount = agent.waypoints.size();
        if (waypointsCount == 0 || agent.currentWaypointIndex < 0 || agent.currentWaypointIndex >= waypointsCount)
        {
            agent.followingPath = false;
            return Float2(0.0f, 0.0f);
        }
        Float2 currentWaypoint = agent.waypoints[agent.currentWaypointIndex];
        Float2 relative = currentWaypoint - position;
        float stopDistanceSquare = MathUtils::interpolate_clamped(agent.density, 0.0f, 1.0f, 0.01f, 1.5f);
        float currentDistanceSqr = relative.length_squared();
        int nextWaypoint = agent.currentWaypointIndex + 1;
        bool advancedWaypoint = false;

        if (currentDistanceSqr < stopDistanceSquare)
        {
            bool canNextWaypointBeReached = true;

            if (nextWaypoint < waypointsCount &&
                currentDistanceSqr > 0.01f)
            {
                if (!CanReachWaypointInStraightLine(position, agent.waypoints[nextWaypoint], navMesh))
                {
                    canNextWaypointBeReached = false;
                }
            }

            if (canNextWaypointBeReached)
            {
                agent.currentWaypointIndex++;
                agent.waypoint_lookahead_cooldown = 0;
                agent.pathMovementFailuresCount = 0;
                advancedWaypoint = true;
                if (agent.currentWaypointIndex >= waypointsCount)
                {
                    agent.followingPath = false;
                    return Float2(0.0f, 0.0f);
                }
            }
        }
        else if (nextWaypoint < waypointsCount &&
                 agent.waypoint_lookahead_cooldown == 0 &&
                 navMesh.worldBounds.IsInside(position))
        {
            Float2 nextTarget = agent.waypoints[nextWaypoint];
            Float2 curToNext = nextTarget - currentWaypoint;
            Float2 curToPos = position - currentWaypoint;
            float passedProjection = curToPos.x * curToNext.x + curToPos.y * curToNext.y;

            bool shouldCheckLookahead = false;
            if (passedProjection > 0.0f)
            {
                shouldCheckLookahead = true;
            }
            else if (currentDistanceSqr < 144.0f)
            {
                Float2 toNext = nextTarget - position;
                float toNextLenSqr = toNext.length_squared();
                if (toNextLenSqr > 0.01f)
                {
                    float cross = relative.x * toNext.y - relative.y * toNext.x;
                    if (cross * cross >= 0.09f * toNextLenSqr)
                    {
                        shouldCheckLookahead = true;
                    }
                }
            }

            if (shouldCheckLookahead)
            {
                if (CanReachWaypointInStraightLine(position, nextTarget, navMesh))
                {
                    agent.currentWaypointIndex++;
                    agent.waypoint_lookahead_cooldown = 0;
                    agent.pathMovementFailuresCount = 0;
                    advancedWaypoint = true;
                }
                else
                {
                    agent.waypoint_lookahead_cooldown = 10;
                }
            }
        }

        if (advancedWaypoint)
        {
            relative = agent.waypoints[agent.currentWaypointIndex] - position;
        }

        return relative.normalized();
    }
}
