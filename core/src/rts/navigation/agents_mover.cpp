#include "agents_mover.hpp"
#include "crowd_solvers/crowd_solver_utils.hpp"
#include "path_utils.hpp"
#include "rts/math/math_utils.hpp"
#include <chrono>

namespace rts
{
    rts::AgentsMover::AgentsMover()
    {
        findPathsIndex = 0;
        maxRepathsCount = 40;
        crowd_solver_mode = CrowdSolverMode::HIERARCHICAL_GROUPS;
        last_crowd_solver_mode = crowd_solver_mode;
        force_walkable_check_next_step = true;
        has_synced_nav_mesh = false;
        collect_profile_timings = false;
    }

    void AgentsMover::SyncAgentTriangleCacheWithNavMesh(
        vector<Agent> &agents,
        NavMesh &navMesh)
    {
        if (!has_synced_nav_mesh || navMesh.agents_mover_triangle_cache_dirty)
        {
            int agents_count = agents.size();
            for (int i = 0; i < agents_count; i++)
            {
                agents[i].current_triangle = -1;
                if (agents[i].searchPathLater)
                {
                    agents[i].searchPathLater = false;
                    agents[i].destinationUpdateNeeded = true;
                    agents[i].pathMovementFailuresCount = 0;
                }
            }
            has_synced_nav_mesh = true;
            navMesh.agents_mover_triangle_cache_dirty = false;
        }
    }

    bool AgentsMover::HasAnyActiveAgent(const vector<Agent> &agents, const vector<AgentType> &agentTypes)
    {
        int agents_count = agents.size();
        int types_count = agentTypes.size();
        for (int i = 0; i < agents_count; i++)
        {
            int type_index = agents[i].agentTypeIndex;
            if (type_index >= 0 && type_index < types_count)
            {
                if (!agentTypes[type_index].isStatic)
                {
                    if (agents[i].followingPath ||
                        agents[i].destinationUpdateNeeded ||
                        agents[i].searchPathLater ||
                        agents[i].pathVelocity.length_squared() > 0.0f ||
                        agents[i].powerFactorSum > 0.0f ||
                        agents[i].finalVelocity.length_squared() > 1e-8f ||
                        agents[i].wall_contact_steps > 0)
                    {
                        return true;
                    }
                }
            }
        }
        return false;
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
        if (!collect_profile_timings)
        {
            Repath(agents, agentPositions, agentTypes, pathfinding, navMesh);
            if (!force_walkable_check_next_step && !HasAnyActiveAgent(agents, agentTypes))
            {
                return;
            }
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
            return;
        }

        last_profile_timings.Clear();
        auto stopwatch = std::chrono::high_resolution_clock::now();

        Repath(agents, agentPositions, agentTypes, pathfinding, navMesh);
        float t1 = std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - stopwatch).count();
        last_profile_timings.repath_ms = t1;

        if (!force_walkable_check_next_step && !HasAnyActiveAgent(agents, agentTypes))
        {
            return;
        }

        CalculatePathVelocities(agents, agentPositions, navMesh);
        float t2 = std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - stopwatch).count();
        last_profile_timings.calculate_path_velocities_ms = t2 - t1;

        float t3 = t2;
        if (agents.size() < 3)
        {
            CalculateVelocitiesDirect(agents, agentPositions, agentTypes, navMesh, deltaTime);
        }
        else
        {
            BuildSpatialGrid(agents, agentPositions, agentTypes, largestAgentRadius);
            t3 = std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - stopwatch).count();
            last_profile_timings.find_neighbours_ms = t3 - t2;

            CalculateVelocitiesWithSpatialGrid(agents, agentPositions, agentTypes, navMesh, deltaTime);
        }
        float t4 = std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - stopwatch).count();
        last_profile_timings.calculate_velocities_from_neighbours_ms = t4 - t3;
    }

    void AgentsMover::CalculatePathVelocities(vector<Agent> &agents, vector<Float2> &agentPositions, NavMesh &navMesh)
    {
        int agents_count = agents.size();
        bool use_hierarchical_flow = (crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW);
        bool use_hierarchical_groups = (crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_GROUPS);
        for (int i = 0; i < agents_count; i++)
        {
            if (agents[i].followingPath ||
                agents[i].destinationUpdateNeeded ||
                agents[i].pathVelocity.length_squared() > 0.0f)
            {
                bool handled = false;
                if (use_hierarchical_flow)
                {
                    handled = hierarchical_crowd_solver.CalculateFlowFieldPathVelocity(i, agentPositions[i], agents[i], navMesh);
                }
                else if (use_hierarchical_groups)
                {
                    handled = hierarchical_group_crowd_solver.CalculateGroupPathVelocity(i, agentPositions[i], agents[i], navMesh);
                }
                if (!handled)
                {
                    agents[i].pathVelocity = FollowPath(agentPositions[i], agents[i], navMesh);
                }
            }
        }
    }

    void AgentsMover::BuildSpatialGrid(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        float largestAgentRadius)
    {
        if (!force_walkable_check_next_step && !HasAnyActiveAgent(agents, agentTypes))
        {
            return;
        }
        spatial_grid.BuildSpatialGrid(agents, agentPositions, agentTypes, largestAgentRadius);
    }

    void AgentsMover::CalculateVelocitiesInternal(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime,
        bool use_spatial_grid)
    {
        SyncAgentTriangleCacheWithNavMesh(agents, navMesh);
        if (!force_walkable_check_next_step && !HasAnyActiveAgent(agents, agentTypes))
        {
            return;
        }
        if (crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW)
        {
            hierarchical_crowd_solver.CalculateVelocities(
                pbd_crowd_solver,
                spatial_grid,
                agents,
                agentPositions,
                agentTypes,
                navMesh,
                deltaTime,
                use_spatial_grid,
                force_walkable_check_next_step);
        }
        else if (crowd_solver_mode == CrowdSolverMode::PBD_CPA ||
                 crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_GROUPS)
        {
            pbd_crowd_solver.CalculateVelocities(
                spatial_grid,
                agents,
                agentPositions,
                agentTypes,
                navMesh,
                deltaTime,
                use_spatial_grid,
                force_walkable_check_next_step,
                false,
                hierarchical_crowd_solver.flow_field_manager);
        }
        else if (crowd_solver_mode == CrowdSolverMode::DAMPED_FORCE)
        {
            if (use_spatial_grid)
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
                damped_crowd_solver.CalculateVelocitiesDirect(
                    spatial_grid,
                    agents,
                    agentPositions,
                    agentTypes,
                    navMesh,
                    deltaTime,
                    force_walkable_check_next_step);
            }
        }
        else
        {
            if (use_spatial_grid)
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
        }

        force_walkable_check_next_step = false;
    }

    void AgentsMover::CalculateVelocitiesDirect(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime)
    {
        CalculateVelocitiesInternal(agents, agentPositions, agentTypes, navMesh, deltaTime, false);
    }

    void AgentsMover::CalculateVelocitiesWithSpatialGrid(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime)
    {
        CalculateVelocitiesInternal(agents, agentPositions, agentTypes, navMesh, deltaTime, true);
    }

    void AgentsMover::Repath(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        Pathfinding &pathfinding,
        NavMesh &navMesh)
    {
        int repathsCount = 0;
        int agents_count = agents.size();
        int effective_max_repaths = MathUtils::max(maxRepathsCount, agents_count / 60);

        bool leaving_flow =
            (last_crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW &&
             crowd_solver_mode != CrowdSolverMode::HIERARCHICAL_FLOW);
        bool leaving_groups =
            (last_crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_GROUPS &&
             crowd_solver_mode != CrowdSolverMode::HIERARCHICAL_GROUPS);
        if (leaving_flow || leaving_groups)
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
        else if (crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_GROUPS)
        {
            SyncAgentTriangleCacheWithNavMesh(agents, navMesh);
            bool skip_prepare_groups =
                !navMesh.hierarchical_groups_needs_sync &&
                hierarchical_group_crowd_solver.has_synced_nav_mesh &&
                hierarchical_group_crowd_solver.GetActiveGroupsCount() == 0 &&
                !HasAnyActiveAgent(agents, agentTypes);
            if (!skip_prepare_groups)
            {
                hierarchical_group_crowd_solver.PrepareGroups(agents, agentPositions, agentTypes, pathfinding, navMesh);
            }
        }

        for (int i = 0; i < agents_count; i++)
        {
            findPathsIndex++;
            if (findPathsIndex >= agents_count)
            {
                findPathsIndex = 0;
            }

            if (agents[findPathsIndex].corner_repath_cooldown > 0)
            {
                agents[findPathsIndex].corner_repath_cooldown--;
            }

            bool skip_astar_for_hierarchical =
                ((crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW) &&
                 hierarchical_crowd_solver.IsFlowFieldAgent(findPathsIndex)) ||
                ((crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_GROUPS) &&
                 hierarchical_group_crowd_solver.IsGroupSteeredAgent(findPathsIndex));

            if (!skip_astar_for_hierarchical)
            {
                if (agents[findPathsIndex].destinationUpdateNeeded)
            {
                Float2 targetPosition = agents[findPathsIndex].destination;
                Path path = pathfinding.FindPath(agentPositions[findPathsIndex], targetPosition, navMesh);

                if (path.success && path.waypoints.size() > 0)
                {
                    agents[findPathsIndex].waypoints = path.waypoints;
                    agents[findPathsIndex].currentWaypointIndex = 0;
                    agents[findPathsIndex].followingPath = true;
                    agents[findPathsIndex].searchPathLater = false;
                }
                else
                {
                    agents[findPathsIndex].searchPathLater = true;
                    if (agents[findPathsIndex].waypoints.size() == 0)
                    {
                        agents[findPathsIndex].followingPath = false;
                    }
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

                        if (path.success && path.waypoints.size() > 0)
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

                    if (agents[findPathsIndex].pathMovementFailuresCount > 30)
                    {
                        Float2 targetPosition = agents[findPathsIndex].destination;
                        Path path = pathfinding.FindPath(agentPositions[findPathsIndex], targetPosition, navMesh);

                        if (path.success && path.waypoints.size() > 0)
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
        return CrowdSolverUtils::CanReachPointCleanly(position, targetWaypoint, navMesh);
    }

    bool AgentsMover::HasReachedGoal(
        const Float2 &position,
        const Agent &agent,
        float stop_distance_sqr,
        NavMesh &nav_mesh)
    {
        float dest_dist_sqr = (agent.destination - position).length_squared();
        if (dest_dist_sqr <= stop_distance_sqr)
        {
            if (dest_dist_sqr <= 0.01f ||
                nav_mesh.IsDestinationUnreachableOrUnwalkable(position, agent.destination) ||
                CanReachWaypointInStraightLine(position, agent.destination, nav_mesh))
            {
                return true;
            }
        }
        else
        {
            int wp_count = agent.waypoints.size();
            if (wp_count > 0)
            {
                Float2 last_wp = agent.waypoints[wp_count - 1];
                float last_wp_dist_sqr = (last_wp - position).length_squared();
                if (last_wp_dist_sqr <= stop_distance_sqr &&
                    nav_mesh.IsDestinationUnreachableOrUnwalkable(position, agent.destination))
                {
                    if (last_wp_dist_sqr <= 0.01f ||
                        CanReachWaypointInStraightLine(position, last_wp, nav_mesh))
                    {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    Float2 AgentsMover::FollowPath(const Float2 &position, Agent &agent, NavMesh &navMesh)
    {
        if (!agent.followingPath)
        {
            return Float2(0.0f, 0.0f);
        }

        if (agent.waypoint_lookahead_cooldown > 0)
        {
            agent.waypoint_lookahead_cooldown--;
        }

        float stopDistanceSquare = MathUtils::interpolate_clamped(agent.density, 0.0f, 1.0f, 0.01f, 1.5f);
        int waypointsCount = agent.waypoints.size();
        if (waypointsCount == 0)
        {
            if (!agent.destinationUpdateNeeded && !agent.searchPathLater)
            {
                if (HasReachedGoal(position, agent, stopDistanceSquare, navMesh))
                {
                    agent.followingPath = false;
                }
                else
                {
                    agent.destinationUpdateNeeded = true;
                }
            }
            return Float2(0.0f, 0.0f);
        }
        if (agent.currentWaypointIndex < 0 || agent.currentWaypointIndex >= waypointsCount)
        {
            if (!agent.destinationUpdateNeeded && !agent.searchPathLater)
            {
                if (HasReachedGoal(position, agent, stopDistanceSquare, navMesh))
                {
                    agent.followingPath = false;
                }
                else
                {
                    agent.waypoints.clear();
                    agent.currentWaypointIndex = 0;
                    agent.destinationUpdateNeeded = true;
                }
            }
            return Float2(0.0f, 0.0f);
        }
        Float2 currentWaypoint = agent.waypoints[agent.currentWaypointIndex];
        Float2 relative = currentWaypoint - position;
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
                    if (HasReachedGoal(position, agent, stopDistanceSquare, navMesh))
                    {
                        agent.followingPath = false;
                    }
                    else
                    {
                        agent.waypoints.clear();
                        agent.currentWaypointIndex = 0;
                        agent.destinationUpdateNeeded = true;
                    }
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
