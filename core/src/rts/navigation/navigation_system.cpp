#include "navigation_system.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    void NavigationSystem::start(const vector<AgentType> &p_agent_types)
    {
        nav_mesh_updated = false;
        nav_mesh_rebuild_needed = false;
        nav_mesh_rebuild_reason = "";
        nav_mesh_walkability_update_needed = false;
        nav_mesh_walkability_update_reason = "";
        nav_mesh_build_count = 0;

        agentTypes = p_agent_types;

        largestAgentRadius = 0.0f;
        int agent_types_count = agentTypes.size();
        for (int i = 0; i < agent_types_count; i++)
        {
            largestAgentRadius = MathUtils::max(largestAgentRadius, agentTypes[i].radius);
        }
    }

    void NavigationSystem::shift_origin(Float2 delta)
    {
        if (delta.x == 0.0f && delta.y == 0.0f)
        {
            return;
        }

        worldBounds.minX += delta.x;
        worldBounds.maxX += delta.x;
        worldBounds.minY += delta.y;
        worldBounds.maxY += delta.y;

        paddedWorldBounds.minX += delta.x;
        paddedWorldBounds.maxX += delta.x;
        paddedWorldBounds.minY += delta.y;
        paddedWorldBounds.maxY += delta.y;

        int obstacles_count = obstacles.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            obstacles[i].center += delta;
            int corners_count = obstacles[i].obstacleCorners.size();
            for (int c = 0; c < corners_count; c++)
            {
                obstacles[i].obstacleCorners[c] += delta;
            }
        }

        int unextended_obstacles_count = unextended_obstacles.size();
        for (int i = 0; i < unextended_obstacles_count; i++)
        {
            unextended_obstacles[i].center += delta;
            int corners_count = unextended_obstacles[i].obstacleCorners.size();
            for (int c = 0; c < corners_count; c++)
            {
                unextended_obstacles[i].obstacleCorners[c] += delta;
            }
        }

        int agent_positions_count = agentPositions.size();
        for (int i = 0; i < agent_positions_count; i++)
        {
            agentPositions[i] += delta;
        }

        int agents_count = agents.size();
        for (int i = 0; i < agents_count; i++)
        {
            agents[i].destination += delta;
            int waypoints_count = agents[i].waypoints.size();
            for (int w = 0; w < waypoints_count; w++)
            {
                agents[i].waypoints[w] += delta;
            }
        }

        navMesh.ShiftOrigin(delta, obstacles);
        pathfinding.ShiftOrigin(delta);
        agentsMover.ShiftOrigin(delta);
    }

    void NavigationSystem::set_static_obstacles_count(int count)
    {
        navMesh.SetStaticObstaclesCount(count);
    }

    void NavigationSystem::configure_streaming_tile_grid(
        float tile_size,
        int tile_cols_count,
        int tile_rows_count,
        Float2 world_center)
    {
        navMesh.ConfigureStreamingTileGrid(tile_size, tile_cols_count, tile_rows_count, world_center);
        update_streaming_world_bounds(world_center);
    }

    void NavigationSystem::disable_streaming_tile_grid()
    {
        navMesh.DisableStreamingTileGrid();
    }

    bool NavigationSystem::update_streaming_world_bounds(Float2 world_center)
    {
        Aabb new_bounds;
        bool changed = navMesh.UpdateStreamingWorldBounds(world_center, new_bounds);
        if (changed)
        {
            worldBounds = new_bounds;
            paddedWorldBounds = new_bounds;
            request_nav_mesh_rebuild("streaming_shift");
        }
        return changed;
    }

    void NavigationSystem::inject_prefetched_nav_tiles(vector<NavMeshTile> &in_tiles, double in_scale)
    {
        navMesh.InjectPrefetchedTiles(in_tiles, in_scale);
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
        navMesh.Create(p_obstacles, p_bounds, p_reason);
        nav_mesh_updated = true;
        nav_mesh_build_count++;
        nav_mesh_rebuild_needed = false;
        nav_mesh_rebuild_reason = "";
        nav_mesh_walkability_update_needed = false;
        nav_mesh_walkability_update_reason = "";
        agentsMover.force_walkable_check_next_step = true;
    }

    void NavigationSystem::update_nav_mesh_walkability(vector<Obstacle> &p_obstacles, const string &p_reason)
    {
        navMesh.UpdateWalkabilityOnly(p_obstacles, p_reason);
        nav_mesh_updated = true;
        nav_mesh_build_count++;
        nav_mesh_walkability_update_needed = false;
        nav_mesh_walkability_update_reason = "";
        agentsMover.force_walkable_check_next_step = true;
    }

    void NavigationSystem::request_nav_mesh_rebuild(const string &p_reason)
    {
        nav_mesh_rebuild_needed = true;
        nav_mesh_rebuild_reason = p_reason;
    }

    void NavigationSystem::request_nav_mesh_walkability_update(const string &p_reason)
    {
        nav_mesh_walkability_update_needed = true;
        nav_mesh_walkability_update_reason = p_reason;
    }

    void NavigationSystem::rebuild_nav_mesh_if_needed()
    {
        if (nav_mesh_rebuild_needed)
        {
            string reason = nav_mesh_rebuild_reason;
            create_nav_mesh(obstacles, paddedWorldBounds, reason);
            if (navMesh.last_build_changed)
            {
                pathfinding.CreateNodes(navMesh);
            }
        }
        else if (nav_mesh_walkability_update_needed)
        {
            string reason = nav_mesh_walkability_update_reason;
            update_nav_mesh_walkability(obstacles, reason);
            if (navMesh.last_build_changed)
            {
                pathfinding.CreateNodes(navMesh);
            }
        }
    }

    void NavigationSystem::update(float delta)
    {
        rebuild_nav_mesh_if_needed();

        agentsMover.MoveAgents(
            agents,
            agentPositions,
            agentTypes,
            largestAgentRadius,
            navMesh,
            pathfinding,
            delta);
    }

    void NavigationSystem::AddAgent(Float2 position, int agentTypeIndex, int unitIndex, float speed)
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
            .wall_contact_steps = 0,
            .corner_repath_cooldown = 0,
            .waypoint_lookahead_cooldown = 0,
            .density = 0.0f,
            .externalSpeedFlag = false,
            .current_triangle = -1};

        agents.push_back(agent);
        agentPositions.push_back(position);
        agentsMover.force_walkable_check_next_step = true;
    }

    void NavigationSystem::on_agents_removed()
    {
        agentsMover.hierarchical_group_crowd_solver.OnAgentsRemoved();
        agentsMover.hierarchical_crowd_solver.OnAgentsRemoved();
        agentsMover.pbd_crowd_solver.OnAgentsRemoved();
        agentsMover.damped_crowd_solver.OnAgentsRemoved();
        agentsMover.force_walkable_check_next_step = true;
    }

    void NavigationSystem::on_agents_removed(const vector<int> &new_indices)
    {
        agentsMover.hierarchical_group_crowd_solver.OnAgentsRemoved(new_indices);
        agentsMover.hierarchical_crowd_solver.OnAgentsRemoved(new_indices);
        agentsMover.pbd_crowd_solver.OnAgentsRemoved(new_indices);
        agentsMover.damped_crowd_solver.OnAgentsRemoved(new_indices);
    }

    bool NavigationSystem::HasPath(int agentIndex)
    {
        return agents[agentIndex].followingPath ||
               agents[agentIndex].destinationUpdateNeeded ||
               agents[agentIndex].searchPathLater;
    }

    void NavigationSystem::SetDestination(int agentIndex, Float2 destination)
    {
        agents[agentIndex].destinationUpdateNeeded = true;
        agents[agentIndex].searchPathLater = false;
        agents[agentIndex].destination = destination;
        agents[agentIndex].wall_contact_steps = 0;
        agents[agentIndex].corner_repath_cooldown = 0;
        agents[agentIndex].waypoint_lookahead_cooldown = 0;
    }

    void NavigationSystem::SetDestinationInstant(int agentIndex, Float2 destination)
    {
        rebuild_nav_mesh_if_needed();

        agents[agentIndex].currentWaypointIndex = 0;
        agents[agentIndex].destination = destination;

        Path path = pathfinding.FindPath(agentPositions[agentIndex], destination, navMesh);

        if (path.success && path.waypoints.size() > 0)
        {
            agents[agentIndex].waypoints = path.waypoints;
            agents[agentIndex].currentWaypointIndex = 0;
            agents[agentIndex].followingPath = true;
            agents[agentIndex].searchPathLater = false;
            agents[agentIndex].destinationUpdateNeeded = false;
        }
        else
        {
            agents[agentIndex].waypoints.clear();
            agents[agentIndex].currentWaypointIndex = 0;
            agents[agentIndex].followingPath = false;
            agents[agentIndex].searchPathLater = true;
            agents[agentIndex].destinationUpdateNeeded = false;
        }

        agents[agentIndex].pathMovementFailuresCount = 0;
        agents[agentIndex].wall_contact_steps = 0;
        agents[agentIndex].corner_repath_cooldown = 0;
        agents[agentIndex].waypoint_lookahead_cooldown = 0;
    }

    void NavigationSystem::stop(int agent_index)
    {
        agents[agent_index].followingPath = false;
        agents[agent_index].searchPathLater = false;
        agents[agent_index].destinationUpdateNeeded = false;
        agents[agent_index].currentWaypointIndex = 0;
        agents[agent_index].destination = agentPositions[agent_index];
        agents[agent_index].pathMovementFailuresCount = 0;
        agents[agent_index].wall_contact_steps = 0;
        agents[agent_index].corner_repath_cooldown = 0;
        agents[agent_index].waypoint_lookahead_cooldown = 0;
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
        return is_obstacle_part_in_unwalkable_navmesh_without_rebuild(obstacle);
    }

    bool NavigationSystem::is_obstacle_part_in_unwalkable_navmesh_without_rebuild(Obstacle &obstacle)
    {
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
        nav_mesh_walkability_update_needed = false;
        nav_mesh_walkability_update_reason = "";
        navMesh.SetStaticObstaclesCount(0);
        navMesh.tiled_fixed_point_builder.Reset();
        navMesh.last_build_changed = false;
        navMesh.pathfinding_needs_sync = true;
        navMesh.pathfinding_can_incremental_sync = false;
        navMesh.flow_field_needs_sync = true;
        navMesh.flow_field_can_incremental_sync = false;
        navMesh.hierarchical_groups_needs_sync = true;
        navMesh.agents_mover_triangle_cache_dirty = true;
        pathfinding.has_synced_nav_mesh = false;
        agentsMover.has_synced_nav_mesh = false;
        agents.clear();
        agentPositions.clear();
        obstacles.clear();
        unextended_obstacles.clear();
        agentsMover.damped_crowd_solver.Reset();
        agentsMover.pbd_crowd_solver.Reset();
        agentsMover.hierarchical_crowd_solver.Reset();
        agentsMover.hierarchical_group_crowd_solver.Reset();
        agentsMover.force_walkable_check_next_step = true;
    }
}
