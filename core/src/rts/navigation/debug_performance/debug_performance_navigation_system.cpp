#include "debug_performance_navigation_system.hpp"

namespace rts
{
    DebugPerformanceNavigationSystem::DebugPerformanceNavigationSystem()
    {
        enable_agents_mover = false;
        enable_nav_mesh = false;
        last_observed_nav_mesh_build_count = 0;
    }

    void DebugPerformanceNavigationSystem::start(
        bool p_enable_agents_mover,
        int p_agents_mover_interval,
        int p_max_samples,
        bool p_enable_nav_mesh,
        int p_initial_nav_mesh_build_count)
    {
        enable_agents_mover = p_enable_agents_mover;
        enable_nav_mesh = p_enable_nav_mesh;
        last_observed_nav_mesh_build_count = p_initial_nav_mesh_build_count;

        if (enable_agents_mover)
        {
            debug_performance_agents_mover.start(p_agents_mover_interval, p_max_samples);
        }

        if (enable_nav_mesh)
        {
            debug_performance_nav_mesh.start();
        }
    }

    void DebugPerformanceNavigationSystem::create_nav_mesh(
        NavigationSystem &navigation_system,
        vector<Obstacle> &p_obstacles,
        Aabb &p_bounds,
        const string &p_reason)
    {
        navigation_system.paddedWorldBounds = p_bounds;
        if (enable_nav_mesh)
        {
            debug_performance_nav_mesh.Create(navigation_system.navMesh, p_obstacles, p_bounds, p_reason);
        }
        else
        {
            navigation_system.navMesh.Create(p_obstacles, p_bounds, p_reason);
        }
        navigation_system.nav_mesh_updated = true;
        navigation_system.nav_mesh_build_count++;
        last_observed_nav_mesh_build_count = navigation_system.nav_mesh_build_count;
        navigation_system.nav_mesh_rebuild_needed = false;
        navigation_system.nav_mesh_rebuild_reason = "";
        navigation_system.nav_mesh_walkability_update_needed = false;
        navigation_system.nav_mesh_walkability_update_reason = "";
        navigation_system.agentsMover.force_walkable_check_next_step = true;
    }

    void DebugPerformanceNavigationSystem::update_nav_mesh_walkability(
        NavigationSystem &navigation_system,
        vector<Obstacle> &p_obstacles,
        const string &p_reason)
    {
        if (enable_nav_mesh)
        {
            debug_performance_nav_mesh.UpdateWalkabilityOnly(navigation_system.navMesh, p_obstacles, p_reason);
        }
        else
        {
            navigation_system.navMesh.UpdateWalkabilityOnly(p_obstacles, p_reason);
        }
        navigation_system.nav_mesh_updated = true;
        navigation_system.nav_mesh_build_count++;
        last_observed_nav_mesh_build_count = navigation_system.nav_mesh_build_count;
        navigation_system.nav_mesh_walkability_update_needed = false;
        navigation_system.nav_mesh_walkability_update_reason = "";
        navigation_system.agentsMover.force_walkable_check_next_step = true;
    }

    void DebugPerformanceNavigationSystem::rebuild_nav_mesh_if_needed(NavigationSystem &navigation_system)
    {
        if (navigation_system.nav_mesh_rebuild_needed)
        {
            string reason = navigation_system.nav_mesh_rebuild_reason;
            int prev_build_version = navigation_system.navMesh.build_version;
            create_nav_mesh(navigation_system, navigation_system.obstacles, navigation_system.paddedWorldBounds, reason);
            if (navigation_system.navMesh.build_version != prev_build_version)
            {
                navigation_system.pathfinding.CreateNodes(navigation_system.navMesh);
            }
        }
        else if (navigation_system.nav_mesh_walkability_update_needed)
        {
            string reason = navigation_system.nav_mesh_walkability_update_reason;
            int prev_build_version = navigation_system.navMesh.build_version;
            update_nav_mesh_walkability(navigation_system, navigation_system.obstacles, reason);
            if (navigation_system.navMesh.build_version != prev_build_version)
            {
                navigation_system.pathfinding.CreateNodes(navigation_system.navMesh);
            }
        }
    }

    void DebugPerformanceNavigationSystem::observe_external_nav_mesh_build(
        NavigationSystem &navigation_system,
        const string &p_reason)
    {
        if (navigation_system.nav_mesh_build_count != last_observed_nav_mesh_build_count)
        {
            last_observed_nav_mesh_build_count = navigation_system.nav_mesh_build_count;
            if (enable_nav_mesh)
            {
                vector<Obstacle> obstacles_copy = navigation_system.obstacles;
                Aabb bounds_copy = navigation_system.paddedWorldBounds;
                scratch_nav_mesh.builder_mode = navigation_system.navMesh.builder_mode;
                scratch_nav_mesh.SetStaticObstaclesCount(navigation_system.navMesh.static_obstacles_count);
                if (navigation_system.navMesh.tiled_fixed_point_builder.streaming_enabled)
                {
                    if (!scratch_nav_mesh.tiled_fixed_point_builder.streaming_enabled ||
                        scratch_nav_mesh.tiled_fixed_point_builder.streaming_tile_size !=
                            navigation_system.navMesh.tiled_fixed_point_builder.streaming_tile_size ||
                        scratch_nav_mesh.tiled_fixed_point_builder.streaming_tile_cols !=
                            navigation_system.navMesh.tiled_fixed_point_builder.streaming_tile_cols ||
                        scratch_nav_mesh.tiled_fixed_point_builder.streaming_tile_rows !=
                            navigation_system.navMesh.tiled_fixed_point_builder.streaming_tile_rows)
                    {
                        Float2 bounds_center = Float2(
                            0.5f * (bounds_copy.minX + bounds_copy.maxX),
                            0.5f * (bounds_copy.minY + bounds_copy.maxY));
                        scratch_nav_mesh.ConfigureStreamingTileGrid(
                            navigation_system.navMesh.tiled_fixed_point_builder.streaming_tile_size,
                            navigation_system.navMesh.tiled_fixed_point_builder.streaming_tile_cols,
                            navigation_system.navMesh.tiled_fixed_point_builder.streaming_tile_rows,
                            bounds_center);
                    }
                }
                else if (scratch_nav_mesh.tiled_fixed_point_builder.streaming_enabled)
                {
                    scratch_nav_mesh.DisableStreamingTileGrid();
                }
                debug_performance_nav_mesh.Create(scratch_nav_mesh, obstacles_copy, bounds_copy, p_reason);
            }
        }
    }

    void DebugPerformanceNavigationSystem::update(NavigationSystem &navigation_system, float delta)
    {
        rebuild_nav_mesh_if_needed(navigation_system);

        if (enable_agents_mover)
        {
            debug_performance_agents_mover.update(
                navigation_system.agentsMover,
                navigation_system.agents,
                navigation_system.agentPositions,
                navigation_system.agentTypes,
                navigation_system.largestAgentRadius,
                navigation_system.navMesh,
                navigation_system.pathfinding,
                delta);
        }
        else
        {
            navigation_system.agentsMover.MoveAgents(
                navigation_system.agents,
                navigation_system.agentPositions,
                navigation_system.agentTypes,
                navigation_system.largestAgentRadius,
                navigation_system.navMesh,
                navigation_system.pathfinding,
                delta);
        }
    }

    void DebugPerformanceNavigationSystem::finish()
    {
        debug_performance_agents_mover.finish();
    }
}
