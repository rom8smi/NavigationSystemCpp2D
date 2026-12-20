#ifndef RTS_DEBUG_PERFORMANCE_NAVIGATION_SYSTEM_HPP
#define RTS_DEBUG_PERFORMANCE_NAVIGATION_SYSTEM_HPP

#include "rts/navigation/navigation_system.hpp"
#include "debug_performance_agents_mover.hpp"
#include "debug_performance_nav_mesh.hpp"

namespace rts
{
    struct DebugPerformanceNavigationSystem
    {
        DebugPerformanceAgentsMover debug_performance_agents_mover;
        DebugPerformanceNavMesh debug_performance_nav_mesh;
        NavMesh scratch_nav_mesh;
        bool enable_agents_mover;
        bool enable_nav_mesh;
        int last_observed_nav_mesh_build_count;

        DebugPerformanceNavigationSystem();
        void start(
            bool p_enable_agents_mover,
            int p_agents_mover_interval,
            int p_max_samples,
            bool p_enable_nav_mesh,
            int p_initial_nav_mesh_build_count);
        void create_nav_mesh(
            NavigationSystem &navigation_system,
            vector<Obstacle> &p_obstacles,
            Aabb &p_bounds,
            const string &p_reason);
        void update_nav_mesh_walkability(
            NavigationSystem &navigation_system,
            vector<Obstacle> &p_obstacles,
            const string &p_reason);
        void rebuild_nav_mesh_if_needed(NavigationSystem &navigation_system);
        void observe_external_nav_mesh_build(
            NavigationSystem &navigation_system,
            const string &p_reason);
        void update(NavigationSystem &navigation_system, float delta);
        void finish();
    };
}

#endif
