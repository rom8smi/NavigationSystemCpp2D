#ifndef RTS_DEBUG_PERFORMANCE_NAV_MESH_HPP
#define RTS_DEBUG_PERFORMANCE_NAV_MESH_HPP

#include "rts/navigation/nav_mesh.hpp"
#include "rts/file/file.hpp"

namespace rts
{
    struct DebugPerformanceNavMesh
    {
        void start();
        void WriteTimings(
            int all_points_count,
            double get_subdivided_world_bound_edges_ms,
            double points_clear_ms,
            double add_obstacles_with_constraints_ms,
            double delaunator_ms,
            double constrainautor_ms,
            double all_triangle_bounds_ms,
            double calculate_triangle_centroids_ms,
            double calculate_edges_around_points_map_ms,
            double find_walkable_edges_ms,
            double find_walkable_triangles_ms,
            double resolve_obstacle_hull_edges_ms,
            double calculate_hull_edge_indices_ms,
            double calculate_smallest_hull_edge_ms,
            double create_triangulation_search_ms,
            double create_visited_triangles_ms,
            double total_ms);
        void Create(
            NavMesh &nav_mesh,
            vector<Obstacle> &obstacles,
            Aabb &bounds,
            const string &reason);
        void UpdateWalkabilityOnly(
            NavMesh &nav_mesh,
            vector<Obstacle> &obstacles,
            const string &reason);
    };
}

#endif
