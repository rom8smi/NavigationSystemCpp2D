#include "nav_mesh_profile_timings.hpp"

namespace rts
{
    NavMeshProfileTimings::NavMeshProfileTimings()
    {
        Clear();
    }

    void NavMeshProfileTimings::Clear()
    {
        has_sample = false;
        all_points_count = 0;
        get_subdivided_world_bound_edges_ms = 0.0;
        points_clear_ms = 0.0;
        add_obstacles_with_constraints_ms = 0.0;
        delaunator_ms = 0.0;
        constrainautor_ms = 0.0;
        all_triangle_bounds_ms = 0.0;
        calculate_triangle_centroids_ms = 0.0;
        calculate_edges_around_points_map_ms = 0.0;
        find_walkable_edges_ms = 0.0;
        find_walkable_triangles_ms = 0.0;
        resolve_obstacle_hull_edges_ms = 0.0;
        calculate_hull_edge_indices_ms = 0.0;
        calculate_smallest_hull_edge_ms = 0.0;
        create_triangulation_search_ms = 0.0;
        create_visited_triangles_ms = 0.0;
        total_ms = 0.0;
    }
}
