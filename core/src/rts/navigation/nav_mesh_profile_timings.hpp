#ifndef RTS_NAV_MESH_PROFILE_TIMINGS_HPP
#define RTS_NAV_MESH_PROFILE_TIMINGS_HPP

namespace rts
{
    struct NavMeshProfileTimings
    {
        bool has_sample;
        int all_points_count;
        double get_subdivided_world_bound_edges_ms;
        double points_clear_ms;
        double add_obstacles_with_constraints_ms;
        double delaunator_ms;
        double constrainautor_ms;
        double all_triangle_bounds_ms;
        double calculate_triangle_centroids_ms;
        double calculate_edges_around_points_map_ms;
        double find_walkable_edges_ms;
        double find_walkable_triangles_ms;
        double resolve_obstacle_hull_edges_ms;
        double calculate_hull_edge_indices_ms;
        double calculate_smallest_hull_edge_ms;
        double create_triangulation_search_ms;
        double create_visited_triangles_ms;
        double total_ms;

        NavMeshProfileTimings();
        void Clear();
    };
}

#endif
