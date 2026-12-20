#include "correctness_nav_mesh_report.hpp"

namespace rts
{
    CorrectnessNavMeshReport::CorrectnessNavMeshReport()
    {
        nav_mesh_builds_analyzed = 0;
        all_points_count = 0;
        all_triangles_count = 0;
        walkable_triangles_count = 0;
        unwalkable_triangles_count = 0;
        obstacles_count = 0;
        failed_constrained_edges_count = 0;
        total_failed_constrained_edges_across_builds = 0;
        duplicate_vertices_count = 0;
        degenerate_triangles_count = 0;
        sliver_triangles_count = 0;
        min_triangle_angle_degrees = 180.0f;
        overlapping_obstacle_pairs_count = 0;
        interior_obstacle_edges_count = 0;
        centroid_walkability_mismatches_count = 0;
        hull_boundary_mismatches_count = 0;
        walkable_components_count = 0;
        enclosed_pockets_count = 0;
        enclosed_pockets_triangle_count = 0;
        enclosed_pockets_area = 0.0f;
        largest_component_area_fraction = 1.0f;
        main_component_id = -1;
        trapped_agents_in_pockets_count = 0;
        unreachable_destinations_count = 0;
        agents_spawned_in_unwalkable_count = 0;
    }
}
