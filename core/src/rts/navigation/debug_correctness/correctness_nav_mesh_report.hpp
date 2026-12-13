#ifndef RTS_CORRECTNESS_NAV_MESH_REPORT_HPP
#define RTS_CORRECTNESS_NAV_MESH_REPORT_HPP

#include <vector>

using namespace std;

namespace rts
{
    struct CorrectnessNavMeshReport
    {
        int nav_mesh_builds_analyzed;
        int all_points_count;
        int all_triangles_count;
        int walkable_triangles_count;
        int unwalkable_triangles_count;
        int obstacles_count;

        int failed_constrained_edges_count;
        int total_failed_constrained_edges_across_builds;
        int duplicate_vertices_count;
        int degenerate_triangles_count;
        int sliver_triangles_count;
        float min_triangle_angle_degrees;

        int overlapping_obstacle_pairs_count;
        int interior_obstacle_edges_count;
        int centroid_walkability_mismatches_count;
        int hull_boundary_mismatches_count;

        int walkable_components_count;
        int enclosed_pockets_count;
        int enclosed_pockets_triangle_count;
        float enclosed_pockets_area;
        float largest_component_area_fraction;
        int main_component_id;
        vector<int> triangle_component_ids;

        int trapped_agents_in_pockets_count;
        int unreachable_destinations_count;
        int agents_spawned_in_unwalkable_count;

        CorrectnessNavMeshReport();
    };
}

#endif
