#include "debug_performance_nav_mesh.hpp"

namespace rts
{
    void DebugPerformanceNavMesh::start()
    {
        File fileCreate;
        fileCreate.open("DebugNavMeshCreate.dat");
        fileCreate.write("# allPointsCount GetSubdividedWorldBoundEdges PointsClear AddObstaclesWithConstraints Delaunator Constrainautor allTriangleBounds CalculateTriangleCentroids CalculateEdgesAroundPointsMap FindWalkableEdges FindWalkableTriangles ResolveObstacleHullEdges CalculateHullEdgeTriangulationEdgeToObstacleIndices CalculateSizeOfSmallestHullEdge CreateTriangulationSearch CreateVisitedTriangles Total\n");
        fileCreate.close();
    }

    void DebugPerformanceNavMesh::WriteTimings(const NavMeshProfileTimings &timings)
    {
        if (!timings.has_sample)
        {
            return;
        }

        File fileCreate;
        fileCreate.open_append("DebugNavMeshCreate.dat");
        fileCreate.write(
            to_string(timings.all_points_count) + " " +
            to_string(timings.get_subdivided_world_bound_edges_ms) + " " +
            to_string(timings.points_clear_ms) + " " +
            to_string(timings.add_obstacles_with_constraints_ms) + " " +
            to_string(timings.delaunator_ms) + " " +
            to_string(timings.constrainautor_ms) + " " +
            to_string(timings.all_triangle_bounds_ms) + " " +
            to_string(timings.calculate_triangle_centroids_ms) + " " +
            to_string(timings.calculate_edges_around_points_map_ms) + " " +
            to_string(timings.find_walkable_edges_ms) + " " +
            to_string(timings.find_walkable_triangles_ms) + " " +
            to_string(timings.resolve_obstacle_hull_edges_ms) + " " +
            to_string(timings.calculate_hull_edge_indices_ms) + " " +
            to_string(timings.calculate_smallest_hull_edge_ms) + " " +
            to_string(timings.create_triangulation_search_ms) + " " +
            to_string(timings.create_visited_triangles_ms) + " " +
            to_string(timings.total_ms) + "\n");
        fileCreate.close();
    }

    void DebugPerformanceNavMesh::Create(
        NavMesh &nav_mesh,
        vector<Obstacle> &obstacles,
        Aabb &bounds,
        const string &reason)
    {
        bool prev_collect = nav_mesh.collect_profile_timings;
        nav_mesh.collect_profile_timings = true;
        nav_mesh.Create(obstacles, bounds, reason);
        nav_mesh.collect_profile_timings = prev_collect;
        WriteTimings(nav_mesh.last_profile_timings);
    }

    void DebugPerformanceNavMesh::UpdateWalkabilityOnly(
        NavMesh &nav_mesh,
        vector<Obstacle> &obstacles,
        const string &reason)
    {
        bool prev_collect = nav_mesh.collect_profile_timings;
        nav_mesh.collect_profile_timings = true;
        nav_mesh.UpdateWalkabilityOnly(obstacles, reason);
        nav_mesh.collect_profile_timings = prev_collect;
        WriteTimings(nav_mesh.last_profile_timings);
    }
}
