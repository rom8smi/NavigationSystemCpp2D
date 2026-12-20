#include "debug_performance_nav_mesh.hpp"
#include "rts/debug/profile_timer.hpp"

namespace rts
{
    void DebugPerformanceNavMesh::start()
    {
        File fileCreate;
        fileCreate.open("DebugNavMeshCreate.dat");
        fileCreate.write("# allPointsCount GetSubdividedWorldBoundEdges PointsClear AddObstaclesWithConstraints Delaunator Constrainautor allTriangleBounds CalculateTriangleCentroids CalculateEdgesAroundPointsMap FindWalkableEdges FindWalkableTriangles ResolveObstacleHullEdges CalculateHullEdgeTriangulationEdgeToObstacleIndices CalculateSizeOfSmallestHullEdge CreateTriangulationSearch CreateVisitedTriangles Total\n");
        fileCreate.close();
    }

    void DebugPerformanceNavMesh::WriteTimings(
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
        double total_ms)
    {
        File fileCreate;
        fileCreate.open_append("DebugNavMeshCreate.dat");
        fileCreate.write(
            to_string(all_points_count) + " " +
            to_string(get_subdivided_world_bound_edges_ms) + " " +
            to_string(points_clear_ms) + " " +
            to_string(add_obstacles_with_constraints_ms) + " " +
            to_string(delaunator_ms) + " " +
            to_string(constrainautor_ms) + " " +
            to_string(all_triangle_bounds_ms) + " " +
            to_string(calculate_triangle_centroids_ms) + " " +
            to_string(calculate_edges_around_points_map_ms) + " " +
            to_string(find_walkable_edges_ms) + " " +
            to_string(find_walkable_triangles_ms) + " " +
            to_string(resolve_obstacle_hull_edges_ms) + " " +
            to_string(calculate_hull_edge_indices_ms) + " " +
            to_string(calculate_smallest_hull_edge_ms) + " " +
            to_string(create_triangulation_search_ms) + " " +
            to_string(create_visited_triangles_ms) + " " +
            to_string(total_ms) + "\n");
        fileCreate.close();
    }

    void DebugPerformanceNavMesh::Create(
        NavMesh &nav_mesh,
        vector<Obstacle> &obstacles,
        Aabb &bounds,
        const string &reason)
    {
        double get_subdivided_world_bound_edges_ms = 0.0;
        double points_clear_ms = 0.0;
        double add_obstacles_with_constraints_ms = 0.0;
        double delaunator_ms = 0.0;
        double constrainautor_ms = 0.0;
        double all_triangle_bounds_ms = 0.0;
        double calculate_triangle_centroids_ms = 0.0;
        double calculate_edges_around_points_map_ms = 0.0;
        double find_walkable_edges_ms = 0.0;
        double find_walkable_triangles_ms = 0.0;
        double resolve_obstacle_hull_edges_ms = 0.0;
        double calculate_hull_edge_indices_ms = 0.0;
        double calculate_smallest_hull_edge_ms = 0.0;
        double create_triangulation_search_ms = 0.0;
        double create_visited_triangles_ms = 0.0;
        double total_ms = 0.0;

        nav_mesh.worldBounds = bounds;
        ProfileTimer profile_timer;
        profile_timer.begin(true);

        if (nav_mesh.builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            nav_mesh.totalNumberOfWorldBoundCorners = 0;
            int build_result = nav_mesh.tiled_fixed_point_builder.BuildSlotted(
                obstacles,
                bounds,
                nav_mesh.static_obstacles_count,
                reason,
                nav_mesh.delaunator,
                nav_mesh.allPoints,
                nav_mesh.trianglesWalkability,
                nav_mesh.edgesWalkability,
                nav_mesh.triangle_walkable_region_ids,
                nav_mesh.triangle_coords,
                nav_mesh.allTriangleCentroids,
                nav_mesh.unwalkable_components_count);

            if (build_result == 0)
            {
                nav_mesh.built_obstacles_count = obstacles.size();
                nav_mesh.last_build_changed = false;
                return;
            }

            profile_timer.record_lap_double(add_obstacles_with_constraints_ms);

            nav_mesh.FinalizeTiledBuild();
            nav_mesh.built_obstacles_count = obstacles.size();

            profile_timer.record_lap_double(resolve_obstacle_hull_edges_ms);
            profile_timer.record_total_double(total_ms);
            WriteTimings(
                nav_mesh.GetActivePointsCount(),
                get_subdivided_world_bound_edges_ms,
                points_clear_ms,
                add_obstacles_with_constraints_ms,
                delaunator_ms,
                constrainautor_ms,
                all_triangle_bounds_ms,
                calculate_triangle_centroids_ms,
                calculate_edges_around_points_map_ms,
                find_walkable_edges_ms,
                find_walkable_triangles_ms,
                resolve_obstacle_hull_edges_ms,
                calculate_hull_edge_indices_ms,
                calculate_smallest_hull_edge_ms,
                create_triangulation_search_ms,
                create_visited_triangles_ms,
                total_ms);
            return;
        }

        if (nav_mesh.builder_mode == NavMeshBuilderMode::FIXED_POINT_GRID)
        {
            nav_mesh.tiled_fixed_point_builder.ClearSlottedState();
            nav_mesh.use_halfedge_hull_storage = false;
            nav_mesh.legacy_derived_arrays_dirty = false;
            nav_mesh.last_update_was_incremental = false;
            nav_mesh.totalNumberOfWorldBoundCorners = 0;
            nav_mesh.fixed_point_builder.BuildArrangement(
                obstacles,
                bounds,
                nav_mesh.static_obstacles_count,
                nav_mesh.allPoints,
                nav_mesh.last_constraint_edges,
                nav_mesh.totalNumberOfWorldBoundCorners);
            profile_timer.record_lap_double(add_obstacles_with_constraints_ms);

            nav_mesh.delaunator.Create(nav_mesh.allPoints);
            nav_mesh.delaunator.ClearTemporaryLists();
            profile_timer.record_lap_double(delaunator_ms);

            nav_mesh.constrainautor.Create(nav_mesh.delaunator, nav_mesh.last_constraint_edges, reason);
            profile_timer.record_lap_double(constrainautor_ms);

            nav_mesh.delaunator.GetTriangles(nav_mesh.allTriangles);
            nav_mesh.delaunator.GetEdges(nav_mesh.allEdges);

            nav_mesh.CalculateTriangleCoords();
            profile_timer.record_lap_double(all_triangle_bounds_ms);
            nav_mesh.CalculateTriangleCentroidsArrayOnly();
            profile_timer.record_lap_double(calculate_triangle_centroids_ms);
            nav_mesh.CalculateEdgesAroundPointsMap();
            profile_timer.record_lap_double(calculate_edges_around_points_map_ms);

            nav_mesh.unwalkable_components_count = nav_mesh.fixed_point_builder.ResolveWalkabilityAndComponents(
                nav_mesh.delaunator,
                nav_mesh.constrainautor.consd,
                nav_mesh.allPoints,
                nav_mesh.trianglesWalkability,
                nav_mesh.edgesWalkability,
                nav_mesh.triangle_walkable_region_ids);
            nav_mesh.constrainautor.ClearTemporaryListsKeepConstrainedEdges();
            profile_timer.record_lap_double(find_walkable_edges_ms);

            nav_mesh.obstacleIntersections.resize(nav_mesh.unwalkable_components_count);
            for (int c = 0; c < nav_mesh.unwalkable_components_count; c++)
            {
                nav_mesh.obstacleIntersections[c].clear();
            }

            nav_mesh.FindWalkableTriangles(obstacles);
            profile_timer.record_lap_double(find_walkable_triangles_ms);
            nav_mesh.ResolveObstacleHullEdgesForComponentCount(nav_mesh.unwalkable_components_count);
            profile_timer.record_lap_double(resolve_obstacle_hull_edges_ms);
            nav_mesh.CalculateHullEdgeTriangulationEdgeToObstacleIndices();
            profile_timer.record_lap_double(calculate_hull_edge_indices_ms);
            nav_mesh.CalculateSizeOfSmallestHullEdge();
            profile_timer.record_lap_double(calculate_smallest_hull_edge_ms);
            nav_mesh.CreateTriangulationSearch();
            profile_timer.record_lap_double(create_triangulation_search_ms);
            nav_mesh.CreateVisitedTriangles();
            profile_timer.record_lap_double(create_visited_triangles_ms);
            nav_mesh.built_obstacles_count = obstacles.size();
            nav_mesh.MarkFullBuildCompleted(true);
            profile_timer.record_total_double(total_ms);

            WriteTimings(
                nav_mesh.GetActivePointsCount(),
                get_subdivided_world_bound_edges_ms,
                points_clear_ms,
                add_obstacles_with_constraints_ms,
                delaunator_ms,
                constrainautor_ms,
                all_triangle_bounds_ms,
                calculate_triangle_centroids_ms,
                calculate_edges_around_points_map_ms,
                find_walkable_edges_ms,
                find_walkable_triangles_ms,
                resolve_obstacle_hull_edges_ms,
                calculate_hull_edge_indices_ms,
                calculate_smallest_hull_edge_ms,
                create_triangulation_search_ms,
                create_visited_triangles_ms,
                total_ms);
            return;
        }

        nav_mesh.tiled_fixed_point_builder.ClearSlottedState();
        nav_mesh.use_halfedge_hull_storage = false;
        nav_mesh.legacy_derived_arrays_dirty = false;
        nav_mesh.last_update_was_incremental = false;
        nav_mesh.triangle_walkable_region_ids.clear();
        nav_mesh.unwalkable_components_count = obstacles.size();
        nav_mesh.last_constraint_edges.clear();
        nav_mesh.legacy_builder.BuildArrangement(
            obstacles,
            bounds,
            nav_mesh.allPoints,
            nav_mesh.last_constraint_edges,
            nav_mesh.obstacleIntersections,
            nav_mesh.totalNumberOfWorldBoundCorners);
        profile_timer.record_lap_double(add_obstacles_with_constraints_ms);

        nav_mesh.delaunator.Create(nav_mesh.allPoints);
        nav_mesh.delaunator.ClearTemporaryLists();
        profile_timer.record_lap_double(delaunator_ms);

        nav_mesh.constrainautor.Create(nav_mesh.delaunator, nav_mesh.last_constraint_edges, reason);
        nav_mesh.constrainautor.ClearTemporaryLists();
        profile_timer.record_lap_double(constrainautor_ms);

        nav_mesh.delaunator.GetTriangles(nav_mesh.allTriangles);
        nav_mesh.delaunator.GetEdges(nav_mesh.allEdges);

        nav_mesh.CalculateTriangleCoords();
        profile_timer.record_lap_double(all_triangle_bounds_ms);

        nav_mesh.legacy_builder.CalculateTriangleCentroids(
            nav_mesh.delaunator,
            nav_mesh.allPoints,
            nav_mesh.allTriangles,
            nav_mesh.allTriangleCentroids);
        profile_timer.record_lap_double(calculate_triangle_centroids_ms);
        nav_mesh.CalculateEdgesAroundPointsMap();
        profile_timer.record_lap_double(calculate_edges_around_points_map_ms);
        nav_mesh.legacy_builder.FindWalkableEdges(
            obstacles,
            nav_mesh.worldBounds,
            nav_mesh.delaunator,
            nav_mesh.allPoints,
            nav_mesh.allTriangles,
            nav_mesh.allEdges,
            nav_mesh.allTriangleCentroids,
            nav_mesh.totalNumberOfWorldBoundCorners,
            nav_mesh.trianglesWalkability,
            nav_mesh.edgesWalkability);
        profile_timer.record_lap_double(find_walkable_edges_ms);

        nav_mesh.FindWalkableTriangles(obstacles);
        profile_timer.record_lap_double(find_walkable_triangles_ms);
        nav_mesh.ResolveObstacleHullEdgesForComponentCount(nav_mesh.unwalkable_components_count);
        profile_timer.record_lap_double(resolve_obstacle_hull_edges_ms);
        nav_mesh.CalculateHullEdgeTriangulationEdgeToObstacleIndices();
        profile_timer.record_lap_double(calculate_hull_edge_indices_ms);
        nav_mesh.CalculateSizeOfSmallestHullEdge();
        profile_timer.record_lap_double(calculate_smallest_hull_edge_ms);
        nav_mesh.CreateTriangulationSearch();
        profile_timer.record_lap_double(create_triangulation_search_ms);
        nav_mesh.CreateVisitedTriangles();
        profile_timer.record_lap_double(create_visited_triangles_ms);
        nav_mesh.built_obstacles_count = obstacles.size();
        nav_mesh.MarkFullBuildCompleted(true);
        profile_timer.record_total_double(total_ms);

        WriteTimings(
            nav_mesh.GetActivePointsCount(),
            get_subdivided_world_bound_edges_ms,
            points_clear_ms,
            add_obstacles_with_constraints_ms,
            delaunator_ms,
            constrainautor_ms,
            all_triangle_bounds_ms,
            calculate_triangle_centroids_ms,
            calculate_edges_around_points_map_ms,
            find_walkable_edges_ms,
            find_walkable_triangles_ms,
            resolve_obstacle_hull_edges_ms,
            calculate_hull_edge_indices_ms,
            calculate_smallest_hull_edge_ms,
            create_triangulation_search_ms,
            create_visited_triangles_ms,
            total_ms);
    }

    void DebugPerformanceNavMesh::UpdateWalkabilityOnly(
        NavMesh &nav_mesh,
        vector<Obstacle> &obstacles,
        const string &reason)
    {
        if ((int)obstacles.size() != nav_mesh.built_obstacles_count ||
            (!nav_mesh.use_halfedge_hull_storage && nav_mesh.allTriangles.size() == 0) ||
            (nav_mesh.use_halfedge_hull_storage && !nav_mesh.tiled_fixed_point_builder.slotted_mesh_valid))
        {
            Create(nav_mesh, obstacles, nav_mesh.worldBounds, reason);
            return;
        }

        double get_subdivided_world_bound_edges_ms = 0.0;
        double points_clear_ms = 0.0;
        double add_obstacles_with_constraints_ms = 0.0;
        double delaunator_ms = 0.0;
        double constrainautor_ms = 0.0;
        double all_triangle_bounds_ms = 0.0;
        double calculate_triangle_centroids_ms = 0.0;
        double calculate_edges_around_points_map_ms = 0.0;
        double find_walkable_edges_ms = 0.0;
        double find_walkable_triangles_ms = 0.0;
        double resolve_obstacle_hull_edges_ms = 0.0;
        double calculate_hull_edge_indices_ms = 0.0;
        double calculate_smallest_hull_edge_ms = 0.0;
        double create_triangulation_search_ms = 0.0;
        double create_visited_triangles_ms = 0.0;
        double total_ms = 0.0;

        ProfileTimer profile_timer;
        profile_timer.begin(true);

        if (nav_mesh.builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            int build_result = nav_mesh.tiled_fixed_point_builder.UpdateWalkabilityOnlySlotted(
                obstacles,
                nav_mesh.static_obstacles_count,
                reason,
                nav_mesh.delaunator,
                nav_mesh.allPoints,
                nav_mesh.trianglesWalkability,
                nav_mesh.edgesWalkability,
                nav_mesh.triangle_walkable_region_ids,
                nav_mesh.triangle_coords,
                nav_mesh.allTriangleCentroids,
                nav_mesh.unwalkable_components_count);

            if (build_result == 0)
            {
                nav_mesh.last_build_changed = false;
                return;
            }
            profile_timer.record_lap_double(find_walkable_edges_ms);

            nav_mesh.FinalizeTiledBuild();
            profile_timer.record_lap_double(resolve_obstacle_hull_edges_ms);
            profile_timer.record_total_double(total_ms);
            WriteTimings(
                nav_mesh.GetActivePointsCount(),
                get_subdivided_world_bound_edges_ms,
                points_clear_ms,
                add_obstacles_with_constraints_ms,
                delaunator_ms,
                constrainautor_ms,
                all_triangle_bounds_ms,
                calculate_triangle_centroids_ms,
                calculate_edges_around_points_map_ms,
                find_walkable_edges_ms,
                find_walkable_triangles_ms,
                resolve_obstacle_hull_edges_ms,
                calculate_hull_edge_indices_ms,
                calculate_smallest_hull_edge_ms,
                create_triangulation_search_ms,
                create_visited_triangles_ms,
                total_ms);
            return;
        }

        if (nav_mesh.builder_mode == NavMeshBuilderMode::FIXED_POINT_GRID)
        {
            nav_mesh.fixed_point_builder.ApplyDynamicObstacleStates(obstacles);
            nav_mesh.unwalkable_components_count = nav_mesh.fixed_point_builder.ResolveWalkabilityAndComponents(
                nav_mesh.delaunator,
                nav_mesh.constrainautor.consd,
                nav_mesh.allPoints,
                nav_mesh.trianglesWalkability,
                nav_mesh.edgesWalkability,
                nav_mesh.triangle_walkable_region_ids);
            profile_timer.record_lap_double(find_walkable_edges_ms);

            nav_mesh.obstacleIntersections.resize(nav_mesh.unwalkable_components_count);
            for (int c = 0; c < nav_mesh.unwalkable_components_count; c++)
            {
                nav_mesh.obstacleIntersections[c].clear();
            }
        }
        else
        {
            nav_mesh.unwalkable_components_count = obstacles.size();
            nav_mesh.legacy_builder.FindWalkableEdges(
                obstacles,
                nav_mesh.worldBounds,
                nav_mesh.delaunator,
                nav_mesh.allPoints,
                nav_mesh.allTriangles,
                nav_mesh.allEdges,
                nav_mesh.allTriangleCentroids,
                nav_mesh.totalNumberOfWorldBoundCorners,
                nav_mesh.trianglesWalkability,
                nav_mesh.edgesWalkability);
            profile_timer.record_lap_double(find_walkable_edges_ms);
        }

        nav_mesh.FindWalkableTriangles(obstacles);
        profile_timer.record_lap_double(find_walkable_triangles_ms);
        nav_mesh.ResolveObstacleHullEdgesForComponentCount(nav_mesh.unwalkable_components_count);
        profile_timer.record_lap_double(resolve_obstacle_hull_edges_ms);
        nav_mesh.CalculateHullEdgeTriangulationEdgeToObstacleIndices();
        profile_timer.record_lap_double(calculate_hull_edge_indices_ms);
        nav_mesh.CalculateSizeOfSmallestHullEdge();
        profile_timer.record_lap_double(calculate_smallest_hull_edge_ms);
        nav_mesh.MarkFullBuildCompleted(false);
        profile_timer.record_total_double(total_ms);

        WriteTimings(
            nav_mesh.GetActivePointsCount(),
            get_subdivided_world_bound_edges_ms,
            points_clear_ms,
            add_obstacles_with_constraints_ms,
            delaunator_ms,
            constrainautor_ms,
            all_triangle_bounds_ms,
            calculate_triangle_centroids_ms,
            calculate_edges_around_points_map_ms,
            find_walkable_edges_ms,
            find_walkable_triangles_ms,
            resolve_obstacle_hull_edges_ms,
            calculate_hull_edge_indices_ms,
            calculate_smallest_hull_edge_ms,
            create_triangulation_search_ms,
            create_visited_triangles_ms,
            total_ms);
    }
}
