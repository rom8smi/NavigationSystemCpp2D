#include "debug_performance_nav_mesh.hpp"
#include "rts/math/math_utils.hpp"
#include <chrono>

namespace rts
{
    void DebugPerformanceNavMesh::start()
    {
        File fileCreate;
        fileCreate.open("DebugNavMeshCreate.dat");
        fileCreate.write("# allPointsCount GetSubdividedWorldBoundEdges PointsClear AddObstaclesWithConstraints Delaunator Constrainautor allTriangleBounds CalculateTriangleCentroids CalculateEdgesAroundPointsMap FindWalkableEdges FindWalkableTriangles ResolveObstacleHullEdges CalculateHullEdgeTriangulationEdgeToObstacleIndices CalculateSizeOfSmallestHullEdge CreateTriangulationSearch CreateVisitedTriangles Total\n");
        fileCreate.close();
    }

    void DebugPerformanceNavMesh::Create(
        NavMesh &nav_mesh,
        vector<Obstacle> &obstacles,
        Aabb &bounds,
        const string &reason)
    {
        const auto t_initial = std::chrono::high_resolution_clock::now();
        nav_mesh.worldBounds = bounds;
        std::chrono::high_resolution_clock::time_point t_get_subdivided_world_bound_edges = t_initial;
        std::chrono::high_resolution_clock::time_point t_points_clear = t_initial;
        std::chrono::high_resolution_clock::time_point t_add_obstacles = t_initial;
        std::chrono::high_resolution_clock::time_point t_delaunator = t_initial;
        std::chrono::high_resolution_clock::time_point t_constrainautor = t_initial;
        std::chrono::high_resolution_clock::time_point t_all_triangle_bounds = t_initial;
        std::chrono::high_resolution_clock::time_point t_calculate_triangle_centroids = t_initial;
        std::chrono::high_resolution_clock::time_point t_calculate_edges_around_points_map = t_initial;
        std::chrono::high_resolution_clock::time_point t_find_walkable_edges = t_initial;
        std::chrono::high_resolution_clock::time_point t_find_walkable_triangles = t_initial;
        std::chrono::high_resolution_clock::time_point t_resolve_obstacle_hull_edges = t_initial;
        std::chrono::high_resolution_clock::time_point t_calculate_hull_edge_indices = t_initial;
        std::chrono::high_resolution_clock::time_point t_calculate_smallest_hull_edge = t_initial;
        std::chrono::high_resolution_clock::time_point t_create_triangulation_search = t_initial;
        std::chrono::high_resolution_clock::time_point t_create_visited_triangles = t_initial;

        if (nav_mesh.builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            nav_mesh.totalNumberOfWorldBoundCorners = 0;
            t_get_subdivided_world_bound_edges = std::chrono::high_resolution_clock::now();
            t_points_clear = t_get_subdivided_world_bound_edges;

            int build_result = nav_mesh.tiled_fixed_point_builder.BuildSlotted(
                obstacles,
                bounds,
                nav_mesh.static_obstacles_count,
                nav_mesh.static_obstacles_version,
                reason,
                nav_mesh.delaunator,
                nav_mesh.allPoints,
                nav_mesh.trianglesWalkability,
                nav_mesh.edgesWalkability,
                nav_mesh.triangle_walkable_region_ids,
                nav_mesh.triangle_coords,
                nav_mesh.allTriangleCentroids,
                nav_mesh.unwalkable_components_count);
            t_add_obstacles = std::chrono::high_resolution_clock::now();

            if (build_result == 0)
            {
                nav_mesh.built_obstacles_count = obstacles.size();
                return;
            }

            t_delaunator = t_add_obstacles;
            t_constrainautor = t_add_obstacles;
            t_all_triangle_bounds = t_add_obstacles;
            t_calculate_triangle_centroids = t_add_obstacles;
            t_calculate_edges_around_points_map = t_add_obstacles;

            nav_mesh.use_halfedge_hull_storage = true;
            nav_mesh.legacy_derived_arrays_dirty = true;
            if ((int)nav_mesh.obstacleIntersections.size() < nav_mesh.unwalkable_components_count)
            {
                nav_mesh.obstacleIntersections.resize(nav_mesh.unwalkable_components_count);
            }
            t_find_walkable_edges = std::chrono::high_resolution_clock::now();
            t_find_walkable_triangles = t_find_walkable_edges;

            if (!nav_mesh.tiled_fixed_point_builder.last_build_was_incremental)
            {
                nav_mesh.incremental_epoch = nav_mesh.tiled_fixed_point_builder.incremental_epoch;
                nav_mesh.last_update_was_incremental = false;
                for (int c = 0; c < nav_mesh.unwalkable_components_count; c++)
                {
                    nav_mesh.obstacleIntersections[c].clear();
                }
                nav_mesh.RebuildHalfedgeHullStorageFull();
                int tri_cap = nav_mesh.trianglesWalkability.size();
                nav_mesh.visitedTriangles.assign(tri_cap, false);
                nav_mesh.topology_version++;
            }
            else
            {
                nav_mesh.last_update_was_incremental = true;
                nav_mesh.ApplyIncrementalTiledPostProcess();
                int tri_cap = nav_mesh.trianglesWalkability.size();
                if ((int)nav_mesh.visitedTriangles.size() < tri_cap)
                {
                    nav_mesh.visitedTriangles.resize(tri_cap, false);
                }
                if (build_result == 2)
                {
                    nav_mesh.topology_version++;
                }
            }
            t_resolve_obstacle_hull_edges = std::chrono::high_resolution_clock::now();
            t_calculate_hull_edge_indices = t_resolve_obstacle_hull_edges;
            t_calculate_smallest_hull_edge = t_resolve_obstacle_hull_edges;
            t_create_triangulation_search = t_resolve_obstacle_hull_edges;
            t_create_visited_triangles = t_resolve_obstacle_hull_edges;
            nav_mesh.built_obstacles_count = obstacles.size();
            nav_mesh.build_version++;
        }
        else if (nav_mesh.builder_mode == NavMeshBuilderMode::FIXED_POINT_GRID)
        {
            nav_mesh.use_halfedge_hull_storage = false;
            nav_mesh.legacy_derived_arrays_dirty = false;
            nav_mesh.last_update_was_incremental = false;
            nav_mesh.incremental_epoch++;
            nav_mesh.totalNumberOfWorldBoundCorners = 0;
            t_get_subdivided_world_bound_edges = std::chrono::high_resolution_clock::now();
            t_points_clear = t_get_subdivided_world_bound_edges;

            nav_mesh.fixed_point_builder.BuildArrangement(
                obstacles,
                bounds,
                nav_mesh.static_obstacles_count,
                nav_mesh.static_obstacles_version,
                nav_mesh.allPoints,
                nav_mesh.last_constraint_edges,
                nav_mesh.totalNumberOfWorldBoundCorners);
            t_add_obstacles = std::chrono::high_resolution_clock::now();

            nav_mesh.delaunator.Create(nav_mesh.allPoints);
            nav_mesh.delaunator.ClearTemporaryLists();
            t_delaunator = std::chrono::high_resolution_clock::now();

            nav_mesh.constrainautor.Create(nav_mesh.delaunator, nav_mesh.last_constraint_edges, reason);
            t_constrainautor = std::chrono::high_resolution_clock::now();

            nav_mesh.delaunator.GetTriangles(nav_mesh.allTriangles);
            nav_mesh.delaunator.GetEdges(nav_mesh.allEdges);
            nav_mesh.CalculateTriangleBounds();
            t_all_triangle_bounds = std::chrono::high_resolution_clock::now();

            nav_mesh.CalculateTriangleCentroidsArrayOnly();
            t_calculate_triangle_centroids = std::chrono::high_resolution_clock::now();

            nav_mesh.CalculateEdgesAroundPointsMap();
            t_calculate_edges_around_points_map = std::chrono::high_resolution_clock::now();

            nav_mesh.unwalkable_components_count = nav_mesh.fixed_point_builder.ResolveWalkabilityAndComponents(
                nav_mesh.delaunator,
                nav_mesh.constrainautor.consd,
                nav_mesh.allPoints,
                nav_mesh.trianglesWalkability,
                nav_mesh.edgesWalkability,
                nav_mesh.triangle_walkable_region_ids);
            nav_mesh.constrainautor.ClearTemporaryListsKeepConstrainedEdges();
            nav_mesh.obstacleIntersections.resize(nav_mesh.unwalkable_components_count);
            for (int c = 0; c < nav_mesh.unwalkable_components_count; c++)
            {
                nav_mesh.obstacleIntersections[c].clear();
            }
            t_find_walkable_edges = std::chrono::high_resolution_clock::now();

            nav_mesh.FindWalkableTriangles(obstacles);
            t_find_walkable_triangles = std::chrono::high_resolution_clock::now();

            nav_mesh.ResolveObstacleHullEdgesForComponentCount(nav_mesh.unwalkable_components_count);
            t_resolve_obstacle_hull_edges = std::chrono::high_resolution_clock::now();

            nav_mesh.CalculateHullEdgeTriangulationEdgeToObstacleIndices();
            t_calculate_hull_edge_indices = std::chrono::high_resolution_clock::now();

            nav_mesh.CalculateSizeOfSmallestHullEdge();
            t_calculate_smallest_hull_edge = std::chrono::high_resolution_clock::now();

            nav_mesh.CreateTriangulationSearch();
            t_create_triangulation_search = std::chrono::high_resolution_clock::now();

            nav_mesh.CreateVisitedTriangles();
            t_create_visited_triangles = std::chrono::high_resolution_clock::now();
            nav_mesh.built_obstacles_count = obstacles.size();
            nav_mesh.build_version++;
            nav_mesh.topology_version++;
        }
        else
        {
            nav_mesh.use_halfedge_hull_storage = false;
            nav_mesh.legacy_derived_arrays_dirty = false;
            nav_mesh.last_update_was_incremental = false;
            nav_mesh.incremental_epoch++;
            nav_mesh.triangle_walkable_region_ids.clear();
            nav_mesh.unwalkable_components_count = obstacles.size();

            vector<Float2> world_bound_corners = nav_mesh.legacy_builder.GetSubdividedWorldBoundEdges(obstacles, bounds);
            nav_mesh.totalNumberOfWorldBoundCorners = world_bound_corners.size();
            t_get_subdivided_world_bound_edges = std::chrono::high_resolution_clock::now();

            nav_mesh.allPoints.clear();
            nav_mesh.legacy_builder.obstacleWalkabilityIndices.clear();
            nav_mesh.legacy_builder.isObstacleCornerIntersectingWithWorldBounds.clear();
            int world_bound_corners_count = world_bound_corners.size();
            for (int i = 0; i < world_bound_corners_count; i++)
            {
                nav_mesh.allPoints.push_back(world_bound_corners[i]);
                nav_mesh.legacy_builder.obstacleWalkabilityIndices.push_back(-1);
                nav_mesh.legacy_builder.isObstacleCornerIntersectingWithWorldBounds.push_back(false);
            }
            t_points_clear = std::chrono::high_resolution_clock::now();

            nav_mesh.last_constraint_edges.clear();
            if (obstacles.size() > 0)
            {
                nav_mesh.legacy_builder.AddObstaclesWithConstraints(
                    obstacles,
                    nav_mesh.last_constraint_edges,
                    nav_mesh.allPoints,
                    nav_mesh.legacy_builder.obstacleWalkabilityIndices,
                    nav_mesh.obstacleIntersections,
                    nav_mesh.legacy_builder.isObstacleCornerIntersectingWithWorldBounds);
            }
            else
            {
                nav_mesh.obstacleIntersections.clear();
            }
            t_add_obstacles = std::chrono::high_resolution_clock::now();

            nav_mesh.delaunator.Create(nav_mesh.allPoints);
            nav_mesh.delaunator.ClearTemporaryLists();
            t_delaunator = std::chrono::high_resolution_clock::now();

            nav_mesh.constrainautor.Create(nav_mesh.delaunator, nav_mesh.last_constraint_edges, reason);
            nav_mesh.constrainautor.ClearTemporaryLists();
            t_constrainautor = std::chrono::high_resolution_clock::now();

            nav_mesh.delaunator.GetTriangles(nav_mesh.allTriangles);
            nav_mesh.delaunator.GetEdges(nav_mesh.allEdges);
            nav_mesh.CalculateTriangleBounds();
            t_all_triangle_bounds = std::chrono::high_resolution_clock::now();

            nav_mesh.legacy_builder.CalculateTriangleCentroids(
                nav_mesh.delaunator,
                nav_mesh.allPoints,
                nav_mesh.allTriangles,
                nav_mesh.allTriangleCentroids);
            t_calculate_triangle_centroids = std::chrono::high_resolution_clock::now();

            nav_mesh.CalculateEdgesAroundPointsMap();
            t_calculate_edges_around_points_map = std::chrono::high_resolution_clock::now();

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
            t_find_walkable_edges = std::chrono::high_resolution_clock::now();

            nav_mesh.FindWalkableTriangles(obstacles);
            t_find_walkable_triangles = std::chrono::high_resolution_clock::now();

            nav_mesh.ResolveObstacleHullEdges(obstacles);
            t_resolve_obstacle_hull_edges = std::chrono::high_resolution_clock::now();

            nav_mesh.CalculateHullEdgeTriangulationEdgeToObstacleIndices();
            t_calculate_hull_edge_indices = std::chrono::high_resolution_clock::now();

            nav_mesh.CalculateSizeOfSmallestHullEdge();
            t_calculate_smallest_hull_edge = std::chrono::high_resolution_clock::now();

            nav_mesh.CreateTriangulationSearch();
            t_create_triangulation_search = std::chrono::high_resolution_clock::now();

            nav_mesh.CreateVisitedTriangles();
            t_create_visited_triangles = std::chrono::high_resolution_clock::now();
            nav_mesh.built_obstacles_count = obstacles.size();
            nav_mesh.build_version++;
            nav_mesh.topology_version++;
        }

        const int allPointsCount = nav_mesh.GetActivePointsCount();
        const double dt_GetSubdividedWorldBoundEdges = std::chrono::duration<double, std::milli>(t_get_subdivided_world_bound_edges - t_initial).count();
        const double dt_PointsClear = std::chrono::duration<double, std::milli>(t_points_clear - t_get_subdivided_world_bound_edges).count();
        const double dt_AddObstaclesWithConstraints = std::chrono::duration<double, std::milli>(t_add_obstacles - t_points_clear).count();
        const double dt_Delaunator = std::chrono::duration<double, std::milli>(t_delaunator - t_add_obstacles).count();
        const double dt_Constrainautor = std::chrono::duration<double, std::milli>(t_constrainautor - t_delaunator).count();
        const double dt_allTriangleBounds = std::chrono::duration<double, std::milli>(t_all_triangle_bounds - t_constrainautor).count();
        const double dt_CalculateTriangleCentroids = std::chrono::duration<double, std::milli>(t_calculate_triangle_centroids - t_all_triangle_bounds).count();
        const double dt_CalculateEdgesAroundPointsMap = std::chrono::duration<double, std::milli>(t_calculate_edges_around_points_map - t_calculate_triangle_centroids).count();
        const double dt_FindWalkableEdges = std::chrono::duration<double, std::milli>(t_find_walkable_edges - t_calculate_edges_around_points_map).count();
        const double dt_FindWalkableTriangles = std::chrono::duration<double, std::milli>(t_find_walkable_triangles - t_find_walkable_edges).count();
        const double dt_ResolveObstacleHullEdges = std::chrono::duration<double, std::milli>(t_resolve_obstacle_hull_edges - t_find_walkable_triangles).count();
        const double dt_CalculateHullEdgeTriangulationEdgeToObstacleIndices = std::chrono::duration<double, std::milli>(t_calculate_hull_edge_indices - t_resolve_obstacle_hull_edges).count();
        const double dt_CalculateSizeOfSmallestHullEdge = std::chrono::duration<double, std::milli>(t_calculate_smallest_hull_edge - t_calculate_hull_edge_indices).count();
        const double dt_CreateTriangulationSearch = std::chrono::duration<double, std::milli>(t_create_triangulation_search - t_calculate_smallest_hull_edge).count();
        const double dt_CreateVisitedTriangles = std::chrono::duration<double, std::milli>(t_create_visited_triangles - t_create_triangulation_search).count();
        const double dt_Total = std::chrono::duration<double, std::milli>(t_create_visited_triangles - t_initial).count();

        File fileCreate;
        fileCreate.open_append("DebugNavMeshCreate.dat");
        fileCreate.write(
            to_string(allPointsCount) + " " +
            to_string(dt_GetSubdividedWorldBoundEdges) + " " +
            to_string(dt_PointsClear) + " " +
            to_string(dt_AddObstaclesWithConstraints) + " " +
            to_string(dt_Delaunator) + " " +
            to_string(dt_Constrainautor) + " " +
            to_string(dt_allTriangleBounds) + " " +
            to_string(dt_CalculateTriangleCentroids) + " " +
            to_string(dt_CalculateEdgesAroundPointsMap) + " " +
            to_string(dt_FindWalkableEdges) + " " +
            to_string(dt_FindWalkableTriangles) + " " +
            to_string(dt_ResolveObstacleHullEdges) + " " +
            to_string(dt_CalculateHullEdgeTriangulationEdgeToObstacleIndices) + " " +
            to_string(dt_CalculateSizeOfSmallestHullEdge) + " " +
            to_string(dt_CreateTriangulationSearch) + " " +
            to_string(dt_CreateVisitedTriangles) + " " +
            to_string(dt_Total) + "\n");
        fileCreate.close();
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
            Aabb bounds_copy = nav_mesh.worldBounds;
            Create(nav_mesh, obstacles, bounds_copy, reason);
            return;
        }

        const auto t_initial = std::chrono::high_resolution_clock::now();

        if (nav_mesh.builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            int build_result = nav_mesh.tiled_fixed_point_builder.UpdateWalkabilityOnlySlotted(
                obstacles,
                nav_mesh.static_obstacles_count,
                nav_mesh.static_obstacles_version,
                reason,
                nav_mesh.delaunator,
                nav_mesh.allPoints,
                nav_mesh.trianglesWalkability,
                nav_mesh.edgesWalkability,
                nav_mesh.triangle_walkable_region_ids,
                nav_mesh.triangle_coords,
                nav_mesh.allTriangleCentroids,
                nav_mesh.unwalkable_components_count);
            const auto t_find_walkable_edges = std::chrono::high_resolution_clock::now();

            if (build_result == 0)
            {
                return;
            }

            nav_mesh.use_halfedge_hull_storage = true;
            nav_mesh.legacy_derived_arrays_dirty = true;
            if ((int)nav_mesh.obstacleIntersections.size() < nav_mesh.unwalkable_components_count)
            {
                nav_mesh.obstacleIntersections.resize(nav_mesh.unwalkable_components_count);
            }

            if (!nav_mesh.tiled_fixed_point_builder.last_build_was_incremental)
            {
                nav_mesh.incremental_epoch = nav_mesh.tiled_fixed_point_builder.incremental_epoch;
                nav_mesh.last_update_was_incremental = false;
                for (int c = 0; c < nav_mesh.unwalkable_components_count; c++)
                {
                    nav_mesh.obstacleIntersections[c].clear();
                }
                nav_mesh.RebuildHalfedgeHullStorageFull();
                int tri_cap = nav_mesh.trianglesWalkability.size();
                nav_mesh.visitedTriangles.assign(tri_cap, false);
                nav_mesh.topology_version++;
            }
            else
            {
                nav_mesh.last_update_was_incremental = true;
                nav_mesh.ApplyIncrementalTiledPostProcess();
                int tri_cap = nav_mesh.trianglesWalkability.size();
                if ((int)nav_mesh.visitedTriangles.size() < tri_cap)
                {
                    nav_mesh.visitedTriangles.resize(tri_cap, false);
                }
                if (build_result == 2)
                {
                    nav_mesh.topology_version++;
                }
            }
            const auto t_done = std::chrono::high_resolution_clock::now();
            nav_mesh.build_version++;
            const int allPointsCount = nav_mesh.GetActivePointsCount();
            const double dt_find_walkable_edges = std::chrono::duration<double, std::milli>(t_find_walkable_edges - t_initial).count();
            const double dt_resolve_obstacle_hull_edges = std::chrono::duration<double, std::milli>(t_done - t_find_walkable_edges).count();
            const double dt_total = std::chrono::duration<double, std::milli>(t_done - t_initial).count();

            File fileCreate;
            fileCreate.open_append("DebugNavMeshCreate.dat");
            fileCreate.write(
                to_string(allPointsCount) + " 0.000000 0.000000 0.000000 0.000000 0.000000 0.000000 0.000000 0.000000 " +
                to_string(dt_find_walkable_edges) + " 0.000000 " +
                to_string(dt_resolve_obstacle_hull_edges) + " 0.000000 0.000000 0.000000 0.000000 " +
                to_string(dt_total) + "\n");
            fileCreate.close();
            return;
        }
        else if (nav_mesh.builder_mode == NavMeshBuilderMode::FIXED_POINT_GRID)
        {
            nav_mesh.fixed_point_builder.ApplyDynamicObstacleStates(obstacles);
            nav_mesh.unwalkable_components_count = nav_mesh.fixed_point_builder.ResolveWalkabilityAndComponents(
                nav_mesh.delaunator,
                nav_mesh.constrainautor.consd,
                nav_mesh.allPoints,
                nav_mesh.trianglesWalkability,
                nav_mesh.edgesWalkability,
                nav_mesh.triangle_walkable_region_ids);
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
        }
        const auto t_find_walkable_edges = std::chrono::high_resolution_clock::now();

        nav_mesh.FindWalkableTriangles(obstacles);
        const auto t_find_walkable_triangles = std::chrono::high_resolution_clock::now();

        nav_mesh.ResolveObstacleHullEdgesForComponentCount(nav_mesh.unwalkable_components_count);
        const auto t_resolve_obstacle_hull_edges = std::chrono::high_resolution_clock::now();

        nav_mesh.CalculateHullEdgeTriangulationEdgeToObstacleIndices();
        const auto t_calculate_hull_edge_indices = std::chrono::high_resolution_clock::now();

        nav_mesh.CalculateSizeOfSmallestHullEdge();
        const auto t_calculate_smallest_hull_edge = std::chrono::high_resolution_clock::now();

        nav_mesh.build_version++;

        const int allPointsCount = nav_mesh.GetActivePointsCount();
        const double dt_find_walkable_edges = std::chrono::duration<double, std::milli>(t_find_walkable_edges - t_initial).count();
        const double dt_find_walkable_triangles = std::chrono::duration<double, std::milli>(t_find_walkable_triangles - t_find_walkable_edges).count();
        const double dt_resolve_obstacle_hull_edges = std::chrono::duration<double, std::milli>(t_resolve_obstacle_hull_edges - t_find_walkable_triangles).count();
        const double dt_calculate_hull_edge_indices = std::chrono::duration<double, std::milli>(t_calculate_hull_edge_indices - t_resolve_obstacle_hull_edges).count();
        const double dt_calculate_smallest_hull_edge = std::chrono::duration<double, std::milli>(t_calculate_smallest_hull_edge - t_calculate_hull_edge_indices).count();
        const double dt_total = std::chrono::duration<double, std::milli>(t_calculate_smallest_hull_edge - t_initial).count();

        File fileCreate;
        fileCreate.open_append("DebugNavMeshCreate.dat");
        fileCreate.write(
            to_string(allPointsCount) + " 0.000000 0.000000 0.000000 0.000000 0.000000 0.000000 0.000000 0.000000 " +
            to_string(dt_find_walkable_edges) + " " +
            to_string(dt_find_walkable_triangles) + " " +
            to_string(dt_resolve_obstacle_hull_edges) + " " +
            to_string(dt_calculate_hull_edge_indices) + " " +
            to_string(dt_calculate_smallest_hull_edge) + " 0.000000 0.000000 " +
            to_string(dt_total) + "\n");
        fileCreate.close();
    }
}
