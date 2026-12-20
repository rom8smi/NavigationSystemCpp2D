#include "nav_mesh.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/vector_utils.hpp"
#include "rts/debug/debug.hpp"
#include <chrono>

namespace rts
{
    NavMesh::NavMesh()
    {
        smallestHullEdgeSize = 0.0f;
        totalNumberOfWorldBoundCorners = 0;
        builder_mode = NavMeshBuilderMode::TILED_FIXED_POINT;
        unwalkable_components_count = 0;
        built_obstacles_count = -1;
        static_obstacles_count = 0;
        use_halfedge_hull_storage = false;
        legacy_derived_arrays_dirty = false;
        last_update_was_incremental = false;
        last_build_changed = false;
        pathfinding_needs_sync = true;
        pathfinding_can_incremental_sync = false;
        flow_field_needs_sync = true;
        flow_field_can_incremental_sync = false;
        hierarchical_groups_needs_sync = true;
        agents_mover_triangle_cache_dirty = true;
        collect_profile_timings = true;
        random.seed = 8;
    }

    void NavMesh::InvalidateStaticObstacleCache()
    {
        fixed_point_builder.InvalidateStaticObstacleCache();
        tiled_fixed_point_builder.InvalidateStaticObstacleCache();
    }

    void NavMesh::MarkFullBuildCompleted(bool reset_agent_triangle_cache)
    {
        last_build_changed = true;
        pathfinding_needs_sync = true;
        pathfinding_can_incremental_sync = false;
        flow_field_needs_sync = true;
        flow_field_can_incremental_sync = false;
        hierarchical_groups_needs_sync = true;
        if (reset_agent_triangle_cache)
        {
            agents_mover_triangle_cache_dirty = true;
        }
    }

    void NavMesh::MarkIncrementalUpdateCompleted()
    {
        last_build_changed = true;
        if (!pathfinding_needs_sync)
        {
            pathfinding_needs_sync = true;
            pathfinding_can_incremental_sync = true;
        }
        else
        {
            pathfinding_can_incremental_sync = false;
        }
        if (!flow_field_needs_sync)
        {
            flow_field_needs_sync = true;
            flow_field_can_incremental_sync = true;
        }
        else
        {
            flow_field_can_incremental_sync = false;
        }
        hierarchical_groups_needs_sync = true;
    }

    void NavMesh::SetStaticObstaclesCount(int count)
    {
        if (static_obstacles_count != count)
        {
            static_obstacles_count = count;
            InvalidateStaticObstacleCache();
        }
    }

    void NavMesh::ConfigureStreamingTileGrid(
        float tile_size,
        int tile_cols_count,
        int tile_rows_count,
        Float2 world_center)
    {
        tiled_fixed_point_builder.ConfigureStreamingTileGrid(
            tile_size,
            tile_cols_count,
            tile_rows_count,
            world_center);
    }

    void NavMesh::DisableStreamingTileGrid()
    {
        tiled_fixed_point_builder.DisableStreamingTileGrid();
    }

    bool NavMesh::UpdateStreamingWorldBounds(Float2 world_center, Aabb &out_bounds)
    {
        return tiled_fixed_point_builder.UpdateStreamingWorldBounds(world_center, out_bounds);
    }

    void NavMesh::Create(vector<Obstacle> &obstacles, float worldSize, const string &reason)
    {
        float halfWorldSize = 0.5f * worldSize;
        Aabb bounds{
            .minX = -halfWorldSize,
            .maxX = halfWorldSize,
            .minY = -halfWorldSize,
            .maxY = halfWorldSize};
        Create(obstacles, bounds, reason);
    }

    void NavMesh::Create(vector<Obstacle> &obstacles, Aabb &bounds, const string &reason)
    {
        worldBounds = bounds;
        if (collect_profile_timings)
        {
            last_profile_timings.Clear();
        }
        std::chrono::high_resolution_clock::time_point t_initial;
        std::chrono::high_resolution_clock::time_point t_add_obstacles;
        std::chrono::high_resolution_clock::time_point t_delaunator;
        std::chrono::high_resolution_clock::time_point t_constrainautor;
        std::chrono::high_resolution_clock::time_point t_all_triangle_bounds;
        std::chrono::high_resolution_clock::time_point t_calculate_triangle_centroids;
        std::chrono::high_resolution_clock::time_point t_calculate_edges_around_points_map;
        std::chrono::high_resolution_clock::time_point t_find_walkable_edges;
        std::chrono::high_resolution_clock::time_point t_done;
        if (collect_profile_timings)
        {
            t_initial = std::chrono::high_resolution_clock::now();
        }

        if (builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            totalNumberOfWorldBoundCorners = 0;
            int build_result = tiled_fixed_point_builder.BuildSlotted(
                obstacles,
                bounds,
                static_obstacles_count,
                reason,
                delaunator,
                allPoints,
                trianglesWalkability,
                edgesWalkability,
                triangle_walkable_region_ids,
                triangle_coords,
                allTriangleCentroids,
                unwalkable_components_count);

            if (build_result == 0)
            {
                built_obstacles_count = obstacles.size();
                last_build_changed = false;
                return;
            }

            if (collect_profile_timings)
            {
                t_add_obstacles = std::chrono::high_resolution_clock::now();
            }

            FinalizeTiledBuild();
            built_obstacles_count = obstacles.size();

            if (collect_profile_timings)
            {
                t_done = std::chrono::high_resolution_clock::now();
                last_profile_timings.has_sample = true;
                last_profile_timings.all_points_count = GetActivePointsCount();
                last_profile_timings.add_obstacles_with_constraints_ms = std::chrono::duration<double, std::milli>(t_add_obstacles - t_initial).count();
                last_profile_timings.resolve_obstacle_hull_edges_ms = std::chrono::duration<double, std::milli>(t_done - t_add_obstacles).count();
                last_profile_timings.total_ms = std::chrono::duration<double, std::milli>(t_done - t_initial).count();
            }
            return;
        }

        if (builder_mode == NavMeshBuilderMode::FIXED_POINT_GRID)
        {
            tiled_fixed_point_builder.ClearSlottedState();
            use_halfedge_hull_storage = false;
            legacy_derived_arrays_dirty = false;
            last_update_was_incremental = false;
            totalNumberOfWorldBoundCorners = 0;
            fixed_point_builder.BuildArrangement(
                obstacles,
                bounds,
                static_obstacles_count,
                allPoints,
                last_constraint_edges,
                totalNumberOfWorldBoundCorners);
            if (collect_profile_timings)
            {
                t_add_obstacles = std::chrono::high_resolution_clock::now();
            }

            delaunator.Create(allPoints);
            delaunator.ClearTemporaryLists();
            if (collect_profile_timings)
            {
                t_delaunator = std::chrono::high_resolution_clock::now();
            }

            constrainautor.Create(delaunator, last_constraint_edges, reason);
            if (collect_profile_timings)
            {
                t_constrainautor = std::chrono::high_resolution_clock::now();
            }

            delaunator.GetTriangles(allTriangles);
            delaunator.GetEdges(allEdges);

            CalculateTriangleCoords();
            if (collect_profile_timings)
            {
                t_all_triangle_bounds = std::chrono::high_resolution_clock::now();
            }
            CalculateTriangleCentroidsArrayOnly();
            if (collect_profile_timings)
            {
                t_calculate_triangle_centroids = std::chrono::high_resolution_clock::now();
            }
            CalculateEdgesAroundPointsMap();
            if (collect_profile_timings)
            {
                t_calculate_edges_around_points_map = std::chrono::high_resolution_clock::now();
            }

            unwalkable_components_count = fixed_point_builder.ResolveWalkabilityAndComponents(
                delaunator,
                constrainautor.consd,
                allPoints,
                trianglesWalkability,
                edgesWalkability,
                triangle_walkable_region_ids);
            constrainautor.ClearTemporaryListsKeepConstrainedEdges();
            if (collect_profile_timings)
            {
                t_find_walkable_edges = std::chrono::high_resolution_clock::now();
            }

            FinalizeNonTiledBuild(obstacles, true, true, true);
            if (collect_profile_timings)
            {
                t_done = std::chrono::high_resolution_clock::now();
                last_profile_timings.has_sample = true;
                last_profile_timings.all_points_count = GetActivePointsCount();
                last_profile_timings.add_obstacles_with_constraints_ms = std::chrono::duration<double, std::milli>(t_add_obstacles - t_initial).count();
                last_profile_timings.delaunator_ms = std::chrono::duration<double, std::milli>(t_delaunator - t_add_obstacles).count();
                last_profile_timings.constrainautor_ms = std::chrono::duration<double, std::milli>(t_constrainautor - t_delaunator).count();
                last_profile_timings.all_triangle_bounds_ms = std::chrono::duration<double, std::milli>(t_all_triangle_bounds - t_constrainautor).count();
                last_profile_timings.calculate_triangle_centroids_ms = std::chrono::duration<double, std::milli>(t_calculate_triangle_centroids - t_all_triangle_bounds).count();
                last_profile_timings.calculate_edges_around_points_map_ms = std::chrono::duration<double, std::milli>(t_calculate_edges_around_points_map - t_calculate_triangle_centroids).count();
                last_profile_timings.find_walkable_edges_ms = std::chrono::duration<double, std::milli>(t_find_walkable_edges - t_calculate_edges_around_points_map).count();
                last_profile_timings.resolve_obstacle_hull_edges_ms = std::chrono::duration<double, std::milli>(t_done - t_find_walkable_edges).count();
                last_profile_timings.total_ms = std::chrono::duration<double, std::milli>(t_done - t_initial).count();
            }
            return;
        }

        tiled_fixed_point_builder.ClearSlottedState();
        use_halfedge_hull_storage = false;
        legacy_derived_arrays_dirty = false;
        last_update_was_incremental = false;
        triangle_walkable_region_ids.clear();
        unwalkable_components_count = obstacles.size();
        last_constraint_edges.clear();
        legacy_builder.BuildArrangement(
            obstacles,
            bounds,
            allPoints,
            last_constraint_edges,
            obstacleIntersections,
            totalNumberOfWorldBoundCorners);
        if (collect_profile_timings)
        {
            t_add_obstacles = std::chrono::high_resolution_clock::now();
        }

        delaunator.Create(allPoints);
        delaunator.ClearTemporaryLists();
        if (collect_profile_timings)
        {
            t_delaunator = std::chrono::high_resolution_clock::now();
        }

        constrainautor.Create(delaunator, last_constraint_edges, reason);
        constrainautor.ClearTemporaryLists();
        if (collect_profile_timings)
        {
            t_constrainautor = std::chrono::high_resolution_clock::now();
        }

        delaunator.GetTriangles(allTriangles);
        delaunator.GetEdges(allEdges);

        CalculateTriangleCoords();
        if (collect_profile_timings)
        {
            t_all_triangle_bounds = std::chrono::high_resolution_clock::now();
        }

        legacy_builder.CalculateTriangleCentroids(delaunator, allPoints, allTriangles, allTriangleCentroids);
        if (collect_profile_timings)
        {
            t_calculate_triangle_centroids = std::chrono::high_resolution_clock::now();
        }
        CalculateEdgesAroundPointsMap();
        if (collect_profile_timings)
        {
            t_calculate_edges_around_points_map = std::chrono::high_resolution_clock::now();
        }
        legacy_builder.FindWalkableEdges(
            obstacles,
            worldBounds,
            delaunator,
            allPoints,
            allTriangles,
            allEdges,
            allTriangleCentroids,
            totalNumberOfWorldBoundCorners,
            trianglesWalkability,
            edgesWalkability);
        if (collect_profile_timings)
        {
            t_find_walkable_edges = std::chrono::high_resolution_clock::now();
        }
        FinalizeNonTiledBuild(obstacles, true, true, false);
        if (collect_profile_timings)
        {
            t_done = std::chrono::high_resolution_clock::now();
            last_profile_timings.has_sample = true;
            last_profile_timings.all_points_count = GetActivePointsCount();
            last_profile_timings.add_obstacles_with_constraints_ms = std::chrono::duration<double, std::milli>(t_add_obstacles - t_initial).count();
            last_profile_timings.delaunator_ms = std::chrono::duration<double, std::milli>(t_delaunator - t_add_obstacles).count();
            last_profile_timings.constrainautor_ms = std::chrono::duration<double, std::milli>(t_constrainautor - t_delaunator).count();
            last_profile_timings.all_triangle_bounds_ms = std::chrono::duration<double, std::milli>(t_all_triangle_bounds - t_constrainautor).count();
            last_profile_timings.calculate_triangle_centroids_ms = std::chrono::duration<double, std::milli>(t_calculate_triangle_centroids - t_all_triangle_bounds).count();
            last_profile_timings.calculate_edges_around_points_map_ms = std::chrono::duration<double, std::milli>(t_calculate_edges_around_points_map - t_calculate_triangle_centroids).count();
            last_profile_timings.find_walkable_edges_ms = std::chrono::duration<double, std::milli>(t_find_walkable_edges - t_calculate_edges_around_points_map).count();
            last_profile_timings.resolve_obstacle_hull_edges_ms = std::chrono::duration<double, std::milli>(t_done - t_find_walkable_edges).count();
            last_profile_timings.total_ms = std::chrono::duration<double, std::milli>(t_done - t_initial).count();
        }
    }

    void NavMesh::FinalizeTiledBuild()
    {
        use_halfedge_hull_storage = true;
        legacy_derived_arrays_dirty = true;
        if ((int)obstacleIntersections.size() < unwalkable_components_count)
        {
            obstacleIntersections.resize(unwalkable_components_count);
        }

        if (!tiled_fixed_point_builder.last_build_was_incremental)
        {
            last_update_was_incremental = false;
            for (int c = 0; c < unwalkable_components_count; c++)
            {
                obstacleIntersections[c].clear();
            }
            RebuildHalfedgeHullStorageFull();
            int tri_cap = trianglesWalkability.size();
            visitedTriangles.assign(tri_cap, false);
            MarkFullBuildCompleted(true);
        }
        else
        {
            last_update_was_incremental = true;
            ApplyIncrementalTiledPostProcess();
            int tri_cap = trianglesWalkability.size();
            if ((int)visitedTriangles.size() < tri_cap)
            {
                visitedTriangles.resize(tri_cap, false);
            }
            MarkIncrementalUpdateCompleted();
        }
    }

    void NavMesh::FinalizeNonTiledBuild(
        vector<Obstacle> &obstacles,
        bool build_search_and_visited,
        bool reset_agent_triangle_cache,
        bool clear_obstacle_intersections)
    {
        if (clear_obstacle_intersections)
        {
            obstacleIntersections.resize(unwalkable_components_count);
            for (int c = 0; c < unwalkable_components_count; c++)
            {
                obstacleIntersections[c].clear();
            }
        }

        FindWalkableTriangles(obstacles);
        ResolveObstacleHullEdgesForComponentCount(unwalkable_components_count);
        CalculateHullEdgeTriangulationEdgeToObstacleIndices();
        CalculateSizeOfSmallestHullEdge();
        if (build_search_and_visited)
        {
            CreateTriangulationSearch();
            CreateVisitedTriangles();
            built_obstacles_count = obstacles.size();
        }
        MarkFullBuildCompleted(reset_agent_triangle_cache);
    }

    void NavMesh::UpdateWalkabilityOnly(vector<Obstacle> &obstacles, const string &reason)
    {
        if ((int)obstacles.size() != built_obstacles_count ||
            (!use_halfedge_hull_storage && allTriangles.size() == 0) ||
            (use_halfedge_hull_storage && !tiled_fixed_point_builder.slotted_mesh_valid))
        {
            Create(obstacles, worldBounds, reason);
            return;
        }

        if (collect_profile_timings)
        {
            last_profile_timings.Clear();
        }
        std::chrono::high_resolution_clock::time_point t_initial;
        std::chrono::high_resolution_clock::time_point t_find_walkable_edges;
        std::chrono::high_resolution_clock::time_point t_done;
        if (collect_profile_timings)
        {
            t_initial = std::chrono::high_resolution_clock::now();
        }

        if (builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            int build_result = tiled_fixed_point_builder.UpdateWalkabilityOnlySlotted(
                obstacles,
                static_obstacles_count,
                reason,
                delaunator,
                allPoints,
                trianglesWalkability,
                edgesWalkability,
                triangle_walkable_region_ids,
                triangle_coords,
                allTriangleCentroids,
                unwalkable_components_count);

            if (build_result == 0)
            {
                last_build_changed = false;
                return;
            }
            if (collect_profile_timings)
            {
                t_find_walkable_edges = std::chrono::high_resolution_clock::now();
            }

            FinalizeTiledBuild();
            if (collect_profile_timings)
            {
                t_done = std::chrono::high_resolution_clock::now();
                last_profile_timings.has_sample = true;
                last_profile_timings.all_points_count = GetActivePointsCount();
                last_profile_timings.find_walkable_edges_ms = std::chrono::duration<double, std::milli>(t_find_walkable_edges - t_initial).count();
                last_profile_timings.resolve_obstacle_hull_edges_ms = std::chrono::duration<double, std::milli>(t_done - t_find_walkable_edges).count();
                last_profile_timings.total_ms = std::chrono::duration<double, std::milli>(t_done - t_initial).count();
            }
            return;
        }

        if (builder_mode == NavMeshBuilderMode::FIXED_POINT_GRID)
        {
            fixed_point_builder.ApplyDynamicObstacleStates(obstacles);
            unwalkable_components_count = fixed_point_builder.ResolveWalkabilityAndComponents(
                delaunator,
                constrainautor.consd,
                allPoints,
                trianglesWalkability,
                edgesWalkability,
                triangle_walkable_region_ids);
            if (collect_profile_timings)
            {
                t_find_walkable_edges = std::chrono::high_resolution_clock::now();
            }

            FinalizeNonTiledBuild(obstacles, false, false, true);
        }
        else
        {
            unwalkable_components_count = obstacles.size();
            legacy_builder.FindWalkableEdges(
                obstacles,
                worldBounds,
                delaunator,
                allPoints,
                allTriangles,
                allEdges,
                allTriangleCentroids,
                totalNumberOfWorldBoundCorners,
                trianglesWalkability,
                edgesWalkability);
            if (collect_profile_timings)
            {
                t_find_walkable_edges = std::chrono::high_resolution_clock::now();
            }
            FinalizeNonTiledBuild(obstacles, false, false, false);
        }

        if (collect_profile_timings)
        {
            t_done = std::chrono::high_resolution_clock::now();
            last_profile_timings.has_sample = true;
            last_profile_timings.all_points_count = GetActivePointsCount();
            last_profile_timings.find_walkable_edges_ms = std::chrono::duration<double, std::milli>(t_find_walkable_edges - t_initial).count();
            last_profile_timings.resolve_obstacle_hull_edges_ms = std::chrono::duration<double, std::milli>(t_done - t_find_walkable_edges).count();
            last_profile_timings.total_ms = std::chrono::duration<double, std::milli>(t_done - t_initial).count();
        }
    }

    void NavMesh::FindWalkableTriangles(vector<Obstacle> &obstacles)
    {
        unwalkableTriangles.clear();
        walkableTriangles.clear();
        unwalkableTrianglesObstacleIndices.clear();

        int all_triangles_count = allTriangles.size();
        int halfedges_count = delaunator.halfedges.size();
        allToUnwalkableTriangleIndices.resize(all_triangles_count);
        triangle_walkable_neighbors.resize(all_triangles_count * 3);

        for (int i = 0; i < all_triangles_count; i++)
        {
            int obstacle_index = trianglesWalkability[i];
            int neighbor_base = 3 * i;

            if (obstacle_index != -1)
            {
                allToUnwalkableTriangleIndices[i] = unwalkableTriangles.size();
                unwalkableTriangles.push_back(i);
                unwalkableTrianglesObstacleIndices.push_back(obstacle_index);
                triangle_walkable_neighbors[neighbor_base] = -1;
                triangle_walkable_neighbors[neighbor_base + 1] = -1;
                triangle_walkable_neighbors[neighbor_base + 2] = -1;
            }
            else
            {
                allToUnwalkableTriangleIndices[i] = -1;
                walkableTriangles.push_back(i);
                for (int k = 0; k < 3; k++)
                {
                    int adj = -1;
                    int edge_idx = neighbor_base + k;
                    if (edge_idx < halfedges_count)
                    {
                        int opposite = delaunator.halfedges[edge_idx];
                        if (opposite >= 0)
                        {
                            int candidate = Delaunator::TriangleOfEdge(opposite);
                            if (candidate >= 0 && candidate < all_triangles_count && trianglesWalkability[candidate] == -1)
                            {
                                adj = candidate;
                            }
                        }
                    }
                    triangle_walkable_neighbors[neighbor_base + k] = adj;
                }
            }
        }
    }

    void NavMesh::CalculateSizeOfSmallestHullEdge()
    {
        smallestHullEdgeSize = worldBounds.maxX - worldBounds.minX;

        int obstacle_hull_edges_count = obstacleHullEdges.size();
        for (int i = 0; i < obstacle_hull_edges_count; i++)
        {
            int edgeIndex = obstacleHullEdges[i];
            int p = allEdges[edgeIndex].p;
            int q = allEdges[edgeIndex].q;

            float edgeSize = (allPoints[p] - allPoints[q]).length();

            smallestHullEdgeSize = MathUtils::min(smallestHullEdgeSize, edgeSize);
        }
    }

    void NavMesh::CalculateTriangleCoords()
    {
        int all_triangles_count = allTriangles.size();
        triangle_coords.resize(all_triangles_count * 6);

        for (int i = 0; i < all_triangles_count; i++)
        {
            int e0 = 3 * i;
            Float2 p0 = allPoints[delaunator.triangles[e0]];
            Float2 p1 = allPoints[delaunator.triangles[e0 + 1]];
            Float2 p2 = allPoints[delaunator.triangles[e0 + 2]];

            int coord_base = 6 * i;
            triangle_coords[coord_base] = p0.x;
            triangle_coords[coord_base + 1] = p0.y;
            triangle_coords[coord_base + 2] = p1.x;
            triangle_coords[coord_base + 3] = p1.y;
            triangle_coords[coord_base + 4] = p2.x;
            triangle_coords[coord_base + 5] = p2.y;
        }
    }

    void NavMesh::CalculateTriangleCentroidsArrayOnly()
    {
        int all_triangles_count = allTriangles.size();
        allTriangleCentroids.resize(all_triangles_count);
        float one_third = 1.0f / 3.0f;
        for (int i = 0; i < all_triangles_count; i++)
        {
            int e0 = 3 * i;
            Float2 p1 = allPoints[delaunator.triangles[e0]];
            Float2 p2 = allPoints[delaunator.triangles[e0 + 1]];
            Float2 p3 = allPoints[delaunator.triangles[e0 + 2]];
            allTriangleCentroids[i] = (p1 + p2 + p3) * one_third;
        }
    }

    void NavMesh::CreateTriangulationSearch()
    {
        int trianglesCount = allTriangles.size();
        int resolution = MathUtils::clamp((int)MathUtils::sqrt((float)trianglesCount * 2.0f), 4, 40);

        Aabb triangulationGridBounds = Aabb{
            .minX = worldBounds.minX - 1.0f,
            .maxX = worldBounds.maxX + 1.0f,
            .minY = worldBounds.minY - 1.0f,
            .maxY = worldBounds.maxY + 1.0f};

        allTriangulationGridSearch.BeginCreate(triangulationGridBounds, resolution);

        for (int i = 0; i < trianglesCount; i++)
        {
            int e0 = 3 * i;
            Float2 p1 = allPoints[delaunator.triangles[e0]];
            Float2 p2 = allPoints[delaunator.triangles[e0 + 1]];
            Float2 p3 = allPoints[delaunator.triangles[e0 + 2]];

            allTriangulationGridSearch.RasterizeTriangle(i, p1, p2, p3);
        }

        allTriangulationGridSearch.FinishCreate();
    }

    void NavMesh::CalculateEdgesAroundPointsMap()
    {
        int all_points_count = allPoints.size();
        edges_around_points_counts.resize(all_points_count);
        edges_around_points_starts.resize(all_points_count);
        edges_around_points_write_offsets.resize(all_points_count);

        for (int i = 0; i < all_points_count; i++)
        {
            edges_around_points_counts[i] = 0;
        }

        int all_edges_count = allEdges.size();
        for (int i = 0; i < all_edges_count; i++)
        {
            edges_around_points_counts[allEdges[i].p]++;
            edges_around_points_counts[allEdges[i].q]++;
        }

        int running_start = 0;
        for (int i = 0; i < all_points_count; i++)
        {
            edges_around_points_starts[i] = running_start;
            edges_around_points_write_offsets[i] = running_start;
            running_start += edges_around_points_counts[i];
        }

        edges_around_points_entries.resize(running_start);

        for (int i = 0; i < all_edges_count; i++)
        {
            int p = allEdges[i].p;
            int q = allEdges[i].q;

            int write_p = edges_around_points_write_offsets[p];
            edges_around_points_write_offsets[p] = write_p + 1;
            edges_around_points_entries[write_p] = i;

            int write_q = edges_around_points_write_offsets[q];
            edges_around_points_write_offsets[q] = write_q + 1;
            edges_around_points_entries[write_q] = i;
        }
    }

    void NavMesh::CalculateHullEdgeTriangulationEdgeToObstacleIndices()
    {
        int edges_length = delaunator.trianglesLen;
        hullEdgeTriangulationEdgeToObstacleIndices.resize(edges_length);
        for (int i = 0; i < edges_length; i++)
        {
            hullEdgeTriangulationEdgeToObstacleIndices[i] = -1;
        }

        int obstacle_hull_edges_count = obstacleHullEdges.size();
        for (int i = 0; i < obstacle_hull_edges_count; i++)
        {
            int edgeIndex = obstacleHullEdges[i];
            hullEdgeTriangulationEdgeToObstacleIndices[allEdges[edgeIndex].index] = obstacleHullEdgeObstacleIndices[i];
        }
    }

    void NavMesh::CreateVisitedTriangles()
    {
        int all_triangles_count = allTriangles.size();
        visitedTriangles.resize(all_triangles_count);
        for (int i = 0; i < all_triangles_count; i++)
        {
            visitedTriangles[i] = false;
        }
    }

    void NavMesh::ResolveObstacleHullEdges(vector<Obstacle> &obstacles)
    {
        ResolveObstacleHullEdgesForComponentCount(obstacles.size());
    }

    void NavMesh::ResolveObstacleHullEdgesForComponentCount(int components_count)
    {
        obstacleHullEdges.clear();
        obstacleHullEdgesByObstacles.resize(components_count);
        obstacleHullEdgeObstacleIndices.clear();

        for (int i = 0; i < components_count; i++)
        {
            obstacleHullEdgesByObstacles[i].clear();
        }

        int all_edges_count = allEdges.size();
        for (int i = 0; i < all_edges_count; i++)
        {
            int e = allEdges[i].index;
            int opposite = delaunator.halfedges[e];
            if (opposite >= 0)
            {
                int triangle = Delaunator::TriangleOfEdge(e);
                int nextTriangle = Delaunator::TriangleOfEdge(opposite);

                if (trianglesWalkability[triangle] >= 0 && trianglesWalkability[nextTriangle] == -1)
                {
                    int obstacleIndex = trianglesWalkability[triangle];
                    if (obstacleIndex < components_count)
                    {
                        obstacleHullEdges.push_back(i);
                        obstacleHullEdgesByObstacles[obstacleIndex].push_back(i);
                        obstacleHullEdgeObstacleIndices.push_back(obstacleIndex);
                    }
                }
                else if (trianglesWalkability[triangle] == -1 && trianglesWalkability[nextTriangle] >= 0)
                {
                    int obstacleIndex = trianglesWalkability[nextTriangle];
                    if (obstacleIndex < components_count)
                    {
                        obstacleHullEdges.push_back(i);
                        obstacleHullEdgesByObstacles[obstacleIndex].push_back(i);
                        obstacleHullEdgeObstacleIndices.push_back(obstacleIndex);
                    }
                }
            }
        }
    }

    void NavMesh::EnsureHullStorageCapacity(int he_count, int points_count, int components_count)
    {
        if ((int)hullEdgeTriangulationEdgeToObstacleIndices.size() < he_count)
        {
            hullEdgeTriangulationEdgeToObstacleIndices.resize(he_count, -1);
        }
        if ((int)hull_halfedge_pos_in_component.size() < he_count)
        {
            hull_halfedge_pos_in_component.resize(he_count, -1);
        }
        if ((int)hull_he_p.size() < he_count)
        {
            hull_he_p.resize(he_count, -1);
        }
        if ((int)hull_he_q.size() < he_count)
        {
            hull_he_q.resize(he_count, -1);
        }
        if ((int)vertex_hull_halfedges.size() < points_count)
        {
            vertex_hull_halfedges.resize(points_count);
        }
        if ((int)obstacleHullEdgesByObstacles.size() < components_count)
        {
            obstacleHullEdgesByObstacles.resize(components_count);
        }
    }

    void NavMesh::AddHullHalfedge(int e, int comp_id)
    {
        if (e < 0 || e >= delaunator.trianglesLen || comp_id < 0 || comp_id >= unwalkable_components_count)
        {
            return;
        }
        int existing = hullEdgeTriangulationEdgeToObstacleIndices[e];
        if (existing == comp_id)
        {
            return;
        }
        if (existing != -1)
        {
            RemoveHullHalfedge(e);
        }
        int p = delaunator.triangles[e];
        int q = delaunator.triangles[Delaunator::NextHalfedge(e)];
        if (p < 0 || q < 0)
        {
            return;
        }
        int pos = obstacleHullEdgesByObstacles[comp_id].size();
        obstacleHullEdgesByObstacles[comp_id].push_back(e);
        hull_halfedge_pos_in_component[e] = pos;
        hullEdgeTriangulationEdgeToObstacleIndices[e] = comp_id;
        hull_he_p[e] = p;
        hull_he_q[e] = q;
        vertex_hull_halfedges[p].push_back(e);
        vertex_hull_halfedges[q].push_back(e);
    }

    void NavMesh::RemoveHullHalfedge(int e)
    {
        if (e < 0 || e >= (int)hullEdgeTriangulationEdgeToObstacleIndices.size())
        {
            return;
        }
        int comp_id = hullEdgeTriangulationEdgeToObstacleIndices[e];
        if (comp_id == -1)
        {
            return;
        }
        if (comp_id >= 0 && comp_id < (int)obstacleHullEdgesByObstacles.size())
        {
            int pos = hull_halfedge_pos_in_component[e];
            int last_idx = (int)obstacleHullEdgesByObstacles[comp_id].size() - 1;
            if (pos >= 0 && pos <= last_idx)
            {
                if (pos != last_idx)
                {
                    int moved_e = obstacleHullEdgesByObstacles[comp_id][last_idx];
                    obstacleHullEdgesByObstacles[comp_id][pos] = moved_e;
                    hull_halfedge_pos_in_component[moved_e] = pos;
                }
                obstacleHullEdgesByObstacles[comp_id].pop_back();
            }
        }
        int p = hull_he_p[e];
        int q = hull_he_q[e];
        if (p >= 0 && p < (int)vertex_hull_halfedges.size())
        {
            int p_count = vertex_hull_halfedges[p].size();
            for (int i = 0; i < p_count; i++)
            {
                if (vertex_hull_halfedges[p][i] == e)
                {
                    if (i != p_count - 1)
                    {
                        vertex_hull_halfedges[p][i] = vertex_hull_halfedges[p][p_count - 1];
                    }
                    vertex_hull_halfedges[p].pop_back();
                    break;
                }
            }
        }
        if (q >= 0 && q < (int)vertex_hull_halfedges.size())
        {
            int q_count = vertex_hull_halfedges[q].size();
            for (int i = 0; i < q_count; i++)
            {
                if (vertex_hull_halfedges[q][i] == e)
                {
                    if (i != q_count - 1)
                    {
                        vertex_hull_halfedges[q][i] = vertex_hull_halfedges[q][q_count - 1];
                    }
                    vertex_hull_halfedges[q].pop_back();
                    break;
                }
            }
        }
        hullEdgeTriangulationEdgeToObstacleIndices[e] = -1;
        hull_halfedge_pos_in_component[e] = -1;
        hull_he_p[e] = -1;
        hull_he_q[e] = -1;
    }

    void NavMesh::RebuildHalfedgeHullStorageFull()
    {
        int he_count = delaunator.trianglesLen;
        int points_count = allPoints.size();
        int comp_count = unwalkable_components_count;

        hullEdgeTriangulationEdgeToObstacleIndices.assign(he_count, -1);
        hull_halfedge_pos_in_component.assign(he_count, -1);
        hull_he_p.assign(he_count, -1);
        hull_he_q.assign(he_count, -1);
        vertex_hull_halfedges.resize(points_count);
        for (int v = 0; v < points_count; v++)
        {
            vertex_hull_halfedges[v].clear();
        }
        obstacleHullEdgesByObstacles.resize(comp_count);
        for (int c = 0; c < comp_count; c++)
        {
            obstacleHullEdgesByObstacles[c].clear();
        }
        obstacleHullEdges.clear();
        obstacleHullEdgeObstacleIndices.clear();
        triangle_walkable_neighbors.clear();

        smallestHullEdgeSize = worldBounds.maxX - worldBounds.minX;
        int tri_count = he_count / 3;
        for (int t = 0; t < tri_count; t++)
        {
            int wa = trianglesWalkability[t];
            if (wa >= 0)
            {
                int e0 = t * 3;
                for (int k = 0; k < 3; k++)
                {
                    int e = e0 + k;
                    int opp = delaunator.halfedges[e];
                    if (opp >= 0)
                    {
                        int wb = trianglesWalkability[opp / 3];
                        if (wb == -1)
                        {
                            AddHullHalfedge(e, wa);
                            int p = delaunator.triangles[e];
                            int q = delaunator.triangles[Delaunator::NextHalfedge(e)];
                            float edge_size = (allPoints[p] - allPoints[q]).length();
                            smallestHullEdgeSize = MathUtils::min(smallestHullEdgeSize, edge_size);
                        }
                    }
                }
            }
        }
    }

    void NavMesh::ApplyIncrementalTiledPostProcess()
    {
        EnsureHullStorageCapacity(delaunator.trianglesLen, allPoints.size(), unwalkable_components_count);
        triangle_walkable_neighbors.clear();

        int rem_count = tiled_fixed_point_builder.last_removed_triangles.size();
        for (int i = 0; i < rem_count; i++)
        {
            int tri = tiled_fixed_point_builder.last_removed_triangles[i];
            int e0 = tri * 3;
            RemoveHullHalfedge(e0);
            RemoveHullHalfedge(e0 + 1);
            RemoveHullHalfedge(e0 + 2);
        }

        int tri_cap = trianglesWalkability.size();
        int add_count = tiled_fixed_point_builder.last_added_triangles.size();
        for (int i = 0; i < add_count; i++)
        {
            int tri = tiled_fixed_point_builder.last_added_triangles[i];
            if (tri >= 0 && tri < tri_cap)
            {
                int wa = trianglesWalkability[tri];
                if (wa != -2)
                {
                    int e0 = tri * 3;
                    for (int k = 0; k < 3; k++)
                    {
                        int e = e0 + k;
                        int opp = delaunator.halfedges[e];
                        if (opp >= 0)
                        {
                            int wb = trianglesWalkability[opp / 3];
                            if (wa >= 0 && wb == -1)
                            {
                                RemoveHullHalfedge(opp);
                                AddHullHalfedge(e, wa);
                            }
                            else if (wa == -1 && wb >= 0)
                            {
                                RemoveHullHalfedge(e);
                                AddHullHalfedge(opp, wb);
                            }
                            else
                            {
                                RemoveHullHalfedge(e);
                                RemoveHullHalfedge(opp);
                            }
                        }
                        else
                        {
                            RemoveHullHalfedge(e);
                        }
                    }
                }
            }
        }
    }

    void NavMesh::EnsureLegacyDerivedArrays()
    {
        if (!use_halfedge_hull_storage || !legacy_derived_arrays_dirty)
        {
            return;
        }
        delaunator.GetTriangles(allTriangles);
        delaunator.GetEdges(allEdges);
        if (builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            tiled_fixed_point_builder.CollectConstraintEdges(delaunator, last_constraint_edges);
        }
        walkableTriangles.clear();
        unwalkableTriangles.clear();
        unwalkableTrianglesObstacleIndices.clear();
        int tri_cap = trianglesWalkability.size();
        allToUnwalkableTriangleIndices.assign(tri_cap, -1);
        for (int t = 0; t < tri_cap; t++)
        {
            int w = trianglesWalkability[t];
            if (w == -1)
            {
                walkableTriangles.push_back(t);
            }
            else if (w >= 0)
            {
                allToUnwalkableTriangleIndices[t] = unwalkableTriangles.size();
                unwalkableTriangles.push_back(t);
                unwalkableTrianglesObstacleIndices.push_back(w);
            }
        }
        legacy_derived_arrays_dirty = false;
    }

    int NavMesh::GetActivePointsCount() const
    {
        if (use_halfedge_hull_storage && builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            return tiled_fixed_point_builder.active_points_count;
        }
        return allPoints.size();
    }

    int NavMesh::GetActiveTrianglesCount() const
    {
        if (use_halfedge_hull_storage && builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            return tiled_fixed_point_builder.active_triangles_count;
        }
        return allTriangles.size();
    }

    int NavMesh::GetActiveWalkableTrianglesCount() const
    {
        if (use_halfedge_hull_storage && builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            return tiled_fixed_point_builder.active_walkable_triangles_count;
        }
        return walkableTriangles.size();
    }

    int NavMesh::GetActiveEdgesCount() const
    {
        if (use_halfedge_hull_storage && builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            return tiled_fixed_point_builder.active_edges_count;
        }
        return allEdges.size();
    }

    int NavMesh::FindTriangleForPoint(Float2 point)
    {
        if (builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT &&
            tiled_fixed_point_builder.slotted_mesh_valid &&
            tiled_fixed_point_builder.has_grid &&
            tiled_fixed_point_builder.tiles.size() > 0)
        {
            return tiled_fixed_point_builder.FindTriangleForPoint(point, triangle_coords, trianglesWalkability);
        }
        return allTriangulationGridSearch.FindTriangleForPoint(point, delaunator, allPoints);
    }

    int NavMesh::FindWalkableTriangleForPoint(Float2 point)
    {
        if (builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT &&
            tiled_fixed_point_builder.slotted_mesh_valid &&
            tiled_fixed_point_builder.has_grid &&
            tiled_fixed_point_builder.tiles.size() > 0)
        {
            return tiled_fixed_point_builder.FindWalkableTriangleForPoint(point, triangle_coords, trianglesWalkability);
        }
        return allTriangulationGridSearch.FindWalkableTriangleForPoint(point, delaunator, allPoints, trianglesWalkability);
    }

    int NavMesh::FindUnwalkableTriangleForPoint(Float2 point)
    {
        if (builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT &&
            tiled_fixed_point_builder.slotted_mesh_valid &&
            tiled_fixed_point_builder.has_grid &&
            tiled_fixed_point_builder.tiles.size() > 0)
        {
            return tiled_fixed_point_builder.FindUnwalkableTriangleForPoint(point, triangle_coords, trianglesWalkability);
        }
        return allTriangulationGridSearch.FindUnwalkableTriangleForPoint(point, delaunator, allPoints, trianglesWalkability);
    }

    bool NavMesh::IsPointInsidePaddedWorldBounds(Float2 point, float margin)
    {
        return point.x >= worldBounds.minX + margin &&
               point.x <= worldBounds.maxX - margin &&
               point.y >= worldBounds.minY + margin &&
               point.y <= worldBounds.maxY - margin;
    }

    bool NavMesh::IsPointVerifiedWalkable(Float2 point, int hint_walkable_triangle, float bounds_margin)
    {
        if (!IsPointInsidePaddedWorldBounds(point, bounds_margin))
        {
            return false;
        }
        int walk_count = trianglesWalkability.size();
        if (hint_walkable_triangle >= 0 &&
            hint_walkable_triangle < walk_count &&
            trianglesWalkability[hint_walkable_triangle] == -1 &&
            IsPointStrictlyInsideTriangle(point, hint_walkable_triangle))
        {
            return true;
        }
        return FindUnwalkableTriangleForPoint(point) == -1 && FindWalkableTriangleForPoint(point) != -1;
    }

    bool NavMesh::IsDestinationUnreachableOrUnwalkable(const Float2 &position, const Float2 &destination)
    {
        int dest_tri = FindWalkableTriangleForPoint(destination);
        if (dest_tri == -1)
        {
            return true;
        }
        int pos_tri = FindWalkableTriangleForPoint(position);
        int regions_count = triangle_walkable_region_ids.size();
        if (pos_tri >= 0 &&
            pos_tri < regions_count &&
            dest_tri < regions_count &&
            triangle_walkable_region_ids[pos_tri] != triangle_walkable_region_ids[dest_tri])
        {
            return true;
        }
        return false;
    }

    Float2 NavMesh::GetTriangleCentroid(int triangle)
    {
        int centroids_count = allTriangleCentroids.size();
        if (triangle >= 0 && triangle < centroids_count)
        {
            return allTriangleCentroids[triangle];
        }
        int coord_base = 6 * triangle;
        int coords_count = triangle_coords.size();
        if (coord_base >= 0 && coord_base + 5 < coords_count)
        {
            return Float2(
                (triangle_coords[coord_base] + triangle_coords[coord_base + 2] + triangle_coords[coord_base + 4]) * (1.0f / 3.0f),
                (triangle_coords[coord_base + 1] + triangle_coords[coord_base + 3] + triangle_coords[coord_base + 5]) * (1.0f / 3.0f));
        }
        int e0 = 3 * triangle;
        int tri_indices_count = delaunator.triangles.size();
        int points_count = allPoints.size();
        if (e0 >= 0 && e0 + 2 < tri_indices_count)
        {
            int i0 = delaunator.triangles[e0];
            int i1 = delaunator.triangles[e0 + 1];
            int i2 = delaunator.triangles[e0 + 2];
            if (i0 >= 0 && i0 < points_count && i1 >= 0 && i1 < points_count && i2 >= 0 && i2 < points_count)
            {
                return (allPoints[i0] + allPoints[i1] + allPoints[i2]) * (1.0f / 3.0f);
            }
        }
        return Float2(0.0f, 0.0f);
    }

    GetNearestWalkablePositionResult NavMesh::TryMoveToWalkableArea(Float2 p_position)
    {
        Float2 position = p_position;
        float epsilon = 0.001f;
        bool wasAdjusted = false;
        position = VectorUtils::AdjustForBoundaries(position, worldBounds.minX, worldBounds.maxX, worldBounds.minY, worldBounds.maxY, epsilon, wasAdjusted);

        GetNearestWalkablePositionResult nearestWalkablePositionResult = GetNearestWalkablePosition(position, epsilon);
        if (nearestWalkablePositionResult.wasMoved)
        {
            Float2 randomInsideUnitCircle = VectorUtils::random_inside_unit_circle(random);
            Float2 jittered = nearestWalkablePositionResult.position + randomInsideUnitCircle * epsilon * 0.5f;
            if (IsPointInsidePaddedWorldBounds(jittered, epsilon * 0.5f) &&
                FindUnwalkableTriangleForPoint(jittered) == -1 &&
                FindWalkableTriangleForPoint(jittered) != -1)
            {
                nearestWalkablePositionResult.position = jittered;
            }
        }

        if (wasAdjusted)
        {
            nearestWalkablePositionResult.wasMoved = true;
        }

        return nearestWalkablePositionResult;
    }

    bool NavMesh::IsPointStrictlyInsideTriangle(Float2 p, int triangle)
    {
        if (triangle < 0 || triangle * 3 >= delaunator.trianglesLen || delaunator.triangles[3 * triangle] < 0)
        {
            return false;
        }
        float p0x = 0.0f;
        float p0y = 0.0f;
        float p1x = 0.0f;
        float p1y = 0.0f;
        float p2x = 0.0f;
        float p2y = 0.0f;

        int coord_base = 6 * triangle;
        if (coord_base >= 0 && coord_base + 5 < (int)triangle_coords.size())
        {
            p0x = triangle_coords[coord_base];
            p0y = triangle_coords[coord_base + 1];
            p1x = triangle_coords[coord_base + 2];
            p1y = triangle_coords[coord_base + 3];
            p2x = triangle_coords[coord_base + 4];
            p2y = triangle_coords[coord_base + 5];
        }
        else
        {
            int e0 = 3 * triangle;
            Float2 p0 = allPoints[delaunator.triangles[e0]];
            Float2 p1 = allPoints[delaunator.triangles[e0 + 1]];
            Float2 p2 = allPoints[delaunator.triangles[e0 + 2]];
            p0x = p0.x;
            p0y = p0.y;
            p1x = p1.x;
            p1y = p1.y;
            p2x = p2.x;
            p2y = p2.y;
        }

        float d0 = (p1x - p0x) * (p.y - p0y) - (p1y - p0y) * (p.x - p0x);
        float d1 = (p2x - p1x) * (p.y - p1y) - (p2y - p1y) * (p.x - p1x);
        float d2 = (p0x - p2x) * (p.y - p2y) - (p0y - p2y) * (p.x - p2x);

        return (d0 > 0.0f && d1 > 0.0f && d2 > 0.0f) || (d0 < 0.0f && d1 < 0.0f && d2 < 0.0f);
    }

    GetNearestWalkablePositionResult NavMesh::TryMoveToWalkableAreaCached(Float2 p_position, int &cached_triangle)
    {
        float epsilon = 0.001f;
        bool inside_world_bounds =
            p_position.x >= worldBounds.minX + epsilon &&
            p_position.x <= worldBounds.maxX - epsilon &&
            p_position.y >= worldBounds.minY + epsilon &&
            p_position.y <= worldBounds.maxY - epsilon;

        if (inside_world_bounds)
        {
            int triangles_count = trianglesWalkability.size();
            int halfedges_count = delaunator.halfedges.size();
            int delaunator_triangles_count = delaunator.triangles.size();
            int walkable_neighbors_count = triangle_walkable_neighbors.size();

            if (cached_triangle >= 0 &&
                cached_triangle < triangles_count &&
                trianglesWalkability[cached_triangle] == -1 &&
                (3 * cached_triangle + 2) < delaunator_triangles_count)
            {
                if (IsPointStrictlyInsideTriangle(p_position, cached_triangle))
                {
                    return GetNearestWalkablePositionResult{
                        .wasMoved = false,
                        .position = p_position};
                }

                int edge_base = 3 * cached_triangle;
                if (edge_base + 2 < walkable_neighbors_count)
                {
                    for (int k = 0; k < 3; k++)
                    {
                        int adjacent_triangle = triangle_walkable_neighbors[edge_base + k];
                        if (adjacent_triangle >= 0 &&
                            adjacent_triangle < triangles_count &&
                            (3 * adjacent_triangle + 2) < delaunator_triangles_count &&
                            IsPointStrictlyInsideTriangle(p_position, adjacent_triangle))
                        {
                            cached_triangle = adjacent_triangle;
                            return GetNearestWalkablePositionResult{
                                .wasMoved = false,
                                .position = p_position};
                        }
                    }
                }
                else if (edge_base + 2 < halfedges_count)
                {
                    for (int k = 0; k < 3; k++)
                    {
                        int opposite = delaunator.halfedges[edge_base + k];
                        if (opposite >= 0)
                        {
                            int adjacent_triangle = Delaunator::TriangleOfEdge(opposite);
                            if (adjacent_triangle >= 0 &&
                                adjacent_triangle < triangles_count &&
                                trianglesWalkability[adjacent_triangle] == -1 &&
                                (3 * adjacent_triangle + 2) < delaunator_triangles_count &&
                                IsPointStrictlyInsideTriangle(p_position, adjacent_triangle))
                            {
                                cached_triangle = adjacent_triangle;
                                return GetNearestWalkablePositionResult{
                                    .wasMoved = false,
                                    .position = p_position};
                            }
                        }
                    }
                }
            }
        }

        GetNearestWalkablePositionResult result = TryMoveToWalkableArea(p_position);
        cached_triangle = FindWalkableTriangleForPoint(result.position);
        return result;
    }

    GetNearestWalkablePositionResult NavMesh::GetNearestWalkablePosition(Float2 position, float epsilon)
    {
        int triangle = FindUnwalkableTriangleForPoint(position);

        if (triangle != -1)
        {
            int obstacleIndex = -1;
            if (use_halfedge_hull_storage)
            {
                obstacleIndex = trianglesWalkability[triangle];
            }
            else
            {
                int unwalkableTriangleIndex = allToUnwalkableTriangleIndices[triangle];
                if (unwalkableTriangleIndex != -1)
                {
                    obstacleIndex = unwalkableTrianglesObstacleIndices[unwalkableTriangleIndex];
                }
            }

            if (obstacleIndex >= 0)
            {
                int nearestHullEdge = -1;
                float nearestHullEdgeDistanceSqr = MathUtils::FLOAT_MAX_VALUE;
                Float2 nearestHullEdgePoint = position;

                int obstacle_intersections_count = obstacleIntersections[obstacleIndex].size();
                int obstacleIndicesToConsiderCount = obstacle_intersections_count + 1;
                reusable_obstacle_indices_to_consider.resize(obstacleIndicesToConsiderCount);
                reusable_obstacle_indices_to_consider[0] = obstacleIndex;

                for (int i = 0; i < obstacle_intersections_count; i++)
                {
                    reusable_obstacle_indices_to_consider[i + 1] = obstacleIntersections[obstacleIndex][i];
                }

                for (int i = 0; i < obstacleIndicesToConsiderCount; i++)
                {
                    int nextObstacleIndex = reusable_obstacle_indices_to_consider[i];
                    int obstacle_hull_edges_count = obstacleHullEdgesByObstacles[nextObstacleIndex].size();

                    for (int j = 0; j < obstacle_hull_edges_count; j++)
                    {
                        int entryIndex = obstacleHullEdgesByObstacles[nextObstacleIndex][j];
                        int halfEdgeIndex = use_halfedge_hull_storage ? entryIndex : allEdges[entryIndex].index;

                        if (edgesWalkability[halfEdgeIndex])
                        {
                            int p = use_halfedge_hull_storage ? delaunator.triangles[halfEdgeIndex] : allEdges[entryIndex].p;
                            int q = use_halfedge_hull_storage ? delaunator.triangles[Delaunator::NextHalfedge(halfEdgeIndex)] : allEdges[entryIndex].q;

                            Float2 nearestEdgePoint = VectorUtils::FindNearestPointOnLineSegment(allPoints[p], allPoints[q], position);
                            float sqrDistance = (nearestEdgePoint - position).length_squared();

                            if (sqrDistance < nearestHullEdgeDistanceSqr)
                            {
                                nearestHullEdge = halfEdgeIndex;
                                nearestHullEdgeDistanceSqr = sqrDistance;
                                nearestHullEdgePoint = nearestEdgePoint;
                            }
                        }
                    }
                }

                if (nearestHullEdge != -1)
                {
                    int walkableTriangle = -1;
                    int walk_count = trianglesWalkability.size();
                    int t0 = Delaunator::TriangleOfEdge(nearestHullEdge);
                    if (t0 >= 0 && t0 < walk_count && trianglesWalkability[t0] == -1)
                    {
                        walkableTriangle = t0;
                    }
                    else
                    {
                        int halfedges_count = delaunator.halfedges.size();
                        int opp = (nearestHullEdge >= 0 && nearestHullEdge < halfedges_count) ? delaunator.halfedges[nearestHullEdge] : -1;
                        if (opp >= 0)
                        {
                            int t1 = Delaunator::TriangleOfEdge(opp);
                            if (t1 >= 0 && t1 < walk_count && trianglesWalkability[t1] == -1)
                            {
                                walkableTriangle = t1;
                            }
                        }
                    }

                    Float2 edgePoint = nearestHullEdgePoint;
                    Float2 candidate = edgePoint;
                    Float2 relativeDirection = edgePoint - position;
                    if (relativeDirection.length_squared() > 0.0f)
                    {
                        candidate = edgePoint + relativeDirection.normalized() * epsilon;
                    }
                    else
                    {
                        Float2 centroid = allTriangleCentroids[triangle];
                        Float2 centroidDirection = (edgePoint - centroid).normalized();

                        int p = delaunator.triangles[nearestHullEdge];
                        int q = delaunator.triangles[Delaunator::NextHalfedge(nearestHullEdge)];

                        Float2 diff_p_q = allPoints[p] - allPoints[q];

                        Float2 direction = VectorUtils::PerpendicularCounterClockwise(diff_p_q).normalized();
                        if (direction.dot(centroidDirection) < 0.0f)
                        {
                            direction = -direction;
                        }

                        candidate = edgePoint + direction * epsilon;
                    }

                    if (!IsPointVerifiedWalkable(candidate, walkableTriangle, epsilon * 0.5f) &&
                        walkableTriangle != -1)
                    {
                        Float2 walkCentroid = GetTriangleCentroid(walkableTriangle);
                        Float2 toCentroid = walkCentroid - edgePoint;
                        float toCentroidLenSqr = toCentroid.length_squared();
                        if (toCentroidLenSqr > 1e-12f)
                        {
                            float toCentroidLen = MathUtils::sqrt(toCentroidLenSqr);
                            float initialStep = MathUtils::min(epsilon, toCentroidLen * 0.25f);
                            float fracs[5] = {initialStep / toCentroidLen, 0.05f, 0.25f, 0.5f, 1.0f};
                            bool found = false;
                            for (int f = 0; f < 5; f++)
                            {
                                if (!found)
                                {
                                    bool dummy_adjusted = false;
                                    Float2 testPos = edgePoint + toCentroid * fracs[f];
                                    testPos = VectorUtils::AdjustForBoundaries(testPos, worldBounds.minX, worldBounds.maxX, worldBounds.minY, worldBounds.maxY, epsilon * 0.5f, dummy_adjusted);
                                    if (IsPointVerifiedWalkable(testPos, walkableTriangle, epsilon * 0.5f))
                                    {
                                        candidate = testPos;
                                        found = true;
                                    }
                                }
                            }
                            if (!found)
                            {
                                for (int f = 0; f < 5; f++)
                                {
                                    if (!found)
                                    {
                                        bool dummy_adjusted = false;
                                        Float2 testPos = edgePoint + toCentroid * fracs[f];
                                        testPos = VectorUtils::AdjustForBoundaries(testPos, worldBounds.minX, worldBounds.maxX, worldBounds.minY, worldBounds.maxY, 0.0f, dummy_adjusted);
                                        if (IsPointVerifiedWalkable(testPos, walkableTriangle, 0.0f))
                                        {
                                            candidate = testPos;
                                            found = true;
                                        }
                                    }
                                }
                            }
                        }
                    }

                    nearestHullEdgePoint = candidate;
                }

                return GetNearestWalkablePositionResult{
                    .wasMoved = nearestHullEdge != -1,
                    .position = nearestHullEdgePoint};
            }
        }

        return GetNearestWalkablePositionResult{
            .wasMoved = false,
            .position = position};
    }

    Float2 NavMesh::FindNearestObstacleHullEdgePointToTarget(int lowestHCostNode, Float2 lowestHCostNodePosition, Float2 target)
    {
        float smallestFinalDistanceSqr = (target - lowestHCostNodePosition).length_squared();
        Float2 finalPosition = lowestHCostNodePosition;

        if (use_halfedge_hull_storage)
        {
            if (lowestHCostNode >= 0 && lowestHCostNode < (int)vertex_hull_halfedges.size())
            {
                int count = vertex_hull_halfedges[lowestHCostNode].size();
                for (int i = 0; i < count; i++)
                {
                    int halfEdgeIndex = vertex_hull_halfedges[lowestHCostNode][i];
                    if (hullEdgeTriangulationEdgeToObstacleIndices[halfEdgeIndex] != -1 && edgesWalkability[halfEdgeIndex])
                    {
                        int p = delaunator.triangles[halfEdgeIndex];
                        int q = delaunator.triangles[Delaunator::NextHalfedge(halfEdgeIndex)];
                        Float2 nearestEdgePoint = VectorUtils::FindNearestPointOnLineSegment(allPoints[p], allPoints[q], target);
                        float smallestDistanceSqr = (target - nearestEdgePoint).length_squared();
                        if (smallestDistanceSqr < smallestFinalDistanceSqr)
                        {
                            smallestFinalDistanceSqr = smallestDistanceSqr;
                            finalPosition = nearestEdgePoint;
                        }
                    }
                }
            }
            return finalPosition;
        }

        int start = edges_around_points_starts[lowestHCostNode];
        int edges_around_point_count = edges_around_points_counts[lowestHCostNode];
        for (int i = 0; i < edges_around_point_count; i++)
        {
            int edgeIndex = edges_around_points_entries[start + i];
            int halfEdgeIndex = allEdges[edgeIndex].index;

            if (hullEdgeTriangulationEdgeToObstacleIndices[halfEdgeIndex] != -1 && edgesWalkability[halfEdgeIndex])
            {
                int p = allEdges[edgeIndex].p;
                int q = allEdges[edgeIndex].q;
                Float2 nearestEdgePoint = VectorUtils::FindNearestPointOnLineSegment(allPoints[p], allPoints[q], target);

                float smallestDistanceSqr = (target - nearestEdgePoint).length_squared();

                if (smallestDistanceSqr < smallestFinalDistanceSqr)
                {
                    smallestFinalDistanceSqr = smallestDistanceSqr;
                    finalPosition = nearestEdgePoint;
                }
            }
        }

        return finalPosition;
    }

    bool NavMesh::CanPointsBeReachedInStraightLine(Float2 a, Float2 b)
    {
        return CanPointsBeReachedInStraightLine(a, b, -1, -1);
    }

    bool NavMesh::CanPointsBeReachedInStraightLine(Float2 a, Float2 b, int start_triangle_hint, int target_triangle_hint)
    {
        int walkability_count = trianglesWalkability.size();
        Float2 segment = b - a;
        float segmentLengthSqr = segment.length_squared();
        if (segmentLengthSqr <= 1e-8f)
        {
            if (start_triangle_hint >= 0 &&
                start_triangle_hint < walkability_count &&
                trianglesWalkability[start_triangle_hint] == -1)
            {
                int hint_base = 3 * start_triangle_hint;
                Float2 h0 = allPoints[delaunator.triangles[hint_base]];
                Float2 h1 = allPoints[delaunator.triangles[hint_base + 1]];
                Float2 h2 = allPoints[delaunator.triangles[hint_base + 2]];
                if (VectorUtils::PointInTriangle(a, h0, h1, h2))
                {
                    return true;
                }
            }
            return FindWalkableTriangleForPoint(a) != -1;
        }

        float segmentLength = MathUtils::sqrt(segmentLengthSqr);
        float inset = MathUtils::min(0.001f, 0.25f * segmentLength);
        Float2 direction = segment * (inset / segmentLength);
        Float2 a1 = a + direction;
        Float2 b1 = b - direction;

        int triangleToVisit = -1;
        if (start_triangle_hint >= 0 &&
            start_triangle_hint < walkability_count &&
            trianglesWalkability[start_triangle_hint] == -1)
        {
            int hint_base = 3 * start_triangle_hint;
            Float2 h0 = allPoints[delaunator.triangles[hint_base]];
            Float2 h1 = allPoints[delaunator.triangles[hint_base + 1]];
            Float2 h2 = allPoints[delaunator.triangles[hint_base + 2]];
            if (VectorUtils::PointInTriangle(a1, h0, h1, h2))
            {
                triangleToVisit = start_triangle_hint;
            }
        }
        if (triangleToVisit == -1)
        {
            triangleToVisit = FindTriangleForPoint(a1);
        }

        if (triangleToVisit == -1 || trianglesWalkability[triangleToVisit] != -1)
        {
            return false;
        }

        {
            int start_base = 3 * triangleToVisit;
            Float2 s0 = allPoints[delaunator.triangles[start_base]];
            Float2 s1 = allPoints[delaunator.triangles[start_base + 1]];
            Float2 s2 = allPoints[delaunator.triangles[start_base + 2]];
            if (VectorUtils::PointInTriangle(b1, s0, s1, s2))
            {
                return true;
            }
        }

        int targetTriangle = -1;
        if (target_triangle_hint >= 0 &&
            target_triangle_hint < walkability_count &&
            trianglesWalkability[target_triangle_hint] == -1)
        {
            int hint_base = 3 * target_triangle_hint;
            Float2 h0 = allPoints[delaunator.triangles[hint_base]];
            Float2 h1 = allPoints[delaunator.triangles[hint_base + 1]];
            Float2 h2 = allPoints[delaunator.triangles[hint_base + 2]];
            if (VectorUtils::PointInTriangle(b1, h0, h1, h2))
            {
                targetTriangle = target_triangle_hint;
            }
        }
        if (targetTriangle == -1)
        {
            targetTriangle = FindTriangleForPoint(b1);
        }

        if (targetTriangle == -1 || trianglesWalkability[targetTriangle] != -1)
        {
            return false;
        }

        reusable_currently_visited_triangles.clear();
        Float2 lastIntersection = a1;
        bool reachedTarget = false;
        int max_steps = (int)trianglesWalkability.size() + 1;
        int steps = 0;

        while (triangleToVisit != -1)
        {
            if (steps >= max_steps)
            {
                Debug::log("NavMesh CanPointsBeReachedInStraightLine loop limit reached");
                break;
            }
            steps++;
            int triangle = triangleToVisit;
            visitedTriangles[triangle] = true;
            reusable_currently_visited_triangles.push_back(triangle);
            triangleToVisit = -1;

            if (trianglesWalkability[triangle] != -1)
            {
                break;
            }

            if (triangle == targetTriangle)
            {
                reachedTarget = true;
                break;
            }

            int triBase = 3 * triangle;
            Float2 triP0 = allPoints[delaunator.triangles[triBase]];
            Float2 triP1 = allPoints[delaunator.triangles[triBase + 1]];
            Float2 triP2 = allPoints[delaunator.triangles[triBase + 2]];
            if (VectorUtils::PointInTriangle(b1, triP0, triP1, triP2))
            {
                reachedTarget = true;
                break;
            }

            float shortestDistanceSqr = (lastIntersection - b1).length_squared();

            for (int i = 0; i < 3; i++)
            {
                int e = triBase + i;
                int opposite = delaunator.halfedges[e];

                if (opposite >= 0)
                {
                    int nextTriangle = Delaunator::TriangleOfEdge(opposite);
                    if (!visitedTriangles[nextTriangle])
                    {
                        int p = delaunator.triangles[e];
                        int q = delaunator.triangles[Delaunator::NextHalfedge(e)];
                        Float2 ptP = allPoints[p];
                        Float2 ptQ = allPoints[q];

                        LineSegmentsIntersectionResult intersectionResult = VectorUtils::LineSegmentsIntersection(
                            b1,
                            a1,
                            ptP,
                            ptQ);

                        if (intersectionResult.intersects)
                        {
                            float distanceSqr = (intersectionResult.intersection - b1).length_squared();

                            if (distanceSqr < shortestDistanceSqr)
                            {
                                lastIntersection = intersectionResult.intersection;
                                triangleToVisit = nextTriangle;
                                shortestDistanceSqr = distanceSqr;
                            }
                        }
                    }
                }
            }
        }

        int currently_visited_triangles_count = reusable_currently_visited_triangles.size();
        for (int i = 0; i < currently_visited_triangles_count; i++)
        {
            visitedTriangles[reusable_currently_visited_triangles[i]] = false;
        }
        return reachedTarget;
    }
}
