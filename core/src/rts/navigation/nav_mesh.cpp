#include "nav_mesh.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/vector_utils.hpp"
#include "rts/math/heap_sort.hpp"
#include "rts/debug/debug.hpp"
#include "rts/math/duplicate_utils.hpp"
#include "rts/math/collections_utils.hpp"
#include "rts/math/kd_tree.hpp"

namespace rts
{
    NavMesh::NavMesh()
    {
        build_version = 0;
        builder_mode = NavMeshBuilderMode::LEGACY;
        unwalkable_components_count = 0;
        random.seed = 8;
        centroid_grid_resolution = 0;
        centroid_grid_minimum_x = 0.0f;
        centroid_grid_maximum_x = 0.0f;
        centroid_grid_minimum_y = 0.0f;
        centroid_grid_maximum_y = 0.0f;
        centroid_grid_inverse_cell_x = 1.0f;
        centroid_grid_inverse_cell_y = 1.0f;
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
        if (builder_mode == NavMeshBuilderMode::FIXED_POINT_GRID)
        {
            totalNumberOfWorldBoundCorners = 0;
            fixed_point_builder.BuildArrangement(obstacles, bounds, allPoints, last_constraint_edges, totalNumberOfWorldBoundCorners);

            int points_count = allPoints.size();
            obstacleWalkabilityIndices.resize(points_count);
            isObstacleCornerIntersectingWithWorldBounds.resize(points_count);
            for (int i = 0; i < points_count; i++)
            {
                obstacleWalkabilityIndices[i] = -1;
                isObstacleCornerIntersectingWithWorldBounds[i] = false;
            }

            delaunator.Create(allPoints);
            delaunator.ClearTemporaryLists();

            constrainautor.Create(delaunator, last_constraint_edges, reason);
            constrainautor.ClearTemporaryLists();

            delaunator.GetTriangles(allTriangles);
            delaunator.GetEdges(allEdges);

            CalculateTriangleBounds();
            CalculateTriangleCentroidsArrayOnly();
            CalculateEdgesAroundPointsMap();

            unwalkable_components_count = fixed_point_builder.ResolveWalkabilityAndComponents(
                delaunator,
                allPoints,
                trianglesWalkability,
                edgesWalkability,
                triangle_walkable_region_ids);

            obstacleIntersections.resize(unwalkable_components_count);
            for (int c = 0; c < unwalkable_components_count; c++)
            {
                obstacleIntersections[c].clear();
            }

            FindWalkableTriangles(obstacles);
            ResolveObstacleHullEdgesForComponentCount(unwalkable_components_count);
            CalculateHullEdgeTriangulationEdgeToObstacleIndices();
            CalculateSizeOfSmallestHullEdge();
            CreateTriangulationSearch();
            CreateVisitedTriangles();
            build_version++;
            return;
        }

        triangle_walkable_region_ids.clear();
        unwalkable_components_count = obstacles.size();
        SubdivideAndBuildConstrainedTriangulation(obstacles, reason);

        delaunator.GetTriangles(allTriangles);
        delaunator.GetEdges(allEdges);

        CalculateTriangleBounds();

        CalculateTriangleCentroids();
        CalculateEdgesAroundPointsMap();
        FindWalkableEdges(obstacles);
        FindWalkableTriangles(obstacles);

        ResolveObstacleHullEdges(obstacles);

        CalculateHullEdgeTriangulationEdgeToObstacleIndices();
        CalculateSizeOfSmallestHullEdge();
        CreateTriangulationSearch();
        CreateVisitedTriangles();
        build_version++;
    }

    vector<Float2> NavMesh::GetSubdividedWorldBoundEdges(vector<Obstacle> &obstacles)
    {
        vector<Float2> worldBoundCorners = GetDefaultWorldBounds();
        vector<Float2> subdividedWorldBoundCorners;

        int world_bound_corners_count = worldBoundCorners.size();
        int obstacles_count = obstacles.size();

        vector<float> obstacle_minimum_x;
        vector<float> obstacle_maximum_x;
        vector<float> obstacle_minimum_y;
        vector<float> obstacle_maximum_y;
        obstacle_minimum_x.resize(obstacles_count);
        obstacle_maximum_x.resize(obstacles_count);
        obstacle_minimum_y.resize(obstacles_count);
        obstacle_maximum_y.resize(obstacles_count);

        for (int j = 0; j < obstacles_count; j++)
        {
            int obstacle_corners_count = obstacles[j].obstacleCorners.size();
            if (obstacle_corners_count > 0)
            {
                float min_x = obstacles[j].obstacleCorners[0].x;
                float max_x = min_x;
                float min_y = obstacles[j].obstacleCorners[0].y;
                float max_y = min_y;

                for (int k = 1; k < obstacle_corners_count; k++)
                {
                    Float2 obstacle_corner = obstacles[j].obstacleCorners[k];
                    min_x = MathUtils::min(min_x, obstacle_corner.x);
                    max_x = MathUtils::max(max_x, obstacle_corner.x);
                    min_y = MathUtils::min(min_y, obstacle_corner.y);
                    max_y = MathUtils::max(max_y, obstacle_corner.y);
                }

                obstacle_minimum_x[j] = min_x;
                obstacle_maximum_x[j] = max_x;
                obstacle_minimum_y[j] = min_y;
                obstacle_maximum_y[j] = max_y;
            }
            else
            {
                obstacle_minimum_x[j] = 0.0f;
                obstacle_maximum_x[j] = -1.0f;
                obstacle_minimum_y[j] = 0.0f;
                obstacle_maximum_y[j] = -1.0f;
            }
        }

        for (int i = 0; i < world_bound_corners_count; i++)
        {
            int iNext = i + 1;
            if (iNext == world_bound_corners_count)
            {
                iNext = 0;
            }

            Float2 p1 = worldBoundCorners[i];
            Float2 p2 = worldBoundCorners[iNext];
            float minDistanceSqr = MathUtils::FLOAT_MAX_VALUE;

            for (int j = 0; j < obstacles_count; j++)
            {
                int obstacle_corners_count = obstacles[j].obstacleCorners.size();
                for (int k = 0; k < obstacle_corners_count; k++)
                {
                    Float2 obstacle_corner = obstacles[j].obstacleCorners[k];
                    if (worldBounds.IsInside(obstacle_corner))
                    {
                        Float2 projectedPoint = VectorUtils::FindNearestPointOnLineSegment(p1, p2, obstacle_corner);
                        float distanceSqr = (obstacle_corner - projectedPoint).length_squared();

                        if (distanceSqr > 0.0f && distanceSqr < minDistanceSqr)
                        {
                            minDistanceSqr = distanceSqr;
                        }
                    }
                }
            }

            int nSubdivides = (int)(0.5f * (p2 - p1).length() / MathUtils::sqrt(minDistanceSqr));
            if (nSubdivides > 5)
            {
                nSubdivides = 5;
            }

            Float2 diff_p2_p1 = p2 - p1;
            Float2 normal = VectorUtils::PerpendicularCounterClockwise(diff_p2_p1).normalized() * 0.001f;

            for (int j = 0; j < nSubdivides; j++)
            {
                float f1 = 1.0f * (j + 1) / (nSubdivides + 1);
                float f2 = 1.0f - f1;

                Float2 subdividedCorner = p1 * f1 + p2 * f2;
                bool isInsideObstacle = false;

                for (int k = 0; k < obstacles_count; k++)
                {
                    if (!isInsideObstacle)
                    {
                        Float2 subdividedCornerWithOffset = subdividedCorner + normal;

                        if (subdividedCornerWithOffset.x >= obstacle_minimum_x[k] &&
                            subdividedCornerWithOffset.x <= obstacle_maximum_x[k] &&
                            subdividedCornerWithOffset.y >= obstacle_minimum_y[k] &&
                            subdividedCornerWithOffset.y <= obstacle_maximum_y[k] &&
                            VectorUtils::IsPointInPolygonWithAabb(
                                subdividedCornerWithOffset,
                                obstacles[k].obstacleCorners,
                                obstacle_minimum_x[k],
                                obstacle_maximum_x[k],
                                obstacle_minimum_y[k],
                                obstacle_maximum_y[k]))
                        {
                            isInsideObstacle = true;
                        }
                    }
                }

                if (!isInsideObstacle)
                {
                    subdividedWorldBoundCorners.push_back(p1 * f1 + p2 * f2);
                }
            }
        }

        int subdivided_world_bound_corners_count = subdividedWorldBoundCorners.size();
        for (int i = 0; i < subdivided_world_bound_corners_count; i++)
        {
            worldBoundCorners.push_back(subdividedWorldBoundCorners[i]);
        }

        return worldBoundCorners;
    }

    void NavMesh::SubdivideAndBuildConstrainedTriangulation(vector<Obstacle> &obstacles, const string &reason)
    {
        vector<Float2> worldBoundCorners = GetSubdividedWorldBoundEdges(obstacles);
        totalNumberOfWorldBoundCorners = worldBoundCorners.size();

        allPoints.clear();
        obstacleWalkabilityIndices.clear();
        isObstacleCornerIntersectingWithWorldBounds.clear();

        for (int i = 0; i < totalNumberOfWorldBoundCorners; i++)
        {
            allPoints.push_back(worldBoundCorners[i]);
            obstacleWalkabilityIndices.push_back(-1);
            isObstacleCornerIntersectingWithWorldBounds.push_back(false);
        }

        vector<ConstraintEdge> constraintEdges;
        if (obstacles.size() > 0)
        {
            AddObstaclesWithConstraints(
                obstacles,
                constraintEdges,
                allPoints,
                obstacleWalkabilityIndices,
                obstacleIntersections,
                isObstacleCornerIntersectingWithWorldBounds);
        }

        delaunator.Create(allPoints);
        delaunator.ClearTemporaryLists();

        constrainautor.Create(delaunator, constraintEdges, reason);
        constrainautor.ClearTemporaryLists();
    }

    void NavMesh::FindWalkableTriangles(vector<Obstacle> &obstacles)
    {
        unwalkableTriangles.clear();
        walkableTriangles.clear();
        unwalkableTrianglesObstacleIndices.clear();

        int all_triangles_count = allTriangles.size();
        allToUnwalkableTriangleIndices.resize(all_triangles_count);

        for (int i = 0; i < all_triangles_count; i++)
        {
            int obstacle_index = trianglesWalkability[i];

            if (obstacle_index != -1)
            {
                allToUnwalkableTriangleIndices[i] = unwalkableTriangles.size();
                unwalkableTriangles.push_back(i);
                unwalkableTrianglesObstacleIndices.push_back(obstacle_index);
            }
            else
            {
                allToUnwalkableTriangleIndices[i] = -1;
                walkableTriangles.push_back(i);
            }
        }
    }

    void NavMesh::MarkObstacleTrianglesInGrid(
        vector<Float2> &obstacle_corners,
        int mark_value,
        bool check_unmarked_only)
    {
        int corners_count = obstacle_corners.size();
        if (corners_count == 0 || centroid_grid_resolution <= 0)
        {
            return;
        }

        float obstacle_minimum_x = obstacle_corners[0].x;
        float obstacle_maximum_x = obstacle_minimum_x;
        float obstacle_minimum_y = obstacle_corners[0].y;
        float obstacle_maximum_y = obstacle_minimum_y;

        for (int c = 1; c < corners_count; c++)
        {
            Float2 corner = obstacle_corners[c];
            obstacle_minimum_x = MathUtils::min(obstacle_minimum_x, corner.x);
            obstacle_maximum_x = MathUtils::max(obstacle_maximum_x, corner.x);
            obstacle_minimum_y = MathUtils::min(obstacle_minimum_y, corner.y);
            obstacle_maximum_y = MathUtils::max(obstacle_maximum_y, corner.y);
        }

        float epsilon = 0.001f;
        if (obstacle_maximum_x + epsilon < centroid_grid_minimum_x ||
            obstacle_minimum_x - epsilon > centroid_grid_maximum_x ||
            obstacle_maximum_y + epsilon < centroid_grid_minimum_y ||
            obstacle_minimum_y - epsilon > centroid_grid_maximum_y)
        {
            return;
        }

        int maximum_cell_index = centroid_grid_resolution - 1;
        int minimum_cell_x = MathUtils::clamp(
            (int)MathUtils::floor((obstacle_minimum_x - epsilon - centroid_grid_minimum_x) * centroid_grid_inverse_cell_x),
            0,
            maximum_cell_index);
        int maximum_cell_x = MathUtils::clamp(
            (int)MathUtils::floor((obstacle_maximum_x + epsilon - centroid_grid_minimum_x) * centroid_grid_inverse_cell_x),
            0,
            maximum_cell_index);
        int minimum_cell_y = MathUtils::clamp(
            (int)MathUtils::floor((obstacle_minimum_y - epsilon - centroid_grid_minimum_y) * centroid_grid_inverse_cell_y),
            0,
            maximum_cell_index);
        int maximum_cell_y = MathUtils::clamp(
            (int)MathUtils::floor((obstacle_maximum_y + epsilon - centroid_grid_minimum_y) * centroid_grid_inverse_cell_y),
            0,
            maximum_cell_index);

        if (corners_count < 16)
        {
            for (int cx = minimum_cell_x; cx <= maximum_cell_x; cx++)
            {
                int row_offset = cx * centroid_grid_resolution;
                for (int cy = minimum_cell_y; cy <= maximum_cell_y; cy++)
                {
                    int cell_index = row_offset + cy;
                    int start = centroid_grid_cell_starts[cell_index];
                    int end = start + centroid_grid_cell_counts[cell_index];

                    for (int entry_index = start; entry_index < end; entry_index++)
                    {
                        int triangle_index = centroid_grid_triangles[entry_index];
                        bool should_test = check_unmarked_only
                                               ? (trianglesWalkability[triangle_index] == -1)
                                               : (trianglesWalkability[triangle_index] != -1);

                        if (should_test &&
                            VectorUtils::IsPointInPolygonWithAabb(
                                allTriangleCentroids[triangle_index],
                                obstacle_corners,
                                obstacle_minimum_x,
                                obstacle_maximum_x,
                                obstacle_minimum_y,
                                obstacle_maximum_y))
                        {
                            trianglesWalkability[triangle_index] = mark_value;
                        }
                    }
                }
            }
            return;
        }

        int row_count = maximum_cell_y - minimum_cell_y + 1;
        polygon_row_edge_counts.resize(row_count);
        polygon_row_edge_starts.resize(row_count);
        polygon_row_edge_write_offsets.resize(row_count);
        polygon_row_minimum_x.resize(row_count);
        polygon_row_maximum_x.resize(row_count);

        for (int r = 0; r < row_count; r++)
        {
            polygon_row_edge_counts[r] = 0;
            polygon_row_minimum_x[r] = MathUtils::FLOAT_MAX_VALUE;
            polygon_row_maximum_x[r] = -MathUtils::FLOAT_MAX_VALUE;
        }

        polygon_edge_x0.resize(corners_count);
        polygon_edge_y0.resize(corners_count);
        polygon_edge_x1.resize(corners_count);
        polygon_edge_y1.resize(corners_count);
        polygon_row_temporary_rows.clear();
        polygon_row_temporary_edges.clear();

        int prev_corner_index = corners_count - 1;
        for (int i = 0; i < corners_count; i++)
        {
            float x0 = obstacle_corners[i].x;
            float y0 = obstacle_corners[i].y;
            float x1 = obstacle_corners[prev_corner_index].x;
            float y1 = obstacle_corners[prev_corner_index].y;
            polygon_edge_x0[i] = x0;
            polygon_edge_y0[i] = y0;
            polygon_edge_x1[i] = x1;
            polygon_edge_y1[i] = y1;
            prev_corner_index = i;

            if (y0 != y1)
            {
                float edge_minimum_y = MathUtils::min(y0, y1);
                float edge_maximum_y = MathUtils::max(y0, y1);
                float edge_minimum_x = MathUtils::min(x0, x1);
                float edge_maximum_x = MathUtils::max(x0, x1);

                int row_minimum = MathUtils::clamp(
                                      (int)MathUtils::floor((edge_minimum_y - epsilon - centroid_grid_minimum_y) * centroid_grid_inverse_cell_y),
                                      minimum_cell_y,
                                      maximum_cell_y) -
                                  minimum_cell_y;
                int row_maximum = MathUtils::clamp(
                                      (int)MathUtils::floor((edge_maximum_y + epsilon - centroid_grid_minimum_y) * centroid_grid_inverse_cell_y),
                                      minimum_cell_y,
                                      maximum_cell_y) -
                                  minimum_cell_y;

                for (int r = row_minimum; r <= row_maximum; r++)
                {
                    polygon_row_temporary_rows.push_back(r);
                    polygon_row_temporary_edges.push_back(i);
                    polygon_row_edge_counts[r]++;
                    polygon_row_minimum_x[r] = MathUtils::min(polygon_row_minimum_x[r], edge_minimum_x);
                    polygon_row_maximum_x[r] = MathUtils::max(polygon_row_maximum_x[r], edge_maximum_x);
                }
            }
        }

        int total_row_entries = polygon_row_temporary_rows.size();
        polygon_row_edges.resize(total_row_entries);

        int running_start = 0;
        for (int r = 0; r < row_count; r++)
        {
            polygon_row_edge_starts[r] = running_start;
            polygon_row_edge_write_offsets[r] = running_start;
            running_start += polygon_row_edge_counts[r];
        }

        for (int k = 0; k < total_row_entries; k++)
        {
            int r = polygon_row_temporary_rows[k];
            int write_index = polygon_row_edge_write_offsets[r];
            polygon_row_edge_write_offsets[r] = write_index + 1;
            polygon_row_edges[write_index] = polygon_row_temporary_edges[k];
        }

        for (int cy = minimum_cell_y; cy <= maximum_cell_y; cy++)
        {
            int r = cy - minimum_cell_y;
            int row_edges_count = polygon_row_edge_counts[r];
            if (row_edges_count > 0)
            {
                float row_minimum_x = polygon_row_minimum_x[r] - epsilon;
                float row_maximum_x = polygon_row_maximum_x[r] + epsilon;
                int row_minimum_cell_x = MathUtils::clamp(
                    (int)MathUtils::floor((row_minimum_x - centroid_grid_minimum_x) * centroid_grid_inverse_cell_x),
                    minimum_cell_x,
                    maximum_cell_x);
                int row_maximum_cell_x = MathUtils::clamp(
                    (int)MathUtils::floor((row_maximum_x - centroid_grid_minimum_x) * centroid_grid_inverse_cell_x),
                    minimum_cell_x,
                    maximum_cell_x);

                int row_edge_start = polygon_row_edge_starts[r];
                int row_edge_end = row_edge_start + row_edges_count;

                for (int cx = row_minimum_cell_x; cx <= row_maximum_cell_x; cx++)
                {
                    int cell_index = cx * centroid_grid_resolution + cy;
                    int start = centroid_grid_cell_starts[cell_index];
                    int end = start + centroid_grid_cell_counts[cell_index];

                    for (int entry_index = start; entry_index < end; entry_index++)
                    {
                        int triangle_index = centroid_grid_triangles[entry_index];
                        bool should_test = check_unmarked_only
                                               ? (trianglesWalkability[triangle_index] == -1)
                                               : (trianglesWalkability[triangle_index] != -1);

                        if (should_test)
                        {
                            float px = allTriangleCentroids[triangle_index].x;
                            float py = allTriangleCentroids[triangle_index].y;

                            if (px >= row_minimum_x && px <= row_maximum_x &&
                                py >= obstacle_minimum_y && py <= obstacle_maximum_y)
                            {
                                bool inside = false;
                                for (int e = row_edge_start; e < row_edge_end; e++)
                                {
                                    int edge_index = polygon_row_edges[e];
                                    float iy = polygon_edge_y0[edge_index];
                                    float jy = polygon_edge_y1[edge_index];

                                    if ((iy > py) != (jy > py) &&
                                        px < (polygon_edge_x1[edge_index] - polygon_edge_x0[edge_index]) * (py - iy) / (jy - iy) + polygon_edge_x0[edge_index])
                                    {
                                        inside = !inside;
                                    }
                                }

                                if (inside)
                                {
                                    trianglesWalkability[triangle_index] = mark_value;
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    void NavMesh::FindWalkableEdges(vector<Obstacle> &obstacles)
    {
        edgesWalkability.resize(delaunator.trianglesLen);

        int edges_walkability_count = edgesWalkability.size();
        for (int i = 0; i < edges_walkability_count; i++)
        {
            edgesWalkability[i] = true;
        }

        int all_triangles_count = allTriangles.size();
        trianglesWalkability.resize(all_triangles_count);

        for (int i = 0; i < all_triangles_count; i++)
        {
            trianglesWalkability[i] = -1;
        }

        int obstacles_count = obstacles.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            MarkObstacleTrianglesInGrid(obstacles[i].obstacleCorners, i, true);
        }

        for (int i = 0; i < obstacles_count; i++)
        {
            if (obstacles[i].isWalkable)
            {
                MarkObstacleTrianglesInGrid(obstacles[i].obstacleCorners, -1, false);
            }
        }

        for (int i = 0; i < all_triangles_count; i++)
        {
            if (!worldBounds.IsInside(allTriangleCentroids[i]))
            {
                trianglesWalkability[i] = -2;
            }
        }

        for (int i = 0; i < all_triangles_count; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                int e = 3 * i + j;
                int opposite = delaunator.halfedges[e];

                if (opposite >= 0)
                {
                    int nextTriangle = Delaunator::TriangleOfEdge(opposite);
                    if ((trianglesWalkability[i] != -1 && trianglesWalkability[nextTriangle] != -1))
                    {
                        edgesWalkability[e] = false;
                        edgesWalkability[opposite] = false;
                    }
                }
            }
        }

        int all_edges_count = allEdges.size();
        for (int i = 0; i < all_edges_count; i++)
        {
            int p = allEdges[i].p;
            int q = allEdges[i].q;

            Float2 midPoint = (allPoints[p] + allPoints[q]) * 0.5f;

            if (!worldBounds.IsInside(midPoint))
            {
                if (isObstacleCornerIntersectingWithWorldBounds[p] && isObstacleCornerIntersectingWithWorldBounds[q])
                {
                    int e = allEdges[i].index;
                    edgesWalkability[e] = false;
                }
                else if (
                    (isObstacleCornerIntersectingWithWorldBounds[p] && q < totalNumberOfWorldBoundCorners) ||
                    (isObstacleCornerIntersectingWithWorldBounds[q] && p < totalNumberOfWorldBoundCorners))
                {
                    int e = allEdges[i].index;
                    edgesWalkability[e] = false;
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

    void NavMesh::CalculateTriangleBounds()
    {
        int all_triangles_count = allTriangles.size();
        allTriangleBounds.resize(all_triangles_count);

        for (int i = 0; i < all_triangles_count; i++)
        {
            int e0 = 3 * i;
            Float2 p0 = allPoints[delaunator.triangles[e0]];
            Float2 p1 = allPoints[delaunator.triangles[e0 + 1]];
            Float2 p2 = allPoints[delaunator.triangles[e0 + 2]];

            float min_x = MathUtils::min(p0.x, p1.x);
            min_x = MathUtils::min(min_x, p2.x);
            float max_x = MathUtils::max(p0.x, p1.x);
            max_x = MathUtils::max(max_x, p2.x);

            float min_y = MathUtils::min(p0.y, p1.y);
            min_y = MathUtils::min(min_y, p2.y);
            float max_y = MathUtils::max(p0.y, p1.y);
            max_y = MathUtils::max(max_y, p2.y);

            allTriangleBounds[i] = Aabb{
                .minX = min_x,
                .maxX = max_x,
                .minY = min_y,
                .maxY = max_y,
            };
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

    void NavMesh::CalculateTriangleCentroids()
    {
        int all_triangles_count = allTriangles.size();
        allTriangleCentroids.resize(all_triangles_count);

        if (all_triangles_count == 0)
        {
            centroid_grid_resolution = 0;
            return;
        }

        float one_third = 1.0f / 3.0f;
        float minimum_x = MathUtils::FLOAT_MAX_VALUE;
        float maximum_x = -MathUtils::FLOAT_MAX_VALUE;
        float minimum_y = MathUtils::FLOAT_MAX_VALUE;
        float maximum_y = -MathUtils::FLOAT_MAX_VALUE;

        for (int i = 0; i < all_triangles_count; i++)
        {
            int e0 = 3 * i;
            Float2 p1 = allPoints[delaunator.triangles[e0]];
            Float2 p2 = allPoints[delaunator.triangles[e0 + 1]];
            Float2 p3 = allPoints[delaunator.triangles[e0 + 2]];

            Float2 centroid = (p1 + p2 + p3) * one_third;
            allTriangleCentroids[i] = centroid;

            minimum_x = MathUtils::min(minimum_x, centroid.x);
            maximum_x = MathUtils::max(maximum_x, centroid.x);
            minimum_y = MathUtils::min(minimum_y, centroid.y);
            maximum_y = MathUtils::max(maximum_y, centroid.y);
        }

        centroid_grid_minimum_x = minimum_x;
        centroid_grid_maximum_x = maximum_x;
        centroid_grid_minimum_y = minimum_y;
        centroid_grid_maximum_y = maximum_y;

        centroid_grid_resolution = MathUtils::clamp((int)MathUtils::sqrt((float)all_triangles_count), 16, 128);

        float span_x = maximum_x - minimum_x;
        if (span_x < 0.001f)
        {
            span_x = 1.0f;
        }
        float span_y = maximum_y - minimum_y;
        if (span_y < 0.001f)
        {
            span_y = 1.0f;
        }

        centroid_grid_inverse_cell_x = (float)centroid_grid_resolution / span_x;
        centroid_grid_inverse_cell_y = (float)centroid_grid_resolution / span_y;

        int total_cells = centroid_grid_resolution * centroid_grid_resolution;
        centroid_grid_cell_counts.resize(total_cells);
        centroid_grid_cell_starts.resize(total_cells);
        centroid_grid_write_offsets.resize(total_cells);

        for (int i = 0; i < total_cells; i++)
        {
            centroid_grid_cell_counts[i] = 0;
        }

        centroid_grid_triangle_cells.resize(all_triangles_count);
        centroid_grid_triangles.resize(all_triangles_count);

        int maximum_cell_index = centroid_grid_resolution - 1;
        for (int i = 0; i < all_triangles_count; i++)
        {
            Float2 centroid = allTriangleCentroids[i];
            int cx = MathUtils::clamp(
                (int)MathUtils::floor((centroid.x - minimum_x) * centroid_grid_inverse_cell_x),
                0,
                maximum_cell_index);
            int cy = MathUtils::clamp(
                (int)MathUtils::floor((centroid.y - minimum_y) * centroid_grid_inverse_cell_y),
                0,
                maximum_cell_index);
            int cell_index = cx * centroid_grid_resolution + cy;
            centroid_grid_triangle_cells[i] = cell_index;
            centroid_grid_cell_counts[cell_index]++;
        }

        int running_start = 0;
        for (int i = 0; i < total_cells; i++)
        {
            centroid_grid_cell_starts[i] = running_start;
            centroid_grid_write_offsets[i] = running_start;
            running_start += centroid_grid_cell_counts[i];
        }

        for (int i = 0; i < all_triangles_count; i++)
        {
            int cell_index = centroid_grid_triangle_cells[i];
            int write_index = centroid_grid_write_offsets[cell_index];
            centroid_grid_write_offsets[cell_index] = write_index + 1;
            centroid_grid_triangles[write_index] = i;
        }
    }

    void NavMesh::CreateTriangulationSearch()
    {
        int trianglesCount = allTriangles.size();
        int resolution = 40;

        Aabb triangulationGridBounds = Aabb{
            .minX = worldBounds.minX - 1.0f,
            .maxX = worldBounds.maxX + 1.0f,
            .minY = worldBounds.minY - 1.0f,
            .maxY = worldBounds.maxY + 1.0f};

        allTriangulationGridSearch.BeginCreate(triangulationGridBounds, resolution);

        float node_diameter_x = allTriangulationGridSearch.nodeDiameterX;
        float node_diameter_y = allTriangulationGridSearch.nodeDiameterY;
        float bounds_min_x = triangulationGridBounds.minX;
        float bounds_min_y = triangulationGridBounds.minY;

        for (int i = 0; i < trianglesCount; i++)
        {
            int e0 = 3 * i;
            Float2 p1 = allPoints[delaunator.triangles[e0]];
            Float2 p2 = allPoints[delaunator.triangles[e0 + 1]];
            Float2 p3 = allPoints[delaunator.triangles[e0 + 2]];

            int ip1x = allTriangulationGridSearch.GetGridIndexX(p1);
            int ip2x = allTriangulationGridSearch.GetGridIndexX(p2);
            int ip3x = allTriangulationGridSearch.GetGridIndexX(p3);

            int ip1y = allTriangulationGridSearch.GetGridIndexY(p1);
            int ip2y = allTriangulationGridSearch.GetGridIndexY(p2);
            int ip3y = allTriangulationGridSearch.GetGridIndexY(p3);

            int minX = MathUtils::min(ip1x, ip2x);
            minX = MathUtils::min(minX, ip3x);
            int maxX = MathUtils::max(ip1x, ip2x);
            maxX = MathUtils::max(maxX, ip3x);

            int minY = MathUtils::min(ip1y, ip2y);
            minY = MathUtils::min(minY, ip3y);
            int maxY = MathUtils::max(ip1y, ip2y);
            maxY = MathUtils::max(maxY, ip3y);

            minX = MathUtils::clamp(minX, 0, resolution - 1);
            maxX = MathUtils::clamp(maxX, 0, resolution - 1);
            minY = MathUtils::clamp(minY, 0, resolution - 1);
            maxY = MathUtils::clamp(maxY, 0, resolution - 1);

            if (minX == maxX && minY == maxY)
            {
                int ik = minX * resolution + minY;
                allTriangulationGridSearch.AddTriangleCell(ik, i);
            }
            else
            {
                for (int ix = minX; ix <= maxX; ix++)
                {
                    float cx0 = node_diameter_x * ix + bounds_min_x;
                    float cx1 = cx0 + node_diameter_x;

                    for (int iy = minY; iy <= maxY; iy++)
                    {
                        float cy0 = node_diameter_y * iy + bounds_min_y;
                        float cy1 = cy0 + node_diameter_y;

                        if (TriangulationGridSearch::DoesTriangleOverlapCell(p1, p2, p3, cx0, cx1, cy0, cy1))
                        {
                            int ik = ix * resolution + iy;
                            allTriangulationGridSearch.AddTriangleCell(ik, i);
                        }
                    }
                }
            }
        }

        allTriangulationGridSearch.FinishCreate();
    }

    void NavMesh::CalculateEdgesAroundPointsMap()
    {
        int all_points_count = allPoints.size();
        edgesAroundPointsMap.resize(all_points_count);

        for (int i = 0; i < all_points_count; i++)
        {
            edgesAroundPointsMap[i].clear();
        }

        int all_edges_count = allEdges.size();
        for (int i = 0; i < all_edges_count; i++)
        {
            int p = allEdges[i].p;
            int q = allEdges[i].q;

            edgesAroundPointsMap[p].push_back(i);
            edgesAroundPointsMap[q].push_back(i);
        }
    }

    void NavMesh::CalculateHullEdgeTriangulationEdgeToObstacleIndices()
    {
        hullEdgeTriangulationEdgeToObstacleIndices.clear();
        for (int i = 0; i < delaunator.trianglesLen; i++)
        {
            hullEdgeTriangulationEdgeToObstacleIndices.push_back(-1);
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

    vector<Float2> NavMesh::GetDefaultWorldBounds()
    {
        vector<Float2> points;
        points.push_back(Float2(worldBounds.minX, worldBounds.minY));
        points.push_back(Float2(worldBounds.maxX, worldBounds.minY));
        points.push_back(Float2(worldBounds.maxX, worldBounds.maxY));
        points.push_back(Float2(worldBounds.minX, worldBounds.maxY));

        return points;
    }

    void NavMesh::AddObstacles(vector<Obstacle> &obstacles)
    {
        int obstacles_count = obstacles.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            AddObstacle(obstacles, i);
        }
    }

    void NavMesh::AddObstaclesWithConstraints(
        vector<Obstacle> &obstacles,
        vector<ConstraintEdge> &constraintEdges,
        vector<Float2> &newPoints,
        vector<int> &newObstacleWalkablityIndices,
        vector<vector<int>> &newObstacleIntersections,
        vector<bool> &newIsObstacleCornerIntersectingWithWorldBounds)
    {
        float intersection_search_epsilon = 0.001f;
        float intersection_parallel_epsilon = 0.00001f;
        float intersection_endpoint_epsilon = 0.00001f;
        float intersection_collinearity_epsilon = 0.00001f;
        float broadphase_padding = 6.0f * intersection_search_epsilon;

        int obstaclesCount = obstacles.size();
        newObstacleIntersections.resize(obstaclesCount);
        obstacle_corner_offsets.resize(obstaclesCount);

        int totalCornersCount = 0;
        for (int i = 0; i < obstaclesCount; i++)
        {
            newObstacleIntersections[i].clear();
            obstacle_corner_offsets[i] = totalCornersCount;
            totalCornersCount += obstacles[i].obstacleCorners.size();
        }

        segment_starts.resize(totalCornersCount);
        segment_ends.resize(totalCornersCount);
        segment_minimum_x.resize(totalCornersCount);
        segment_maximum_x.resize(totalCornersCount);
        segment_minimum_y.resize(totalCornersCount);
        segment_maximum_y.resize(totalCornersCount);
        segment_obstacle_indices.resize(totalCornersCount);
        segment_cell_minimum_x.resize(totalCornersCount);
        segment_cell_maximum_x.resize(totalCornersCount);
        segment_cell_minimum_y.resize(totalCornersCount);
        segment_cell_maximum_y.resize(totalCornersCount);

        corner_intersection_heads.resize(totalCornersCount);
        corner_intersection_counts.resize(totalCornersCount);
        for (int i = 0; i < totalCornersCount; i++)
        {
            corner_intersection_heads[i] = -1;
            corner_intersection_counts[i] = 0;
        }

        intersection_points_pool.clear();
        intersection_partner_records.clear();
        intersection_new_point_indices.clear();
        intersection_next_records.clear();

        float all_minimum_x = MathUtils::FLOAT_MAX_VALUE;
        float all_maximum_x = -MathUtils::FLOAT_MAX_VALUE;
        float all_minimum_y = MathUtils::FLOAT_MAX_VALUE;
        float all_maximum_y = -MathUtils::FLOAT_MAX_VALUE;

        int totalCornerIndex = 0;
        for (int i = 0; i < obstaclesCount; i++)
        {
            int obstacleCornersCount = obstacles[i].obstacleCorners.size();
            for (int j = 0; j < obstacleCornersCount; j++)
            {
                int nextCornerIndex = j + 1;
                if (nextCornerIndex >= obstacleCornersCount)
                {
                    nextCornerIndex = 0;
                }

                Float2 segmentStart = obstacles[i].obstacleCorners[j];
                Float2 segmentEnd = obstacles[i].obstacleCorners[nextCornerIndex];

                float min_x = MathUtils::min(segmentStart.x, segmentEnd.x);
                float max_x = MathUtils::max(segmentStart.x, segmentEnd.x);
                float min_y = MathUtils::min(segmentStart.y, segmentEnd.y);
                float max_y = MathUtils::max(segmentStart.y, segmentEnd.y);

                all_minimum_x = MathUtils::min(all_minimum_x, min_x);
                all_maximum_x = MathUtils::max(all_maximum_x, max_x);
                all_minimum_y = MathUtils::min(all_minimum_y, min_y);
                all_maximum_y = MathUtils::max(all_maximum_y, max_y);

                segment_starts[totalCornerIndex] = segmentStart;
                segment_ends[totalCornerIndex] = segmentEnd;
                segment_minimum_x[totalCornerIndex] = min_x;
                segment_maximum_x[totalCornerIndex] = max_x;
                segment_minimum_y[totalCornerIndex] = min_y;
                segment_maximum_y[totalCornerIndex] = max_y;
                segment_obstacle_indices[totalCornerIndex] = i;

                totalCornerIndex++;
            }
        }

        if (totalCornersCount > 0)
        {
            int grid_resolution = MathUtils::clamp((int)MathUtils::sqrt((float)totalCornersCount), 16, 128);
            float span_x = all_maximum_x - all_minimum_x;
            if (span_x < 0.001f)
            {
                span_x = 1.0f;
            }
            float span_y = all_maximum_y - all_minimum_y;
            if (span_y < 0.001f)
            {
                span_y = 1.0f;
            }

            float inverse_cell_x = (float)grid_resolution / span_x;
            float inverse_cell_y = (float)grid_resolution / span_y;
            int total_cells = grid_resolution * grid_resolution;

            segment_grid_cell_counts.resize(total_cells);
            segment_grid_cell_starts.resize(total_cells);
            segment_grid_write_offsets.resize(total_cells);

            for (int i = 0; i < total_cells; i++)
            {
                segment_grid_cell_counts[i] = 0;
            }

            segment_grid_temporary_cells.clear();
            segment_grid_temporary_segments.clear();

            int maximum_cell_index = grid_resolution - 1;
            for (int i = 0; i < totalCornersCount; i++)
            {
                int cell_min_x = MathUtils::clamp(
                    (int)MathUtils::floor((segment_minimum_x[i] - broadphase_padding - all_minimum_x) * inverse_cell_x),
                    0,
                    maximum_cell_index);
                int cell_max_x = MathUtils::clamp(
                    (int)MathUtils::floor((segment_maximum_x[i] + broadphase_padding - all_minimum_x) * inverse_cell_x),
                    0,
                    maximum_cell_index);
                int cell_min_y = MathUtils::clamp(
                    (int)MathUtils::floor((segment_minimum_y[i] - broadphase_padding - all_minimum_y) * inverse_cell_y),
                    0,
                    maximum_cell_index);
                int cell_max_y = MathUtils::clamp(
                    (int)MathUtils::floor((segment_maximum_y[i] + broadphase_padding - all_minimum_y) * inverse_cell_y),
                    0,
                    maximum_cell_index);

                segment_cell_minimum_x[i] = cell_min_x;
                segment_cell_maximum_x[i] = cell_max_x;
                segment_cell_minimum_y[i] = cell_min_y;
                segment_cell_maximum_y[i] = cell_max_y;

                for (int cx = cell_min_x; cx <= cell_max_x; cx++)
                {
                    int row_offset = cx * grid_resolution;
                    for (int cy = cell_min_y; cy <= cell_max_y; cy++)
                    {
                        int cell_index = row_offset + cy;
                        segment_grid_temporary_cells.push_back(cell_index);
                        segment_grid_temporary_segments.push_back(i);
                        segment_grid_cell_counts[cell_index]++;
                    }
                }
            }

            int total_entries = segment_grid_temporary_cells.size();
            segment_grid_entries.resize(total_entries);

            int running_start = 0;
            for (int i = 0; i < total_cells; i++)
            {
                segment_grid_cell_starts[i] = running_start;
                segment_grid_write_offsets[i] = running_start;
                running_start += segment_grid_cell_counts[i];
            }

            for (int i = 0; i < total_entries; i++)
            {
                int cell_index = segment_grid_temporary_cells[i];
                int write_index = segment_grid_write_offsets[cell_index];
                segment_grid_write_offsets[cell_index] = write_index + 1;
                segment_grid_entries[write_index] = segment_grid_temporary_segments[i];
            }

            segment_visited_stamps.resize(totalCornersCount);
            for (int i = 0; i < totalCornersCount; i++)
            {
                segment_visited_stamps[i] = 0;
            }

            for (int i = 0; i < totalCornersCount; i++)
            {
                int current_stamp = i + 1;
                segment_candidates.clear();

                int iSegmentObstacleIndex = segment_obstacle_indices[i];
                float i_padded_minimum_x = segment_minimum_x[i] - broadphase_padding;
                float i_padded_maximum_x = segment_maximum_x[i] + broadphase_padding;
                float i_padded_minimum_y = segment_minimum_y[i] - broadphase_padding;
                float i_padded_maximum_y = segment_maximum_y[i] + broadphase_padding;

                int cell_min_x = segment_cell_minimum_x[i];
                int cell_max_x = segment_cell_maximum_x[i];
                int cell_min_y = segment_cell_minimum_y[i];
                int cell_max_y = segment_cell_maximum_y[i];

                for (int cx = cell_min_x; cx <= cell_max_x; cx++)
                {
                    int row_offset = cx * grid_resolution;
                    for (int cy = cell_min_y; cy <= cell_max_y; cy++)
                    {
                        int cell_index = row_offset + cy;
                        int start = segment_grid_cell_starts[cell_index];
                        int end = start + segment_grid_cell_counts[cell_index];

                        for (int entry_index = start; entry_index < end; entry_index++)
                        {
                            int neighbour = segment_grid_entries[entry_index];
                            if (neighbour > i && segment_visited_stamps[neighbour] != current_stamp)
                            {
                                segment_visited_stamps[neighbour] = current_stamp;

                                if (segment_obstacle_indices[neighbour] != iSegmentObstacleIndex &&
                                    segment_minimum_x[neighbour] <= i_padded_maximum_x &&
                                    segment_maximum_x[neighbour] >= i_padded_minimum_x &&
                                    segment_minimum_y[neighbour] <= i_padded_maximum_y &&
                                    segment_maximum_y[neighbour] >= i_padded_minimum_y)
                                {
                                    segment_candidates.push_back(neighbour);
                                }
                            }
                        }
                    }
                }

                int candidates_count = segment_candidates.size();
                if (candidates_count > 1)
                {
                    HeapSort::Sort(segment_candidates);
                }

                Float2 startPointI = segment_starts[i];
                Float2 endPointI = segment_ends[i];

                for (int j = 0; j < candidates_count; j++)
                {
                    int neighbour = segment_candidates[j];
                    int neighbourSegmentObstacleIndex = segment_obstacle_indices[neighbour];

                    Float2 startPointNeighbour = segment_starts[neighbour];
                    Float2 endPointNeighbour = segment_ends[neighbour];

                    LineSegmentsIntersectionResult result = VectorUtils::LineSegmentsIntersection(
                        startPointI,
                        endPointI,
                        startPointNeighbour,
                        endPointNeighbour,
                        intersection_parallel_epsilon,
                        intersection_endpoint_epsilon);
                    if (result.intersects &&
                        !VectorUtils::PointOnLine2D(startPointNeighbour, startPointI, endPointI, intersection_collinearity_epsilon) &&
                        !VectorUtils::PointOnLine2D(endPointNeighbour, startPointI, endPointI, intersection_collinearity_epsilon) &&
                        !VectorUtils::PointOnLine2D(startPointI, startPointNeighbour, endPointNeighbour, intersection_collinearity_epsilon) &&
                        !VectorUtils::PointOnLine2D(endPointI, startPointNeighbour, endPointNeighbour, intersection_collinearity_epsilon))
                    {
                        int owner_record = intersection_points_pool.size();
                        intersection_points_pool.push_back(result.intersection);
                        intersection_partner_records.push_back(-1);
                        intersection_new_point_indices.push_back(-1);
                        intersection_next_records.push_back(corner_intersection_heads[i]);
                        corner_intersection_heads[i] = owner_record;
                        corner_intersection_counts[i]++;

                        int partner_record = intersection_points_pool.size();
                        intersection_points_pool.push_back(result.intersection);
                        intersection_partner_records.push_back(owner_record);
                        intersection_new_point_indices.push_back(-1);
                        intersection_next_records.push_back(corner_intersection_heads[neighbour]);
                        corner_intersection_heads[neighbour] = partner_record;
                        corner_intersection_counts[neighbour]++;

                        newObstacleIntersections[iSegmentObstacleIndex].push_back(neighbourSegmentObstacleIndex);
                        newObstacleIntersections[neighbourSegmentObstacleIndex].push_back(iSegmentObstacleIndex);
                    }
                }
            }
        }

        constraint_segments_begin.clear();
        constraint_segments_end.clear();

        for (int i = 0; i < obstaclesCount; i++)
        {
            int newPointsCountStart = newPoints.size();
            int obstacleICornersSize = obstacles[i].obstacleCorners.size();
            int obstacleCornerOffset = obstacle_corner_offsets[i];

            for (int j = 0; j < obstacleICornersSize; j++)
            {
                int jNext = j + 1;
                if (jNext >= obstacleICornersSize)
                {
                    jNext = 0;
                }

                newPoints.push_back(obstacles[i].obstacleCorners[j]);
                newObstacleWalkablityIndices.push_back(i);
                newIsObstacleCornerIntersectingWithWorldBounds.push_back(obstacles[i].isCornerIntersectingWithWorldBounds[j]);

                int currentNewPointsCount = newPoints.size();
                constraint_segments_begin.push_back(currentNewPointsCount - 1);
                constraint_segments_end.push_back(currentNewPointsCount);

                int segment_index = obstacleCornerOffset + j;
                int intersectionPointsByCornersIJCount = corner_intersection_counts[segment_index];
                if (intersectionPointsByCornersIJCount > 0)
                {
                    corner_intersection_records.resize(intersectionPointsByCornersIJCount);
                    int record = corner_intersection_heads[segment_index];
                    for (int position = intersectionPointsByCornersIJCount - 1; position >= 0; position--)
                    {
                        corner_intersection_records[position] = record;
                        record = intersection_next_records[record];
                    }

                    sorted_intersection_indices.resize(intersectionPointsByCornersIJCount);
                    square_distances_from_initial_point.resize(intersectionPointsByCornersIJCount);

                    Float2 corner_start = obstacles[i].obstacleCorners[j];
                    for (int k = 0; k < intersectionPointsByCornersIJCount; k++)
                    {
                        sorted_intersection_indices[k] = k;
                        int record_index = corner_intersection_records[k];
                        square_distances_from_initial_point[k] = (corner_start - intersection_points_pool[record_index]).length_squared();
                    }

                    HeapSort::Sort(sorted_intersection_indices, square_distances_from_initial_point);

                    for (int k = 0; k < intersectionPointsByCornersIJCount; k++)
                    {
                        int kSorted = sorted_intersection_indices[k];
                        int record_index = corner_intersection_records[kSorted];
                        int partner_record = intersection_partner_records[record_index];

                        if (partner_record == -1)
                        {
                            newPoints.push_back(intersection_points_pool[record_index]);
                            newObstacleWalkablityIndices.push_back(i);
                            newIsObstacleCornerIntersectingWithWorldBounds.push_back(obstacles[i].isCornerIntersectingWithWorldBounds[j] && obstacles[i].isCornerIntersectingWithWorldBounds[jNext]);

                            currentNewPointsCount = newPoints.size();
                            constraint_segments_begin.push_back(currentNewPointsCount - 1);
                            constraint_segments_end.push_back(currentNewPointsCount);
                            intersection_new_point_indices[record_index] = currentNewPointsCount - 1;
                        }
                        else
                        {
                            int newPointsBeginIndex = intersection_new_point_indices[partner_record];

                            int currentSegmentsEndCount = constraint_segments_end.size();
                            constraint_segments_end[currentSegmentsEndCount - 1] = newPointsBeginIndex;
                            constraint_segments_begin.push_back(newPointsBeginIndex);

                            currentNewPointsCount = newPoints.size();
                            constraint_segments_end.push_back(currentNewPointsCount);
                        }
                    }
                }
            }

            if (obstacleICornersSize > 0)
            {
                int currentSegmentsEndCount = constraint_segments_end.size();
                constraint_segments_end[currentSegmentsEndCount - 1] = newPointsCountStart;
            }
        }

        int segmentsBeginCount = constraint_segments_begin.size();
        constraintEdges.resize(segmentsBeginCount);

        for (int i = 0; i < segmentsBeginCount; i++)
        {
            constraintEdges[i] = ConstraintEdge{
                .p = constraint_segments_begin[i],
                .q = constraint_segments_end[i]};
        }

        // Currently causes more problems than solving
        // SplitCollinearConstrainedEdges(constraintEdges, newPoints, epsilon);
    }

    void NavMesh::SplitCollinearConstrainedEdges(
        vector<ConstraintEdge> &constraintEdges,
        vector<Float2> &newPoints,
        float epsilon)
    {
        bool anyEdgesAdded = true;
        int anyEdgesAddedCount = 0;
        int maxAnyEdgesAddedCount = constraintEdges.size();
        int newPointsCount = newPoints.size();
        vector<vector<int>> edgeConnections;
        edgeConnections.resize(newPointsCount);

        while (anyEdgesAdded && anyEdgesAddedCount < maxAnyEdgesAddedCount)
        {
            int constraintEdgesCount = constraintEdges.size();
            anyEdgesAdded = false;
            anyEdgesAddedCount++;
            vector<Float2> constrainedEdgeCenters;
            vector<float> constrainedEdgeRadii;
            vector<bool> affectedSegments;
            constrainedEdgeCenters.resize(constraintEdgesCount);
            constrainedEdgeRadii.resize(constraintEdgesCount);
            affectedSegments.resize(constraintEdgesCount);

            float constrainedEdgeMaxRadius = 0.0f;

            for (int i = 0; i < newPointsCount; i++)
            {
                edgeConnections[i].clear();
            }

            for (int i = 0; i < constraintEdgesCount; i++)
            {
                int p = constraintEdges[i].p;
                int q = constraintEdges[i].q;
                Float2 center = (newPoints[p] + newPoints[q]) * 0.5f;
                float radius = (center - newPoints[p]).length();

                constrainedEdgeCenters[i] = center;
                constrainedEdgeRadii[i] = radius;
                affectedSegments[i] = false;

                constrainedEdgeMaxRadius = MathUtils::max(constrainedEdgeMaxRadius, radius);

                edgeConnections[p].push_back(q);
                edgeConnections[q].push_back(p);
            }

            KdTree constrainedEdgeCentersKdTree;
            constrainedEdgeCentersKdTree.make_from_points_2d(constrainedEdgeCenters);

            vector<int> neighbours;

            for (int i = 0; i < constraintEdgesCount; i++)
            {
                if (!affectedSegments[i])
                {
                    float searchDistance = constrainedEdgeMaxRadius + constrainedEdgeRadii[i] + 6.0f * epsilon;

                    neighbours.clear();
                    constrainedEdgeCentersKdTree.find_nearests_ball(constrainedEdgeCenters[i], searchDistance, neighbours);
                    int neighboursCount = neighbours.size();

                    for (int j = 0; j < neighboursCount; j++)
                    {
                        int neighbour = neighbours[j];
                        if (neighbour != i && !affectedSegments[neighbour])
                        {
                            int ip = constraintEdges[i].p;
                            int iq = constraintEdges[i].q;
                            int neighbourp = constraintEdges[neighbour].p;
                            int neighbourq = constraintEdges[neighbour].q;

                            Float2 ipPoint = newPoints[ip];
                            Float2 iqPoint = newPoints[iq];
                            Float2 neighbourpPoint = newPoints[neighbourp];
                            Float2 neighbourqPoint = newPoints[neighbourq];

                            if (VectorUtils::AreLineSegmentsCollinearAndOverlapping(ipPoint, iqPoint, neighbourpPoint, neighbourqPoint, epsilon))
                            {
                                vector<int> selectedPointIndices;
                                vector<Float2> selectedPoints;
                                selectedPointIndices.resize(4);
                                selectedPoints.resize(4);

                                selectedPointIndices[0] = ip;
                                selectedPointIndices[1] = iq;
                                selectedPointIndices[2] = neighbourp;
                                selectedPointIndices[3] = neighbourq;

                                selectedPoints[0] = ipPoint;
                                selectedPoints[1] = iqPoint;
                                selectedPoints[2] = neighbourpPoint;
                                selectedPoints[3] = neighbourqPoint;

                                int masterStartPoint = 0;
                                float masterEndStartDistanceSqr = 0.0f;

                                for (int k = 1; k < 4; k++)
                                {
                                    float distSqr = (selectedPoints[0] - selectedPoints[k]).length_squared();
                                    if (distSqr > masterEndStartDistanceSqr)
                                    {
                                        masterEndStartDistanceSqr = distSqr;
                                        masterStartPoint = k;
                                    }
                                }

                                vector<float> distanceSqrFromMasterPoint;
                                vector<int> sortedIndicesFromMasterPoint;
                                distanceSqrFromMasterPoint.resize(4);
                                sortedIndicesFromMasterPoint.resize(4);

                                for (int k = 0; k < 4; k++)
                                {
                                    distanceSqrFromMasterPoint[k] = (selectedPoints[masterStartPoint] - selectedPoints[k]).length_squared();
                                    sortedIndicesFromMasterPoint[k] = k;
                                }

                                HeapSort::Sort(sortedIndicesFromMasterPoint, distanceSqrFromMasterPoint);

                                bool shouldSplit = true;

                                for (int k = 1; k < 4; k++)
                                {
                                    int kSortedPrevious = sortedIndicesFromMasterPoint[k - 1];
                                    int kSortedCurrent = sortedIndicesFromMasterPoint[k];

                                    int selectedPointIndexPrevious = selectedPointIndices[kSortedPrevious];
                                    int selectedPointIndexCurrent = selectedPointIndices[kSortedCurrent];

                                    if (selectedPointIndexPrevious == selectedPointIndexCurrent)
                                    {
                                        shouldSplit = false;
                                    }
                                    // if (shouldSplit && IsSegmentAdded(selectedPointIndexPrevious, selectedPointIndexCurrent, constraintEdges))
                                    if (shouldSplit && CollectionsUtils::contains(edgeConnections[selectedPointIndexPrevious], selectedPointIndexCurrent))
                                    {
                                        shouldSplit = false;
                                    }
                                }

                                if (shouldSplit)
                                {
                                    for (int k = 1; k < 4; k++)
                                    {
                                        int kSortedPrevious = sortedIndicesFromMasterPoint[k - 1];
                                        int kSortedCurrent = sortedIndicesFromMasterPoint[k];

                                        int selectedPointIndexPrevious = selectedPointIndices[kSortedPrevious];
                                        int selectedPointIndexCurrent = selectedPointIndices[kSortedCurrent];

                                        constraintEdges.push_back(ConstraintEdge{
                                            .p = selectedPointIndexPrevious,
                                            .q = selectedPointIndexCurrent});

                                        edgeConnections[selectedPointIndexPrevious].push_back(selectedPointIndexCurrent);
                                        edgeConnections[selectedPointIndexCurrent].push_back(selectedPointIndexPrevious);

                                        affectedSegments.push_back(false);

                                        affectedSegments[i] = true;
                                        affectedSegments[neighbour] = true;
                                        anyEdgesAdded = true;
                                    }
                                }
                            }
                        }
                    }
                }
            }

            if (anyEdgesAdded)
            {
                int iNew = 0;
                int updated_constraint_edges_count = constraintEdges.size();
                for (int i = 0; i < updated_constraint_edges_count; i++)
                {
                    if (!affectedSegments[i])
                    {
                        constraintEdges[iNew] = constraintEdges[i];
                        iNew++;
                    }
                }

                constraintEdges.resize(iNew);
            }
        }

        DuplicateLineSegmentsTest(constraintEdges);
        int duplicateCount = DuplicateUtils::FindDuplicatesCountKdTree(newPoints, epsilon);
        if (duplicateCount > 0)
        {
            Debug::log("duplicateCount: " + to_string(duplicateCount));
        }
    }

    void NavMesh::DuplicateLineSegmentsTest(vector<ConstraintEdge> &constraintEdges)
    {
        int constraint_edges_count = constraintEdges.size();
        for (int i = 0; i < constraint_edges_count; i++)
        {
            int p = constraintEdges[i].p;
            int q = constraintEdges[i].q;
            for (int j = 0; j < constraint_edges_count; j++)
            {
                if (i != j)
                {
                    if ((p == constraintEdges[j].p && q == constraintEdges[j].q) || (p == constraintEdges[j].q && q == constraintEdges[j].p))
                    {
                        Debug::log("DuplicateLineSegmentsTest: " + to_string(i) + " " + to_string(j));
                    }
                }
            }
        }
    }

    // bool NavMesh::IsSegmentAdded(int p, int q, vector<ConstraintEdge> &constraintEdges)
    // {
    //     for (int i = 0; i < constraintEdges.size(); i++)
    //     {
    //         if ((p == constraintEdges[i].p && q == constraintEdges[i].q) || (p == constraintEdges[i].q && q == constraintEdges[i].p))
    //         {
    //             return true;
    //         }
    //     }
    //     return false;
    // }

    void NavMesh::AddObstacle(vector<Obstacle> &obstacles, int obstacleIndex)
    {
        Obstacle obstacle = obstacles[obstacleIndex];
        vector<Float2> obstacleCorners = obstacle.obstacleCorners;

        obstacle.pointsIndexStart = allPoints.size();
        obstacle.pointsCount = 0;

        int obstacle_corners_count = obstacleCorners.size();
        for (int i = 0; i < obstacle_corners_count; i++)
        {
            allPoints.push_back(obstacleCorners[i]);
            obstacleWalkabilityIndices.push_back(obstacleIndex);
            isObstacleCornerIntersectingWithWorldBounds.push_back(obstacle.isCornerIntersectingWithWorldBounds[i]);
            obstacle.pointsCount++;

            int nextCornerIndex = i + 1;
            if (nextCornerIndex >= obstacle_corners_count)
            {
                nextCornerIndex = 0;
            }

            int nSplits = obstacle.nSplits[i];

            for (int j = 0; j < nSplits; j++)
            {
                float p1 = 1.0f * (j + 1) / (nSplits + 1);
                float p2 = 1.0f - p1;

                allPoints.push_back(obstacleCorners[i] * p2 + obstacleCorners[nextCornerIndex] * p1);
                obstacleWalkabilityIndices.push_back(obstacleIndex);
                isObstacleCornerIntersectingWithWorldBounds.push_back(
                    obstacle.isCornerIntersectingWithWorldBounds[i] &&
                    obstacle.isCornerIntersectingWithWorldBounds[nextCornerIndex]);

                obstacle.pointsCount++;
            }
        }

        obstacles[obstacleIndex] = obstacle;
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

    int NavMesh::FindTriangleForPoint(Float2 point)
    {
        return allTriangulationGridSearch.FindTriangleForPoint(point, delaunator, allPoints);
    }

    int NavMesh::FindWalkableTriangleForPoint(Float2 point)
    {
        return allTriangulationGridSearch.FindWalkableTriangleForPoint(point, delaunator, allPoints, trianglesWalkability);
    }

    int NavMesh::FindUnwalkableTriangleForPoint(Float2 point)
    {
        return allTriangulationGridSearch.FindUnwalkableTriangleForPoint(point, delaunator, allPoints, trianglesWalkability);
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
            nearestWalkablePositionResult.position += randomInsideUnitCircle * epsilon * 0.5f;
        }

        if (wasAdjusted)
        {
            nearestWalkablePositionResult.wasMoved = true;
        }

        return nearestWalkablePositionResult;
    }

    bool NavMesh::IsPointStrictlyInsideTriangle(Float2 p, int triangle)
    {
        int e0 = 3 * triangle;
        Float2 p0 = allPoints[delaunator.triangles[e0]];
        Float2 p1 = allPoints[delaunator.triangles[e0 + 1]];
        Float2 p2 = allPoints[delaunator.triangles[e0 + 2]];

        float d0 = (p1.x - p0.x) * (p.y - p0.y) - (p1.y - p0.y) * (p.x - p0.x);
        float d1 = (p2.x - p1.x) * (p.y - p1.y) - (p2.y - p1.y) * (p.x - p1.x);
        float d2 = (p0.x - p2.x) * (p.y - p2.y) - (p0.y - p2.y) * (p.x - p2.x);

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
                if (edge_base + 2 < halfedges_count)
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
            int unwalkableTriangleIndex = allToUnwalkableTriangleIndices[triangle];
            if (unwalkableTriangleIndex != -1)
            {
                int obstacleIndex = unwalkableTrianglesObstacleIndices[unwalkableTriangleIndex];

                int nearestHullEdge = -1;
                float nearestHullEdgeDistanceSqr = MathUtils::FLOAT_MAX_VALUE;
                Float2 nearestHullEdgePoint = position;

                if (obstacleIndex >= 0)
                {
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
                            int edgeIndex = obstacleHullEdgesByObstacles[nextObstacleIndex][j];

                            if (edgesWalkability[allEdges[edgeIndex].index])
                            {
                                int p = allEdges[edgeIndex].p;
                                int q = allEdges[edgeIndex].q;

                                Float2 nearestEdgePoint = VectorUtils::FindNearestPointOnLineSegment(allPoints[p], allPoints[q], position);
                                float sqrDistance = (nearestEdgePoint - position).length_squared();

                                if (sqrDistance < nearestHullEdgeDistanceSqr)
                                {
                                    nearestHullEdge = edgeIndex;
                                    nearestHullEdgeDistanceSqr = sqrDistance;
                                    nearestHullEdgePoint = nearestEdgePoint;
                                }
                            }
                        }
                    }
                }

                if (nearestHullEdge != -1)
                {
                    Float2 relativeDirection = nearestHullEdgePoint - position;
                    if (relativeDirection.length_squared() > 0.0f)
                    {
                        nearestHullEdgePoint += relativeDirection.normalized() * epsilon;
                    }
                    else
                    {
                        Float2 centroid = allTriangleCentroids[triangle];
                        Float2 centroidDirection = (nearestHullEdgePoint - centroid).normalized();

                        int p = allEdges[nearestHullEdge].p;
                        int q = allEdges[nearestHullEdge].q;

                        Float2 diff_p_q = allPoints[p] - allPoints[q];

                        Float2 direction = VectorUtils::PerpendicularCounterClockwise(diff_p_q).normalized();
                        if (direction.dot(centroidDirection) < 0.0f)
                        {
                            direction = -direction;
                        }

                        nearestHullEdgePoint += direction * epsilon;
                    }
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

        int edges_around_point_count = edgesAroundPointsMap[lowestHCostNode].size();
        for (int i = 0; i < edges_around_point_count; i++)
        {
            int edgeIndex = edgesAroundPointsMap[lowestHCostNode][i];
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
        Float2 segment = b - a;
        float segmentLengthSqr = segment.length_squared();
        if (segmentLengthSqr <= 1e-8f)
        {
            return FindWalkableTriangleForPoint(a) != -1;
        }

        float segmentLength = MathUtils::sqrt(segmentLengthSqr);
        float inset = MathUtils::min(0.001f, 0.25f * segmentLength);
        Float2 direction = segment * (inset / segmentLength);
        Float2 a1 = a + direction;
        Float2 b1 = b - direction;

        int triangleToVisit = FindTriangleForPoint(a1);
        int targetTriangle = FindTriangleForPoint(b1);

        if (triangleToVisit == -1 || targetTriangle == -1)
        {
            return false;
        }

        if (trianglesWalkability[triangleToVisit] != -1 || trianglesWalkability[targetTriangle] != -1)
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
