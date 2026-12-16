#include "legacy_nav_mesh_builder.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/vector_utils.hpp"
#include "rts/math/heap_sort.hpp"
#include "rts/debug/debug.hpp"
#include "rts/math/duplicate_utils.hpp"
#include "rts/math/collections_utils.hpp"
#include "rts/math/kd_tree.hpp"

namespace rts
{
    LegacyNavMeshBuilder::LegacyNavMeshBuilder()
    {
        centroid_grid_resolution = 0;
        centroid_grid_minimum_x = 0.0f;
        centroid_grid_maximum_x = 0.0f;
        centroid_grid_minimum_y = 0.0f;
        centroid_grid_maximum_y = 0.0f;
        centroid_grid_inverse_cell_x = 1.0f;
        centroid_grid_inverse_cell_y = 1.0f;
    }

    vector<Float2> LegacyNavMeshBuilder::GetDefaultWorldBounds(Aabb &world_bounds)
    {
        vector<Float2> points;
        points.push_back(Float2(world_bounds.minX, world_bounds.minY));
        points.push_back(Float2(world_bounds.maxX, world_bounds.minY));
        points.push_back(Float2(world_bounds.maxX, world_bounds.maxY));
        points.push_back(Float2(world_bounds.minX, world_bounds.maxY));

        return points;
    }

    vector<Float2> LegacyNavMeshBuilder::GetSubdividedWorldBoundEdges(vector<Obstacle> &obstacles, Aabb &world_bounds)
    {
        vector<Float2> worldBoundCorners = GetDefaultWorldBounds(world_bounds);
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
                    if (world_bounds.IsInside(obstacle_corner))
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

    void LegacyNavMeshBuilder::BuildArrangement(
        vector<Obstacle> &obstacles,
        Aabb &world_bounds,
        vector<Float2> &out_points,
        vector<ConstraintEdge> &out_constraint_edges,
        vector<vector<int>> &out_obstacle_intersections,
        int &out_world_bound_corners_count)
    {
        vector<Float2> worldBoundCorners = GetSubdividedWorldBoundEdges(obstacles, world_bounds);
        out_world_bound_corners_count = worldBoundCorners.size();

        out_points.clear();
        obstacleWalkabilityIndices.clear();
        isObstacleCornerIntersectingWithWorldBounds.clear();

        for (int i = 0; i < out_world_bound_corners_count; i++)
        {
            out_points.push_back(worldBoundCorners[i]);
            obstacleWalkabilityIndices.push_back(-1);
            isObstacleCornerIntersectingWithWorldBounds.push_back(false);
        }

        out_constraint_edges.clear();
        if (obstacles.size() > 0)
        {
            AddObstaclesWithConstraints(
                obstacles,
                out_constraint_edges,
                out_points,
                obstacleWalkabilityIndices,
                out_obstacle_intersections,
                isObstacleCornerIntersectingWithWorldBounds);
        }
        else
        {
            out_obstacle_intersections.clear();
        }
    }

    void LegacyNavMeshBuilder::CalculateTriangleCentroids(
        Delaunator &delaunator,
        vector<Float2> &all_points,
        vector<DelaunatorTriangle> &all_triangles,
        vector<Float2> &out_all_triangle_centroids)
    {
        int all_triangles_count = all_triangles.size();
        out_all_triangle_centroids.resize(all_triangles_count);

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
            Float2 p1 = all_points[delaunator.triangles[e0]];
            Float2 p2 = all_points[delaunator.triangles[e0 + 1]];
            Float2 p3 = all_points[delaunator.triangles[e0 + 2]];

            Float2 centroid = (p1 + p2 + p3) * one_third;
            out_all_triangle_centroids[i] = centroid;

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
            Float2 centroid = out_all_triangle_centroids[i];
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

    void LegacyNavMeshBuilder::MarkObstacleTrianglesInGrid(
        vector<Float2> &obstacle_corners,
        int mark_value,
        bool check_unmarked_only,
        vector<Float2> &all_triangle_centroids,
        vector<int> &triangles_walkability)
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
                                               ? (triangles_walkability[triangle_index] == -1)
                                               : (triangles_walkability[triangle_index] != -1);

                        if (should_test &&
                            VectorUtils::IsPointInPolygonWithAabb(
                                all_triangle_centroids[triangle_index],
                                obstacle_corners,
                                obstacle_minimum_x,
                                obstacle_maximum_x,
                                obstacle_minimum_y,
                                obstacle_maximum_y))
                        {
                            triangles_walkability[triangle_index] = mark_value;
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
                                               ? (triangles_walkability[triangle_index] == -1)
                                               : (triangles_walkability[triangle_index] != -1);

                        if (should_test)
                        {
                            float px = all_triangle_centroids[triangle_index].x;
                            float py = all_triangle_centroids[triangle_index].y;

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
                                    triangles_walkability[triangle_index] = mark_value;
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    void LegacyNavMeshBuilder::FindWalkableEdges(
        vector<Obstacle> &obstacles,
        Aabb &world_bounds,
        Delaunator &delaunator,
        vector<Float2> &all_points,
        vector<DelaunatorTriangle> &all_triangles,
        vector<DelaunatorEdge> &all_edges,
        vector<Float2> &all_triangle_centroids,
        int total_number_of_world_bound_corners,
        vector<int> &out_triangles_walkability,
        vector<bool> &out_edges_walkability)
    {
        out_edges_walkability.resize(delaunator.trianglesLen);

        int edges_walkability_count = out_edges_walkability.size();
        for (int i = 0; i < edges_walkability_count; i++)
        {
            out_edges_walkability[i] = true;
        }

        int all_triangles_count = all_triangles.size();
        out_triangles_walkability.resize(all_triangles_count);

        for (int i = 0; i < all_triangles_count; i++)
        {
            out_triangles_walkability[i] = -1;
        }

        int obstacles_count = obstacles.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            if (obstacles[i].is_walkability_enabled)
            {
                MarkObstacleTrianglesInGrid(
                    obstacles[i].obstacleCorners,
                    i,
                    true,
                    all_triangle_centroids,
                    out_triangles_walkability);
            }
        }

        for (int i = 0; i < obstacles_count; i++)
        {
            if (obstacles[i].is_walkability_enabled && obstacles[i].isWalkable)
            {
                MarkObstacleTrianglesInGrid(
                    obstacles[i].obstacleCorners,
                    -1,
                    false,
                    all_triangle_centroids,
                    out_triangles_walkability);
            }
        }

        for (int i = 0; i < all_triangles_count; i++)
        {
            if (!world_bounds.IsInside(all_triangle_centroids[i]))
            {
                out_triangles_walkability[i] = -2;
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
                    if ((out_triangles_walkability[i] != -1 && out_triangles_walkability[nextTriangle] != -1))
                    {
                        out_edges_walkability[e] = false;
                        out_edges_walkability[opposite] = false;
                    }
                }
            }
        }

        int all_edges_count = all_edges.size();
        int intersection_flags_count = isObstacleCornerIntersectingWithWorldBounds.size();
        for (int i = 0; i < all_edges_count; i++)
        {
            int p = all_edges[i].p;
            int q = all_edges[i].q;

            Float2 midPoint = (all_points[p] + all_points[q]) * 0.5f;

            if (!world_bounds.IsInside(midPoint) &&
                p < intersection_flags_count &&
                q < intersection_flags_count)
            {
                if (isObstacleCornerIntersectingWithWorldBounds[p] && isObstacleCornerIntersectingWithWorldBounds[q])
                {
                    int e = all_edges[i].index;
                    out_edges_walkability[e] = false;
                }
                else if (
                    (isObstacleCornerIntersectingWithWorldBounds[p] && q < total_number_of_world_bound_corners) ||
                    (isObstacleCornerIntersectingWithWorldBounds[q] && p < total_number_of_world_bound_corners))
                {
                    int e = all_edges[i].index;
                    out_edges_walkability[e] = false;
                }
            }
        }
    }

    void LegacyNavMeshBuilder::AddObstacles(vector<Obstacle> &obstacles, vector<Float2> &out_points)
    {
        int obstacles_count = obstacles.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            AddObstacle(obstacles, i, out_points);
        }
    }

    void LegacyNavMeshBuilder::AddObstaclesWithConstraints(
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
                            newIsObstacleCornerIntersectingWithWorldBounds.push_back(
                                obstacles[i].isCornerIntersectingWithWorldBounds[j] &&
                                obstacles[i].isCornerIntersectingWithWorldBounds[jNext]);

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
    }

    void LegacyNavMeshBuilder::SplitCollinearConstrainedEdges(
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

    void LegacyNavMeshBuilder::DuplicateLineSegmentsTest(vector<ConstraintEdge> &constraintEdges)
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

    void LegacyNavMeshBuilder::AddObstacle(vector<Obstacle> &obstacles, int obstacleIndex, vector<Float2> &out_points)
    {
        Obstacle obstacle = obstacles[obstacleIndex];
        vector<Float2> obstacleCorners = obstacle.obstacleCorners;

        obstacle.pointsIndexStart = out_points.size();
        obstacle.pointsCount = 0;

        int obstacle_corners_count = obstacleCorners.size();
        for (int i = 0; i < obstacle_corners_count; i++)
        {
            out_points.push_back(obstacleCorners[i]);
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

                out_points.push_back(obstacleCorners[i] * p2 + obstacleCorners[nextCornerIndex] * p1);
                obstacleWalkabilityIndices.push_back(obstacleIndex);
                isObstacleCornerIntersectingWithWorldBounds.push_back(
                    obstacle.isCornerIntersectingWithWorldBounds[i] &&
                    obstacle.isCornerIntersectingWithWorldBounds[nextCornerIndex]);

                obstacle.pointsCount++;
            }
        }

        obstacles[obstacleIndex] = obstacle;
    }
}
