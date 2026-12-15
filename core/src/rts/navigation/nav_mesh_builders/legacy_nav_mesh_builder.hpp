#ifndef RTS_LEGACY_NAV_MESH_BUILDER_HPP
#define RTS_LEGACY_NAV_MESH_BUILDER_HPP

#include "rts/math/float2.hpp"
#include "../aabb.hpp"
#include "../obstacle.hpp"
#include "../delaunator/delaunator.hpp"
#include "../constrainautor/constrainautor.hpp"
#include <vector>

using namespace std;

namespace rts
{
    struct LegacyNavMeshBuilder
    {
        int centroid_grid_resolution;
        float centroid_grid_minimum_x;
        float centroid_grid_maximum_x;
        float centroid_grid_minimum_y;
        float centroid_grid_maximum_y;
        float centroid_grid_inverse_cell_x;
        float centroid_grid_inverse_cell_y;
        vector<int> centroid_grid_cell_starts;
        vector<int> centroid_grid_cell_counts;
        vector<int> centroid_grid_write_offsets;
        vector<int> centroid_grid_triangles;
        vector<int> centroid_grid_triangle_cells;

        vector<Float2> segment_starts;
        vector<Float2> segment_ends;
        vector<float> segment_minimum_x;
        vector<float> segment_maximum_x;
        vector<float> segment_minimum_y;
        vector<float> segment_maximum_y;
        vector<int> segment_obstacle_indices;
        vector<int> segment_cell_minimum_x;
        vector<int> segment_cell_maximum_x;
        vector<int> segment_cell_minimum_y;
        vector<int> segment_cell_maximum_y;
        vector<int> obstacle_corner_offsets;

        vector<int> segment_grid_cell_starts;
        vector<int> segment_grid_cell_counts;
        vector<int> segment_grid_write_offsets;
        vector<int> segment_grid_entries;
        vector<int> segment_grid_temporary_cells;
        vector<int> segment_grid_temporary_segments;
        vector<int> segment_visited_stamps;
        vector<int> segment_candidates;

        vector<int> corner_intersection_heads;
        vector<int> corner_intersection_counts;
        vector<Float2> intersection_points_pool;
        vector<int> intersection_partner_records;
        vector<int> intersection_new_point_indices;
        vector<int> intersection_next_records;

        vector<int> constraint_segments_begin;
        vector<int> constraint_segments_end;
        vector<int> corner_intersection_records;
        vector<int> sorted_intersection_indices;
        vector<float> square_distances_from_initial_point;

        vector<int> polygon_row_edge_counts;
        vector<int> polygon_row_edge_starts;
        vector<int> polygon_row_edge_write_offsets;
        vector<float> polygon_row_minimum_x;
        vector<float> polygon_row_maximum_x;
        vector<int> polygon_row_temporary_rows;
        vector<int> polygon_row_temporary_edges;
        vector<int> polygon_row_edges;
        vector<float> polygon_edge_x0;
        vector<float> polygon_edge_y0;
        vector<float> polygon_edge_x1;
        vector<float> polygon_edge_y1;

        vector<int> obstacleWalkabilityIndices;
        vector<bool> isObstacleCornerIntersectingWithWorldBounds;

        LegacyNavMeshBuilder();

        vector<Float2> GetDefaultWorldBounds(Aabb &world_bounds);
        vector<Float2> GetSubdividedWorldBoundEdges(vector<Obstacle> &obstacles, Aabb &world_bounds);
        void BuildArrangement(
            vector<Obstacle> &obstacles,
            Aabb &world_bounds,
            vector<Float2> &out_points,
            vector<ConstraintEdge> &out_constraint_edges,
            vector<vector<int>> &out_obstacle_intersections,
            int &out_world_bound_corners_count);
        void AddObstaclesWithConstraints(
            vector<Obstacle> &obstacles,
            vector<ConstraintEdge> &constraintEdges,
            vector<Float2> &newPoints,
            vector<int> &newObstacleWalkablityIndices,
            vector<vector<int>> &newObstacleIntersections,
            vector<bool> &newIsObstacleCornerIntersectingWithWorldBounds);
        void SplitCollinearConstrainedEdges(
            vector<ConstraintEdge> &constraintEdges,
            vector<Float2> &newPoints,
            float epsilon);
        void DuplicateLineSegmentsTest(vector<ConstraintEdge> &constraintEdges);
        void AddObstacles(vector<Obstacle> &obstacles, vector<Float2> &out_points);
        void AddObstacle(vector<Obstacle> &obstacles, int obstacleIndex, vector<Float2> &out_points);
        void CalculateTriangleCentroids(
            Delaunator &delaunator,
            vector<Float2> &all_points,
            vector<DelaunatorTriangle> &all_triangles,
            vector<Float2> &out_all_triangle_centroids);
        void MarkObstacleTrianglesInGrid(
            vector<Float2> &obstacle_corners,
            int mark_value,
            bool check_unmarked_only,
            vector<Float2> &all_triangle_centroids,
            vector<int> &triangles_walkability);
        void FindWalkableEdges(
            vector<Obstacle> &obstacles,
            Aabb &world_bounds,
            Delaunator &delaunator,
            vector<Float2> &all_points,
            vector<DelaunatorTriangle> &all_triangles,
            vector<DelaunatorEdge> &all_edges,
            vector<Float2> &all_triangle_centroids,
            int total_number_of_world_bound_corners,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability);
    };
}

#endif
