#ifndef RTS_NAV_MESH_HPP
#define RTS_NAV_MESH_HPP

#include "rts/math/float2.hpp"
#include "rts/math/random.hpp"
#include <vector>
#include "rts/navigation/delaunator/delaunator.hpp"
#include "rts/navigation/constrainautor/constrainautor.hpp"
#include "aabb.hpp"
#include "obstacle.hpp"
#include "get_nearest_walkable_position_result.hpp"
#include "triangulation_grid_search.hpp"
#include "nav_mesh_builder_mode.hpp"
#include "nav_mesh_builders/fixed_point_grid_nav_mesh_builder.hpp"

using namespace std;

namespace rts
{
    struct NavMesh
    {
        Delaunator delaunator;
        Constrainautor constrainautor;

        vector<Float2> allPoints;
        vector<DelaunatorTriangle> allTriangles;
        vector<Aabb> allTriangleBounds;
        vector<Float2> allTriangleCentroids;
        vector<DelaunatorEdge> allEdges;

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

        vector<vector<int>> edgesAroundPointsMap;

        vector<int> unwalkableTriangles;
        vector<int> unwalkableTrianglesObstacleIndices;
        vector<int> walkableTriangles;

        vector<int> trianglesWalkability;
        vector<int> allToUnwalkableTriangleIndices;
        vector<vector<int>> obstacleIntersections;
        vector<int> obstacleWalkabilityIndices;
        vector<bool> isObstacleCornerIntersectingWithWorldBounds;
        vector<int> obstacleHullEdges;
        vector<vector<int>> obstacleHullEdgesByObstacles;
        vector<int> obstacleHullEdgeObstacleIndices;
        vector<int> hullEdgeTriangulationEdgeToObstacleIndices;
        vector<bool> edgesWalkability;
        vector<int> reusable_obstacle_indices_to_consider;
        vector<int> reusable_currently_visited_triangles;
        float smallestHullEdgeSize;
        Aabb worldBounds;
        int totalNumberOfWorldBoundCorners;
        int build_version;
        int builder_mode;
        int unwalkable_components_count;
        vector<int> triangle_walkable_region_ids;
        vector<ConstraintEdge> last_constraint_edges;
        FixedPointGridNavMeshBuilder fixed_point_builder;
        Random random;
        TriangulationGridSearch allTriangulationGridSearch;
        vector<bool> visitedTriangles;

        NavMesh();
        void Create(vector<Obstacle> &obstacles, float worldSize, const string &reason);
        void Create(vector<Obstacle> &obstacles, Aabb &bounds, const string &reason);
        vector<Float2> GetSubdividedWorldBoundEdges(vector<Obstacle> &obstacles);
        void SubdivideAndBuildConstrainedTriangulation(vector<Obstacle> &obstacles, const string &reason);
        void FindWalkableTriangles(vector<Obstacle> &obstacles);
        void MarkObstacleTrianglesInGrid(
            vector<Float2> &obstacle_corners,
            int mark_value,
            bool check_unmarked_only);
        void FindWalkableEdges(vector<Obstacle> &obstacles);
        void CalculateSizeOfSmallestHullEdge();
        void CalculateTriangleBounds();
        void CalculateTriangleCentroidsArrayOnly();
        void CalculateTriangleCentroids();
        void CreateTriangulationSearch();
        void CalculateEdgesAroundPointsMap();
        void CalculateHullEdgeTriangulationEdgeToObstacleIndices();
        void CreateVisitedTriangles();
        vector<Float2> GetDefaultWorldBounds();
        void AddObstacles(vector<Obstacle> &obstacles);
        void AddObstaclesWithConstraints(
            vector<Obstacle> &obstacles,
            vector<ConstraintEdge> &constraintEdges,
            vector<Float2> &newPoints,
            vector<int> &newObstacleWalkablityIndices,
            vector<vector<int>> &newObstacleIntersections,
            vector<bool> &newIsObstacleCornerIntersectingWithWorldBounds);
        void SplitCollinearConstrainedEdges(
            vector<ConstraintEdge> &constraintEdges,
            vector<Float2> &newPoints, float epsilon);
        void DuplicateLineSegmentsTest(vector<ConstraintEdge> &constraintEdges);
        // bool IsSegmentAdded(int p, int q, vector<ConstraintEdge> &constraintEdges);
        void AddObstacle(vector<Obstacle> &obstacles,
                         int obstacleIndex);
        void ResolveObstacleHullEdges(vector<Obstacle> &obstacles);
        void ResolveObstacleHullEdgesForComponentCount(int components_count);
        int FindTriangleForPoint(Float2 point);
        int FindWalkableTriangleForPoint(Float2 point);
        int FindUnwalkableTriangleForPoint(Float2 point);
        GetNearestWalkablePositionResult TryMoveToWalkableArea(Float2 position);
        bool IsPointStrictlyInsideTriangle(Float2 p, int triangle);
        GetNearestWalkablePositionResult TryMoveToWalkableAreaCached(Float2 p_position, int &cached_triangle);
        GetNearestWalkablePositionResult GetNearestWalkablePosition(Float2 position, float epsilon);
        Float2 FindNearestObstacleHullEdgePointToTarget(int lowestHCostNode, Float2 lowestHCostNodePosition, Float2 target);
        bool CanPointsBeReachedInStraightLine(Float2 a, Float2 b);
    };
}

#endif
