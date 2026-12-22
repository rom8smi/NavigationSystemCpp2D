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
#include "nav_mesh_builders/legacy_nav_mesh_builder.hpp"
#include "nav_mesh_builders/fixed_point_grid_nav_mesh_builder.hpp"
#include "nav_mesh_builders/tiled_fixed_point_nav_mesh_builder.hpp"

using namespace std;

namespace rts
{
    struct NavMesh
    {
        Delaunator delaunator;
        Constrainautor constrainautor;

        vector<Float2> allPoints;
        vector<DelaunatorTriangle> allTriangles;
        vector<Float2> allTriangleCentroids;
        vector<DelaunatorEdge> allEdges;
        vector<float> triangle_coords;
        vector<int> triangle_walkable_neighbors;

        vector<int> edges_around_points_starts;
        vector<int> edges_around_points_counts;
        vector<int> edges_around_points_entries;
        vector<int> edges_around_points_write_offsets;

        vector<int> unwalkableTriangles;
        vector<int> unwalkableTrianglesObstacleIndices;
        vector<int> walkableTriangles;

        vector<int> trianglesWalkability;
        vector<int> allToUnwalkableTriangleIndices;
        vector<vector<int>> obstacleIntersections;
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
        int builder_mode;
        int unwalkable_components_count;
        int built_obstacles_count;
        int static_obstacles_count;
        vector<int> triangle_walkable_region_ids;
        vector<ConstraintEdge> last_constraint_edges;
        LegacyNavMeshBuilder legacy_builder;
        FixedPointGridNavMeshBuilder fixed_point_builder;
        TiledFixedPointNavMeshBuilder tiled_fixed_point_builder;
        Random random;
        TriangulationGridSearch allTriangulationGridSearch;
        vector<bool> visitedTriangles;
        bool use_halfedge_hull_storage;
        bool legacy_derived_arrays_dirty;
        bool last_update_was_incremental;
        bool last_build_changed;
        bool pathfinding_needs_sync;
        bool pathfinding_can_incremental_sync;
        bool flow_field_needs_sync;
        bool flow_field_can_incremental_sync;
        bool hierarchical_groups_needs_sync;
        bool agents_mover_triangle_cache_dirty;
        vector<int> hull_halfedge_pos_in_component;
        vector<int> hull_he_p;
        vector<int> hull_he_q;
        vector<vector<int>> vertex_hull_halfedges;

        NavMesh();
        void InvalidateStaticObstacleCache();
        void ShiftOrigin(Float2 delta, const vector<Obstacle> &shifted_obstacles);
        void MarkFullBuildCompleted(bool reset_agent_triangle_cache);
        void MarkIncrementalUpdateCompleted();
        void SetStaticObstaclesCount(int count);
        void ConfigureStreamingTileGrid(
            float tile_size,
            int tile_cols_count,
            int tile_rows_count,
            Float2 world_center);
        void DisableStreamingTileGrid();
        bool UpdateStreamingWorldBounds(Float2 world_center, Aabb &out_bounds);
        void InjectPrefetchedTiles(vector<NavMeshTile> &in_tiles, double in_scale);
        void Create(vector<Obstacle> &obstacles, float worldSize, const string &reason);
        void Create(vector<Obstacle> &obstacles, Aabb &bounds, const string &reason);
        void UpdateWalkabilityOnly(vector<Obstacle> &obstacles, const string &reason);
        void FindWalkableTriangles(vector<Obstacle> &obstacles);
        void CalculateSizeOfSmallestHullEdge();
        void CalculateTriangleCoords();
        void FinalizeTiledBuild();
        void FinalizeNonTiledBuild(
            vector<Obstacle> &obstacles,
            bool build_search_and_visited,
            bool reset_agent_triangle_cache,
            bool clear_obstacle_intersections);
        void CalculateTriangleCentroidsArrayOnly();
        void CreateTriangulationSearch();
        void CalculateEdgesAroundPointsMap();
        void CalculateHullEdgeTriangulationEdgeToObstacleIndices();
        void CreateVisitedTriangles();
        void ResolveObstacleHullEdges(vector<Obstacle> &obstacles);
        void ResolveObstacleHullEdgesForComponentCount(int components_count);
        void EnsureHullStorageCapacity(int he_count, int points_count, int components_count);
        void AddHullHalfedge(int e, int comp_id);
        void RemoveHullHalfedge(int e);
        void RebuildHalfedgeHullStorageFull();
        void ApplyIncrementalTiledPostProcess();
        void EnsureLegacyDerivedArrays();
        int GetActivePointsCount() const;
        int GetActiveTrianglesCount() const;
        int GetActiveWalkableTrianglesCount() const;
        int GetActiveEdgesCount() const;
        int FindTriangleForPoint(Float2 point);
        int FindWalkableTriangleForPoint(Float2 point);
        int FindUnwalkableTriangleForPoint(Float2 point);
        bool IsPointInsidePaddedWorldBounds(Float2 point, float margin);
        bool IsPointVerifiedWalkable(Float2 point, int hint_walkable_triangle, float bounds_margin);
        bool IsDestinationUnreachableOrUnwalkable(const Float2 &position, const Float2 &destination);
        Float2 GetTriangleCentroid(int triangle);
        GetNearestWalkablePositionResult TryMoveToWalkableArea(Float2 position);
        bool IsPointStrictlyInsideTriangle(Float2 p, int triangle);
        GetNearestWalkablePositionResult TryMoveToWalkableAreaCached(Float2 p_position, int &cached_triangle);
        GetNearestWalkablePositionResult GetNearestWalkablePosition(Float2 position, float epsilon);
        Float2 FindNearestObstacleHullEdgePointToTarget(int lowestHCostNode, Float2 lowestHCostNodePosition, Float2 target);
        bool CanPointsBeReachedInStraightLine(Float2 a, Float2 b);
        bool CanPointsBeReachedInStraightLine(Float2 a, Float2 b, int start_triangle_hint, int target_triangle_hint);
    };
}

#endif
