#ifndef RTS_FIXED_POINT_GRID_NAV_MESH_BUILDER_HPP
#define RTS_FIXED_POINT_GRID_NAV_MESH_BUILDER_HPP

#include "rts/math/float2.hpp"
#include "../aabb.hpp"
#include "../obstacle.hpp"
#include "../delaunator/delaunator.hpp"
#include "../constrainautor/constrainautor.hpp"
#include <cstdint>
#include <vector>

using namespace std;

namespace rts
{
    struct FixedPointGridNavMeshBuilder
    {
        double origin_x;
        double origin_y;
        double coordinate_scale;
        double inverse_coordinate_scale;
        int64_t bounds_width_fixed;
        int64_t bounds_height_fixed;

        vector<double> clip_input_x;
        vector<double> clip_input_y;
        vector<double> clip_output_x;
        vector<double> clip_output_y;
        vector<int64_t> polygon_x;
        vector<int64_t> polygon_y;

        vector<int64_t> segment_ax;
        vector<int64_t> segment_ay;
        vector<int64_t> segment_bx;
        vector<int64_t> segment_by;
        vector<int> segment_unwalkable_delta;
        vector<int> segment_walkable_delta;
        vector<unsigned char> segment_is_world_bound;
        vector<unsigned char> segment_is_long;
        vector<unsigned char> segment_is_dirty;
        vector<int> segment_obstacle_id;
        vector<int> segment_dynamic_obstacle_index;
        vector<int> segment_dynamic_direction;
        vector<int> segment_chunk_id;
        vector<int64_t> segment_min_x;
        vector<int64_t> segment_max_x;
        vector<int64_t> segment_min_y;
        vector<int64_t> segment_max_y;

        vector<int> grid_bucket_starts;
        vector<int> grid_bucket_cursors;
        vector<int> grid_entry_cells;
        vector<int> grid_entry_segment;
        vector<int> grid_sorted_segment;
        vector<int> segment_cell_offsets;
        vector<int> segment_cell_counts;
        vector<int> segment_visited_stamps;
        vector<int> long_segments;
        vector<int> dirty_segments_list;
        vector<int> probe_cells;

        vector<int64_t> obs_poly_x;
        vector<int64_t> obs_poly_y;
        vector<int> obs_poly_starts;
        vector<int> obs_poly_counts;
        vector<int64_t> obs_min_x;
        vector<int64_t> obs_max_x;
        vector<int64_t> obs_min_y;
        vector<int64_t> obs_max_y;
        vector<unsigned char> obs_is_convex;
        vector<unsigned char> obs_is_self_simple;
        vector<unsigned char> obs_touches_bounds;
        vector<unsigned char> obs_is_isolated;

        vector<int> chunk_obs_id;
        vector<int64_t> chunk_min_x;
        vector<int64_t> chunk_max_x;
        vector<int64_t> chunk_min_y;
        vector<int64_t> chunk_max_y;
        vector<unsigned char> chunk_is_long;
        vector<int> chunk_cell_offsets;
        vector<int> chunk_cell_counts;
        vector<int> chunk_visited_stamps;
        vector<int> long_chunks;
        vector<int> obs_chunk_starts;
        vector<int> obs_chunk_counts;
        vector<int> chunk_overlap_a;
        vector<int> chunk_overlap_b;
        vector<int> chunk_seg_starts;
        vector<int> chunk_seg_ends;
        vector<int> chunk_edge_counts;
        vector<int> chunk_edge_starts;
        vector<int> chunk_sorted_edges;
        vector<unsigned char> chunk_has_dirty_edge;

        bool has_static_cache;
        int cached_static_obstacles_count;
        int cached_static_obstacles_version;
        Aabb cached_static_bounds;
        int64_t cached_static_min_dist_bottom;
        int64_t cached_static_min_dist_right;
        int64_t cached_static_min_dist_top;
        int64_t cached_static_min_dist_left;
        bool cached_static_touches_world_bounds;
        vector<int64_t> cached_static_poly_x;
        vector<int64_t> cached_static_poly_y;
        vector<int> cached_static_poly_starts;
        vector<int> cached_static_poly_counts;
        vector<int64_t> cached_static_min_x;
        vector<int64_t> cached_static_min_y;
        vector<int64_t> cached_static_max_x;
        vector<int64_t> cached_static_max_y;
        vector<unsigned char> cached_static_is_convex;
        vector<unsigned char> cached_static_is_self_simple;
        vector<unsigned char> cached_static_touches_bounds;
        vector<int64_t> cached_static_chunk_min_x;
        vector<int64_t> cached_static_chunk_min_y;
        vector<int64_t> cached_static_chunk_max_x;
        vector<int64_t> cached_static_chunk_max_y;
        vector<int> cached_static_chunk_starts;
        vector<int> cached_static_chunk_counts;

        vector<int> segment_split_heads;
        vector<int> segment_split_counts;
        vector<int64_t> split_point_x;
        vector<int64_t> split_point_y;
        vector<int> split_point_next;
        vector<int64_t> temporary_split_x;
        vector<int64_t> temporary_split_y;
        vector<int64_t> temporary_split_projection;
        vector<int> temporary_split_order;

        vector<int64_t> vertex_x;
        vector<int64_t> vertex_y;
        vector<int> vertex_hash_table;

        vector<int> canonical_edge_u;
        vector<int> canonical_edge_v;
        vector<int> canonical_edge_unwalkable_delta;
        vector<int> canonical_edge_walkable_delta;
        vector<int> canonical_edge_base_unwalkable_delta;
        vector<int> canonical_edge_base_walkable_delta;
        vector<unsigned char> canonical_edge_is_world_bound;
        vector<unsigned char> canonical_edge_is_dirty;
        vector<unsigned char> canonical_edge_is_dynamic_constraint;
        vector<int> canonical_edge_chunk_id;
        vector<int> edge_hash_table;

        vector<int> dynamic_edge_contrib_edge;
        vector<int> dynamic_edge_contrib_obstacle;
        vector<int> dynamic_edge_contrib_sign;
        vector<int> compacted_edge_map;
        vector<unsigned char> compacted_edge_swapped;

        vector<int> compacted_vertex_map;
        vector<int64_t> compacted_vertex_x;
        vector<int64_t> compacted_vertex_y;
        vector<unsigned char> vertex_on_obstacle;

        vector<int> triangle_unwalkable_winding;
        vector<int> triangle_walkable_winding;
        vector<int> bfs_queue;

        FixedPointGridNavMeshBuilder();

        static int64_t AbsInt64(int64_t value);
        static int64_t MinInt64(int64_t a, int64_t b);
        static int64_t MaxInt64(int64_t a, int64_t b);
        static int64_t ClampInt64(int64_t value, int64_t min_value, int64_t max_value);
        static int ClampInt(int value, int min_value, int max_value);
        static double ClampDouble(double value, double min_value, double max_value);
        static int64_t RoundDoubleToInt64(double value);
        static int64_t OrientCrossProduct(
            int64_t ax,
            int64_t ay,
            int64_t bx,
            int64_t by,
            int64_t cx,
            int64_t cy);
        static bool IsPolygonStrictlyConvex(
            const vector<int64_t> &xs,
            const vector<int64_t> &ys,
            int start,
            int count,
            int64_t area2,
            int64_t poly_width,
            int64_t poly_height);
        static bool SegmentsCanInteractSamePolygon(
            int64_t ax,
            int64_t ay,
            int64_t bx,
            int64_t by,
            int64_t cx,
            int64_t cy,
            int64_t dx,
            int64_t dy);
        static bool CheckPolygonSelfSimple(
            const vector<int64_t> &xs,
            const vector<int64_t> &ys,
            int start,
            int count,
            int64_t poly_min_x,
            int64_t poly_max_x,
            int64_t poly_min_y,
            int64_t poly_max_y);
        static int ComputeGridShift(
            int64_t target_cell_size,
            int64_t width_fixed,
            int64_t height_fixed,
            int max_total_cells);
        static uint64_t HashVertexKey(int64_t x, int64_t y);
        static uint64_t HashEdgeKey(int u, int v);
        static void ClipPolygonAgainstHalfplane(
            int plane_type,
            double plane_value,
            vector<double> &input_x,
            vector<double> &input_y,
            vector<double> &output_x,
            vector<double> &output_y);

        void InvalidateStaticObstacleCache();
        bool CollectSegmentGridCellsFlat(
            int64_t ax,
            int64_t ay,
            int64_t bx,
            int64_t by,
            int64_t min_x,
            int64_t max_x,
            int64_t min_y,
            int64_t max_y,
            int cell_shift,
            int grid_rows,
            int max_cells,
            vector<int> &out_cells);
        void PrepareObstaclePolygon(
            Obstacle &obstacle,
            Aabb &world_bounds,
            bool compute_self_simple,
            int64_t &min_dist_bottom,
            int64_t &min_dist_right,
            int64_t &min_dist_top,
            int64_t &min_dist_left,
            bool &any_obstacle_touches_world_bounds,
            vector<int64_t> &dest_poly_x,
            vector<int64_t> &dest_poly_y,
            vector<int> &dest_poly_starts,
            vector<int> &dest_poly_counts,
            vector<int64_t> &dest_min_x,
            vector<int64_t> &dest_min_y,
            vector<int64_t> &dest_max_x,
            vector<int64_t> &dest_max_y,
            vector<unsigned char> &dest_is_convex,
            vector<unsigned char> &dest_is_self_simple,
            vector<unsigned char> &dest_touches_bounds,
            vector<int64_t> &dest_chunk_min_x,
            vector<int64_t> &dest_chunk_min_y,
            vector<int64_t> &dest_chunk_max_x,
            vector<int64_t> &dest_chunk_max_y,
            vector<int> &dest_chunk_starts,
            vector<int> &dest_chunk_counts);
        void MarkBroadphaseChunksOverlapping(int chunk_a, int chunk_b);

        void PushWorkingSegment(
            int64_t ax,
            int64_t ay,
            int64_t bx,
            int64_t by,
            int unwalkable_delta,
            int walkable_delta,
            unsigned char is_world_bound,
            unsigned char is_dirty,
            int obstacle_id,
            int dynamic_obstacle_index,
            int dynamic_direction,
            int chunk_id);
        void AddSplitPointToSegment(int segment_index, int64_t x, int64_t y);
        void CheckPointSnappedToSegment(
            int segment_index,
            int64_t px,
            int64_t py,
            int64_t ax,
            int64_t ay,
            int64_t bx,
            int64_t by,
            int64_t min_x,
            int64_t max_x,
            int64_t min_y,
            int64_t max_y,
            int64_t dax,
            int64_t day);
        static bool HasPointSnappedToSegment(
            int64_t px,
            int64_t py,
            int64_t ax,
            int64_t ay,
            int64_t bx,
            int64_t by,
            int64_t min_x,
            int64_t max_x,
            int64_t min_y,
            int64_t max_y,
            int64_t dax,
            int64_t day);
        bool HasCanonicalEdgePairSplit(int e1, int e2);
        void TestSegmentPair(int i, int j);
        int FindOrInsertVertex(int64_t x, int64_t y);
        void InsertCanonicalDirectedEdge(
            int p,
            int q,
            int unwalkable_delta,
            int walkable_delta,
            unsigned char is_world_bound,
            unsigned char is_dirty,
            int dynamic_obstacle_index,
            int dynamic_direction,
            int chunk_id);
        void LookupCanonicalEdgeDelta(
            int p,
            int q,
            int &out_unwalkable_delta,
            int &out_walkable_delta);
        void ApplyDynamicObstacleStates(vector<Obstacle> &obstacles);

        void BuildArrangement(
            vector<Obstacle> &obstacles,
            Aabb &world_bounds,
            int static_obstacles_count,
            int static_obstacles_version,
            vector<Float2> &out_points,
            vector<ConstraintEdge> &out_constraint_edges,
            int &out_world_bound_corners_count);

        void BuildArrangementWithScale(
            vector<Obstacle> &obstacles,
            Aabb &world_bounds,
            double p_origin_x,
            double p_origin_y,
            double p_coordinate_scale,
            int64_t p_bounds_width_fixed,
            int64_t p_bounds_height_fixed,
            bool subdivide_world_bounds,
            int static_obstacles_count,
            int static_obstacles_version,
            vector<Float2> &out_points,
            vector<ConstraintEdge> &out_constraint_edges,
            int &out_world_bound_corners_count);

        int ResolveWalkabilityAndComponents(
            Delaunator &delaunator,
            BoolSet &constrained_edges,
            vector<Float2> &all_points,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids);
    };
}

#endif
