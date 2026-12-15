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
        vector<int64_t> segment_min_x;
        vector<int64_t> segment_max_x;
        vector<int64_t> segment_min_y;
        vector<int64_t> segment_max_y;

        int grid_active_buckets;
        int grid_bucket_mask;
        vector<int> grid_bucket_starts;
        vector<int> grid_bucket_cursors;
        vector<int> grid_entry_buckets;
        vector<int> grid_entry_cell_x;
        vector<int> grid_entry_cell_y;
        vector<int> grid_entry_segment;
        vector<int> grid_sorted_segment;
        vector<int> grid_sorted_cell_x;
        vector<int> grid_sorted_cell_y;
        vector<int> segment_cell_offsets;
        vector<int> segment_cell_counts;
        vector<int> segment_visited_stamps;
        vector<int> long_segments;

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
        vector<unsigned char> canonical_edge_is_world_bound;
        vector<unsigned char> canonical_edge_is_dirty;
        vector<int> edge_hash_table;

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
        static int64_t RoundDoubleToInt64(double value);
        static int64_t OrientCrossProduct(
            int64_t ax,
            int64_t ay,
            int64_t bx,
            int64_t by,
            int64_t cx,
            int64_t cy);
        static int HashGridCell(int cell_x, int cell_y, int bucket_mask);
        static uint64_t HashVertexKey(int64_t x, int64_t y);
        static uint64_t HashEdgeKey(int u, int v);
        static void ClipPolygonAgainstHalfplane(
            int plane_type,
            double plane_value,
            vector<double> &input_x,
            vector<double> &input_y,
            vector<double> &output_x,
            vector<double> &output_y);

        void PushWorkingSegment(
            int64_t ax,
            int64_t ay,
            int64_t bx,
            int64_t by,
            int unwalkable_delta,
            int walkable_delta,
            unsigned char is_world_bound,
            unsigned char is_dirty);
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
        void TestSegmentPair(int i, int j);
        int FindOrInsertVertex(int64_t x, int64_t y);
        void InsertCanonicalDirectedEdge(
            int p,
            int q,
            int unwalkable_delta,
            int walkable_delta,
            unsigned char is_world_bound,
            unsigned char is_dirty);
        void LookupCanonicalEdgeDelta(
            int p,
            int q,
            int &out_unwalkable_delta,
            int &out_walkable_delta);

        void BuildArrangement(
            vector<Obstacle> &obstacles,
            Aabb &world_bounds,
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
