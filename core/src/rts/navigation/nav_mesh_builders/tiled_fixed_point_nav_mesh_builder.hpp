#ifndef RTS_TILED_FIXED_POINT_NAV_MESH_BUILDER_HPP
#define RTS_TILED_FIXED_POINT_NAV_MESH_BUILDER_HPP

#include <cstdint>
#include <string>
#include <vector>
#include "../aabb.hpp"
#include "../obstacle.hpp"
#include "../delaunator/delaunator.hpp"
#include "../constrainautor/constraint_edge.hpp"
#include "nav_mesh_tile.hpp"
#include "nav_mesh_tile_seam.hpp"

using namespace std;

namespace rts
{
    struct TiledFixedPointNavMeshBuilder
    {
        bool has_grid;
        Aabb cached_world_bounds;
        double origin_x;
        double origin_y;
        double coordinate_scale;
        double inverse_coordinate_scale;
        int64_t bounds_width_fixed;
        int64_t bounds_height_fixed;
        int tile_cols;
        int tile_rows;
        vector<int64_t> tile_x_fixed;
        vector<int64_t> tile_y_fixed;
        vector<float> tile_x_world;
        vector<float> tile_y_world;

        bool has_static_cache;
        int cached_static_count;
        int cached_static_version;
        vector<Aabb> cached_static_aabbs;
        vector<uint64_t> cached_static_geom_hashes;

        vector<NavMeshTile> tiles;

        vector<Aabb> obs_aabbs;
        vector<uint64_t> obs_geom_hashes;
        vector<unsigned char> obs_walk_states;
        vector<unsigned char> obs_is_included;
        vector<int> obs_tile_min_x;
        vector<int> obs_tile_max_x;
        vector<int> obs_tile_min_y;
        vector<int> obs_tile_max_y;

        vector<int> tile_obs_counts;
        vector<int> tile_obs_starts;
        vector<int> tile_obs_indices;
        vector<Obstacle> temp_tile_obstacles;
        vector<uint64_t> temp_tile_hashes;
        vector<unsigned char> temp_tile_walk_states;

        vector<int64_t> global_vertex_fixed_x;
        vector<int64_t> global_vertex_fixed_y;
        vector<int> border_vertex_hash_table;
        vector<int> tile_vertex_map;
        vector<int> tile_triangle_bases;
        vector<int> tile_unwalkable_bases;
        vector<int> tile_walkable_bases;

        vector<NavMeshTileBorderEdge> stitch_border_entries;
        vector<int> tile_left_entry_starts;
        vector<int> tile_left_entry_counts;
        vector<int> tile_right_entry_starts;
        vector<int> tile_right_entry_counts;
        vector<int> tile_bottom_entry_starts;
        vector<int> tile_bottom_entry_counts;
        vector<int> tile_top_entry_starts;
        vector<int> tile_top_entry_counts;
        vector<int> he_to_border_entry;

        vector<int> uf_unwalkable_parent;
        vector<int> uf_walkable_parent;
        vector<int> unwalkable_remap;
        vector<int> walkable_remap;

        int last_dirty_tiles_count;
        int last_walkability_only_tiles_count;
        int last_reused_tiles_count;

        bool streaming_enabled;
        float streaming_tile_size;
        int streaming_tile_cols;
        int streaming_tile_rows;
        int streaming_world_tile_origin_x;
        int streaming_world_tile_origin_y;

        bool has_static_tile_cache;
        int cached_static_tile_count;
        int cached_static_tile_version;
        vector<int> cached_static_tile_offsets;
        vector<int> cached_static_tile_indices;

        vector<int> tile_original_triangle_counts;
        vector<int> split_next_triangle;
        vector<int> stitched_border_he_a;
        vector<int> stitched_border_he_b;

        vector<int> temp_dynamic_tile_counts;
        vector<int> temp_dynamic_tile_offsets;
        vector<int> temp_dynamic_tile_indices;
        vector<int> temp_tile_write_cursor;
        vector<int> temp_sort_indices;
        vector<uint64_t> temp_sorted_geom_hashes;
        vector<unsigned char> temp_sorted_walk_states;

        bool slotted_mesh_valid;
        int incremental_epoch;
        bool last_build_was_incremental;
        int active_points_count;
        int active_triangles_count;
        int active_walkable_triangles_count;
        int active_unwalkable_triangles_count;
        int active_shared_edge_pairs;
        int active_edges_count;
        int border_hash_live_count;
        int border_hash_tombstone_count;

        vector<int> free_vertex_slots;
        vector<int> vertex_ref_counts;
        vector<unsigned char> vertex_is_active;
        vector<unsigned char> vertex_is_border;

        vector<int> free_triangle_slots;
        vector<int> triangle_owner_tile;
        vector<int> triangle_local_walk;
        vector<int> triangle_local_reg;

        vector<NavMeshTileSeam> seams;
        vector<int> he_to_seam_id;
        vector<int> he_to_seam_pos;
        vector<int> he_to_seam_side;

        vector<int> global_unwalkable_slot_claimed_stamp;
        int current_comp_claim_stamp;
        int global_unwalkable_slot_capacity;
        vector<int> free_unwalkable_comp_slots;

        vector<int> global_walkable_slot_claimed_stamp;
        int current_region_claim_stamp;
        int global_walkable_slot_capacity;
        vector<int> free_walkable_region_slots;

        vector<unsigned char> tile_geom_dirty;
        vector<unsigned char> tile_walk_dirty;
        vector<unsigned char> tile_reinsert_mask;

        vector<int> last_removed_triangles;
        vector<int> last_added_triangles;
        vector<int> removed_tri_marks;
        vector<int> added_tri_marks;
        int current_delta_mark;

        vector<NavMeshTileBorderEdge> temp_border_entries_a;
        vector<NavMeshTileBorderEdge> temp_border_entries_b;
        vector<NavMeshTileSeam> temp_old_seams;
        vector<int> temp_tile_side_seam_idx;
        vector<int> temp_saved_seam_he_a;
        vector<int> temp_saved_seam_he_b;
        vector<unsigned char> temp_seam_touched;
        vector<unsigned char> temp_border_entry_side;
        vector<int> temp_border_entry_local_index;
        vector<int> temp_old_mapped_u;
        vector<int> temp_old_mapped_w;
        vector<int> temp_active_seam_he_a;
        vector<int> temp_active_seam_he_b;
        vector<int> temp_touched_tiles;

        bool streaming_shift_pending;
        bool streaming_scale_changed;
        int streaming_old_cols;
        int streaming_old_rows;
        int streaming_old_origin_x;
        int streaming_old_origin_y;
        double slotted_anchor_origin_x;
        double slotted_anchor_origin_y;
        int slotted_anchor_world_tile_x;
        int slotted_anchor_world_tile_y;
        vector<int> streaming_old_to_new_tile;
        vector<unsigned char> streaming_old_tile_reused;
        vector<int> evicted_vertex_ids;
        vector<int> evicted_triangle_ids;
        vector<int> saved_side_he_starts;
        vector<int> saved_side_he_counts;
        vector<int> saved_side_hes;
        vector<int> tile_side_entry_starts;
        vector<int> tile_side_entry_counts;
        vector<int> pending_seam_tile_a;
        vector<int> pending_seam_tile_b;
        vector<unsigned char> pending_seam_is_vertical;
        vector<int> pending_seam_a_start;
        vector<int> pending_seam_a_count;
        vector<int> pending_seam_b_start;
        vector<int> pending_seam_b_count;

        TiledFixedPointNavMeshBuilder();

        void InvalidateStaticObstacleCache();
        void Reset();

        static uint64_t HashFloatBits(float value);
        static uint64_t ComputeObstacleGeometryHash(const Obstacle &obstacle);
        static Aabb ComputeObstacleAabb(const Obstacle &obstacle);
        static void SortBorderEdges(vector<NavMeshTileBorderEdge> &edges);
        static void ExtractAndSortTileBorderEdges(NavMeshTile &tile);
        static int FindRoot(vector<int> &parent, int x);
        static void UnionSets(vector<int> &parent, int a, int b);

        int FindOrInsertBorderVertex(
            int64_t gfx,
            int64_t gfy,
            vector<Float2> &out_points);

        void SplitBorderTriangleAtVertex(
            int border_he,
            int v_split,
            Delaunator &out_delaunator,
            vector<int> &out_triangles_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            int &out_he_u_vsplit,
            int &out_he_vsplit_w);

        void StitchSharedBorder(
            int a_start,
            int a_count,
            int b_start,
            int b_count,
            Delaunator &out_delaunator,
            vector<ConstraintEdge> &out_constraint_edges,
            vector<int> &out_triangles_walkability,
            vector<int> &out_triangle_walkable_region_ids);

        void ConfigureStreamingTileGrid(
            float tile_size,
            int tile_cols_count,
            int tile_rows_count,
            Float2 world_center);
        void DisableStreamingTileGrid();
        bool UpdateStreamingWorldBounds(Float2 world_center, Aabb &out_bounds);

        bool EnsureTileGrid(Aabb &bounds);

        void RebuildDirtyTiles(
            vector<Obstacle> &obstacles,
            Aabb &bounds,
            int static_obstacles_count,
            int static_obstacles_version,
            const string &reason);

        void AssembleAndStitch(
            Delaunator &out_delaunator,
            vector<Float2> &out_points,
            vector<ConstraintEdge> &out_constraint_edges,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            int &out_unwalkable_components_count);

        void UpdateWalkabilityInPlace(
            Delaunator &out_delaunator,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            int &out_unwalkable_components_count);

        int FindTriangleInTile(
            int tile_index,
            Float2 position,
            vector<float> &triangle_coords,
            vector<int> &triangles_walkability,
            bool filter_walkability,
            int required_walkability);

        int FindTriangleForPoint(
            Float2 position,
            vector<float> &triangle_coords,
            vector<int> &triangles_walkability);

        int FindWalkableTriangleForPoint(
            Float2 position,
            vector<float> &triangle_coords,
            vector<int> &triangles_walkability);

        int FindUnwalkableTriangleForPoint(
            Float2 position,
            vector<float> &triangle_coords,
            vector<int> &triangles_walkability);

        int Build(
            vector<Obstacle> &obstacles,
            Aabb &bounds,
            int static_obstacles_count,
            int static_obstacles_version,
            const string &reason,
            Delaunator &out_delaunator,
            vector<Float2> &out_points,
            vector<ConstraintEdge> &out_constraint_edges,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            int &out_unwalkable_components_count);

        void CollectConstraintEdges(
            Delaunator &delaunator,
            vector<ConstraintEdge> &out_constraint_edges);

        void ClearSlottedState();
        void BeginDeltaTracking();
        void MarkTriangleRemoved(int tri);
        void MarkTriangleAdded(int tri);

        void RehashBorderVertexTable(int min_capacity);
        int AcquireBorderVertexSlot(
            int64_t gfx,
            int64_t gfy,
            Delaunator &out_delaunator,
            vector<Float2> &out_points);
        int AllocateInteriorVertexSlot(
            int64_t gfx,
            int64_t gfy,
            Delaunator &out_delaunator,
            vector<Float2> &out_points);
        void ReleaseVertexSlot(int v);

        int AllocateTriangleSlot(
            Delaunator &out_delaunator,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            vector<float> &out_triangle_coords,
            vector<Float2> &out_triangle_centroids);
        void WriteTriangleGeometry(
            int tri,
            int p0,
            int p1,
            int p2,
            vector<Float2> &out_points,
            Delaunator &out_delaunator,
            vector<float> &out_triangle_coords,
            vector<Float2> &out_triangle_centroids);
        void FreeTriangleSlot(
            int tri,
            Delaunator &out_delaunator,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids);

        void UnstitchSeam(
            int seam_index,
            Delaunator &out_delaunator,
            vector<int> &out_triangles_walkability,
            bool save_edges,
            vector<int> &out_saved_he_a,
            vector<int> &out_saved_he_b);
        void RetireTileSlots(
            int tile_index,
            Delaunator &out_delaunator,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids);
        void InsertTileSlots(
            int tile_index,
            Delaunator &out_delaunator,
            vector<Float2> &out_points,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            vector<float> &out_triangle_coords,
            vector<Float2> &out_triangle_centroids);

        void SplitBorderTriangleAtVertexSlotted(
            int border_he,
            int v_split,
            Delaunator &out_delaunator,
            vector<Float2> &out_points,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            vector<float> &out_triangle_coords,
            vector<Float2> &out_triangle_centroids,
            int &out_he_u_vsplit,
            int &out_he_vsplit_w);

        void CollectLiveBorderEdgesForTileSide(
            int tile_index,
            int side,
            Delaunator &out_delaunator,
            vector<NavMeshTileBorderEdge> &out_entries);

        void StitchSeamIncremental(
            int tile_a,
            int tile_b,
            bool is_vertical,
            int a_start,
            int a_count,
            int b_start,
            int b_count,
            Delaunator &out_delaunator,
            vector<Float2> &out_points,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            vector<float> &out_triangle_coords,
            vector<Float2> &out_triangle_centroids,
            int &out_seam_index);

        void ResolveComponentsIncremental(
            bool is_full_rebuild,
            Delaunator &out_delaunator,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            int &out_unwalkable_components_count);

        void AssembleAndStitchSlottedFull(
            Delaunator &out_delaunator,
            vector<Float2> &out_points,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            vector<float> &out_triangle_coords,
            vector<Float2> &out_triangle_centroids,
            int &out_unwalkable_components_count);

        void ApplyIncrementalSlottedUpdate(
            bool handle_streaming_shift,
            Delaunator &out_delaunator,
            vector<Float2> &out_points,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            vector<float> &out_triangle_coords,
            vector<Float2> &out_triangle_centroids,
            int &out_unwalkable_components_count);

        int BuildSlotted(
            vector<Obstacle> &obstacles,
            Aabb &bounds,
            int static_obstacles_count,
            int static_obstacles_version,
            const string &reason,
            Delaunator &out_delaunator,
            vector<Float2> &out_points,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            vector<float> &out_triangle_coords,
            vector<Float2> &out_triangle_centroids,
            int &out_unwalkable_components_count);

        int UpdateWalkabilityOnlySlotted(
            vector<Obstacle> &obstacles,
            int static_obstacles_count,
            int static_obstacles_version,
            const string &reason,
            Delaunator &out_delaunator,
            vector<Float2> &out_points,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            vector<float> &out_triangle_coords,
            vector<Float2> &out_triangle_centroids,
            int &out_unwalkable_components_count);

        int UpdateWalkabilityOnly(
            vector<Obstacle> &obstacles,
            int static_obstacles_count,
            int static_obstacles_version,
            const string &reason,
            Delaunator &out_delaunator,
            vector<Float2> &out_points,
            vector<ConstraintEdge> &out_constraint_edges,
            vector<int> &out_triangles_walkability,
            vector<bool> &out_edges_walkability,
            vector<int> &out_triangle_walkable_region_ids,
            int &out_unwalkable_components_count);
    };
}

#endif
