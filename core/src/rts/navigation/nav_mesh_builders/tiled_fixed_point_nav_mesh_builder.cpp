#include "tiled_fixed_point_nav_mesh_builder.hpp"
#include "rts/debug/debug.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/vector_utils.hpp"
#include <cstring>
#include <utility>

namespace rts
{
    TiledFixedPointNavMeshBuilder::TiledFixedPointNavMeshBuilder()
    {
        has_grid = false;
        cached_world_bounds = Aabb{
            .minX = 0.0f,
            .maxX = 0.0f,
            .minY = 0.0f,
            .maxY = 0.0f};
        origin_x = 0.0;
        origin_y = 0.0;
        coordinate_scale = 1.0;
        inverse_coordinate_scale = 1.0;
        bounds_width_fixed = 1;
        bounds_height_fixed = 1;
        tile_cols = 0;
        tile_rows = 0;
        has_static_cache = false;
        cached_static_count = -1;
        cached_static_version = -1;
        last_dirty_tiles_count = 0;
        last_walkability_only_tiles_count = 0;
        last_reused_tiles_count = 0;
        streaming_enabled = false;
        streaming_tile_size = 0.0f;
        streaming_tile_cols = 0;
        streaming_tile_rows = 0;
        streaming_world_tile_origin_x = 0;
        streaming_world_tile_origin_y = 0;
        has_static_tile_cache = false;
        cached_static_tile_count = 0;
        cached_static_tile_version = -1;
        slotted_mesh_valid = false;
        incremental_epoch = 0;
        last_build_was_incremental = false;
        active_points_count = 0;
        active_triangles_count = 0;
        active_walkable_triangles_count = 0;
        active_unwalkable_triangles_count = 0;
        active_shared_edge_pairs = 0;
        active_edges_count = 0;
        border_hash_live_count = 0;
        border_hash_tombstone_count = 0;
        current_comp_claim_stamp = 0;
        global_unwalkable_slot_capacity = 0;
        current_region_claim_stamp = 0;
        global_walkable_slot_capacity = 0;
        current_delta_mark = 0;
        streaming_shift_pending = false;
        streaming_scale_changed = false;
        streaming_old_cols = 0;
        streaming_old_rows = 0;
        streaming_old_origin_x = 0;
        streaming_old_origin_y = 0;
        slotted_anchor_origin_x = 0.0;
        slotted_anchor_origin_y = 0.0;
        slotted_anchor_world_tile_x = 0;
        slotted_anchor_world_tile_y = 0;
    }

    void TiledFixedPointNavMeshBuilder::InvalidateStaticObstacleCache()
    {
        has_static_cache = false;
        cached_static_count = -1;
        cached_static_aabbs.clear();
        cached_static_geom_hashes.clear();
        has_static_tile_cache = false;
        cached_static_tile_count = -1;
        cached_static_tile_version = -1;
        cached_static_tile_offsets.clear();
        cached_static_tile_indices.clear();
        int tiles_count = tiles.size();
        for (int t = 0; t < tiles_count; t++)
        {
            tiles[t].builder.InvalidateStaticObstacleCache();
        }
    }

    void TiledFixedPointNavMeshBuilder::Reset()
    {
        has_grid = false;
        tile_cols = 0;
        tile_rows = 0;
        tiles.clear();
        tile_x_fixed.clear();
        tile_y_fixed.clear();
        tile_x_world.clear();
        tile_y_world.clear();
        last_dirty_tiles_count = 0;
        last_walkability_only_tiles_count = 0;
        last_reused_tiles_count = 0;
        streaming_enabled = false;
        streaming_tile_size = 0.0f;
        streaming_tile_cols = 0;
        streaming_tile_rows = 0;
        streaming_world_tile_origin_x = 0;
        streaming_world_tile_origin_y = 0;
        ClearSlottedState();
        InvalidateStaticObstacleCache();
    }

    uint64_t TiledFixedPointNavMeshBuilder::HashFloatBits(float value)
    {
        if (value == 0.0f)
        {
            value = 0.0f;
        }
        uint32_t bits = 0;
        memcpy(&bits, &value, sizeof(uint32_t));
        return (uint64_t)bits;
    }

    uint64_t TiledFixedPointNavMeshBuilder::ComputeObstacleGeometryHash(const Obstacle &obstacle)
    {
        uint64_t hash = 14695981039346656037ull;
        hash ^= obstacle.isWalkable ? 1ull : 0ull;
        hash *= 1099511628211ull;
        hash ^= obstacle.is_dynamic_walkability ? 1ull : 0ull;
        hash *= 1099511628211ull;
        if (!obstacle.is_dynamic_walkability)
        {
            hash ^= obstacle.is_walkability_enabled ? 1ull : 0ull;
            hash *= 1099511628211ull;
        }

        int corners_count = obstacle.obstacleCorners.size();
        hash ^= (uint64_t)corners_count;
        hash *= 1099511628211ull;

        for (int c = 0; c < corners_count; c++)
        {
            hash ^= HashFloatBits(obstacle.obstacleCorners[c].x);
            hash *= 1099511628211ull;
            hash ^= HashFloatBits(obstacle.obstacleCorners[c].y);
            hash *= 1099511628211ull;
        }
        return hash;
    }

    Aabb TiledFixedPointNavMeshBuilder::ComputeObstacleAabb(const Obstacle &obstacle)
    {
        int corners_count = obstacle.obstacleCorners.size();
        if (corners_count == 0)
        {
            return Aabb{
                .minX = 0.0f,
                .maxX = 0.0f,
                .minY = 0.0f,
                .maxY = 0.0f};
        }

        Float2 first = obstacle.obstacleCorners[0];
        float min_x = first.x;
        float max_x = first.x;
        float min_y = first.y;
        float max_y = first.y;

        for (int c = 1; c < corners_count; c++)
        {
            Float2 corner = obstacle.obstacleCorners[c];
            min_x = MathUtils::min(min_x, corner.x);
            max_x = MathUtils::max(max_x, corner.x);
            min_y = MathUtils::min(min_y, corner.y);
            max_y = MathUtils::max(max_y, corner.y);
        }

        return Aabb{
            .minX = min_x,
            .maxX = max_x,
            .minY = min_y,
            .maxY = max_y};
    }

    void TiledFixedPointNavMeshBuilder::SortBorderEdges(vector<NavMeshTileBorderEdge> &edges)
    {
        int count = edges.size();
        for (int i = 1; i < count; i++)
        {
            NavMeshTileBorderEdge key = edges[i];
            int j = i - 1;
            int steps = 0;
            while (j >= 0 && edges[j].low_coord > key.low_coord && steps < count)
            {
                edges[j + 1] = edges[j];
                j--;
                steps++;
            }
            if (steps >= count)
            {
                Debug::log("TiledFixedPointNavMeshBuilder SortBorderEdges step limit reached");
            }
            edges[j + 1] = key;
        }
    }

    void TiledFixedPointNavMeshBuilder::ExtractAndSortTileBorderEdges(NavMeshTile &tile)
    {
        tile.border_left.clear();
        tile.border_right.clear();
        tile.border_bottom.clear();
        tile.border_top.clear();

        int halfedges_count = tile.delaunator.trianglesLen;
        for (int e = 0; e < halfedges_count; e++)
        {
            if (tile.delaunator.halfedges[e] == -1)
            {
                int p = tile.delaunator.triangles[e];
                int q = tile.delaunator.triangles[Delaunator::NextHalfedge(e)];
                int64_t px = tile.fixed_x[p];
                int64_t py = tile.fixed_y[p];
                int64_t qx = tile.fixed_x[q];
                int64_t qy = tile.fixed_y[q];

                if (px == 0 && qx == 0 && py != qy)
                {
                    NavMeshTileBorderEdge edge;
                    edge.halfedge = e;
                    edge.low_coord = py < qy ? py : qy;
                    edge.high_coord = py < qy ? qy : py;
                    edge.start_is_low = py < qy ? 1 : 0;
                    tile.border_left.push_back(edge);
                }
                else if (px == tile.fixed_width && qx == tile.fixed_width && py != qy)
                {
                    NavMeshTileBorderEdge edge;
                    edge.halfedge = e;
                    edge.low_coord = py < qy ? py : qy;
                    edge.high_coord = py < qy ? qy : py;
                    edge.start_is_low = py < qy ? 1 : 0;
                    tile.border_right.push_back(edge);
                }
                else if (py == 0 && qy == 0 && px != qx)
                {
                    NavMeshTileBorderEdge edge;
                    edge.halfedge = e;
                    edge.low_coord = px < qx ? px : qx;
                    edge.high_coord = px < qx ? qx : px;
                    edge.start_is_low = px < qx ? 1 : 0;
                    tile.border_bottom.push_back(edge);
                }
                else if (py == tile.fixed_height && qy == tile.fixed_height && px != qx)
                {
                    NavMeshTileBorderEdge edge;
                    edge.halfedge = e;
                    edge.low_coord = px < qx ? px : qx;
                    edge.high_coord = px < qx ? qx : px;
                    edge.start_is_low = px < qx ? 1 : 0;
                    tile.border_top.push_back(edge);
                }
            }
        }

        SortBorderEdges(tile.border_left);
        SortBorderEdges(tile.border_right);
        SortBorderEdges(tile.border_bottom);
        SortBorderEdges(tile.border_top);
    }

    int TiledFixedPointNavMeshBuilder::FindRoot(vector<int> &parent, int x)
    {
        int max_steps = (int)parent.size() + 4;
        int root = x;
        int steps = 0;
        while (parent[root] != root && steps < max_steps)
        {
            root = parent[root];
            steps++;
        }
        if (steps >= max_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder Union-Find root loop limit reached");
            return root;
        }

        int cur = x;
        int compress_steps = 0;
        while (cur != root && compress_steps < max_steps)
        {
            int next = parent[cur];
            parent[cur] = root;
            cur = next;
            compress_steps++;
        }
        return root;
    }

    void TiledFixedPointNavMeshBuilder::UnionSets(vector<int> &parent, int a, int b)
    {
        int ra = FindRoot(parent, a);
        int rb = FindRoot(parent, b);
        if (ra != rb)
        {
            if (ra < rb)
            {
                parent[rb] = ra;
            }
            else
            {
                parent[ra] = rb;
            }
        }
    }

    int TiledFixedPointNavMeshBuilder::FindOrInsertBorderVertex(
        int64_t gfx,
        int64_t gfy,
        vector<Float2> &out_points)
    {
        int table_size = border_vertex_hash_table.size();
        int table_mask = table_size - 1;
        int slot = (int)(FixedPointGridNavMeshBuilder::HashVertexKey(gfx, gfy) & (uint64_t)table_mask);
        int probe_steps = 0;

        while (probe_steps < table_size)
        {
            int existing = border_vertex_hash_table[slot];
            if (existing == -1)
            {
                int new_index = out_points.size();
                global_vertex_fixed_x.push_back(gfx);
                global_vertex_fixed_y.push_back(gfy);
                float wx = (float)(origin_x + (double)gfx * inverse_coordinate_scale);
                float wy = (float)(origin_y + (double)gfy * inverse_coordinate_scale);
                out_points.push_back(Float2(wx, wy));
                border_vertex_hash_table[slot] = new_index;
                return new_index;
            }
            if (global_vertex_fixed_x[existing] == gfx && global_vertex_fixed_y[existing] == gfy)
            {
                return existing;
            }
            slot = (slot + 1) & table_mask;
            probe_steps++;
        }

        Debug::log("TiledFixedPointNavMeshBuilder border vertex hash table probe limit reached");
        int fallback_index = out_points.size();
        global_vertex_fixed_x.push_back(gfx);
        global_vertex_fixed_y.push_back(gfy);
        float wx = (float)(origin_x + (double)gfx * inverse_coordinate_scale);
        float wy = (float)(origin_y + (double)gfy * inverse_coordinate_scale);
        out_points.push_back(Float2(wx, wy));
        return fallback_index;
    }

    void TiledFixedPointNavMeshBuilder::SplitBorderTriangleAtVertex(
        int border_he,
        int v_split,
        Delaunator &out_delaunator,
        vector<int> &out_triangles_walkability,
        vector<int> &out_triangle_walkable_region_ids,
        int &out_he_u_vsplit,
        int &out_he_vsplit_w)
    {
        int t = border_he / 3;
        int e0 = border_he;
        int e1 = (e0 % 3 == 2) ? (e0 - 2) : (e0 + 1);
        int e2 = (e0 % 3 == 0) ? (e0 + 2) : (e0 - 1);

        int u = out_delaunator.triangles[e0];
        int w = out_delaunator.triangles[e1];
        int r = out_delaunator.triangles[e2];
        int opp1 = out_delaunator.halfedges[e1];

        int base_new = out_delaunator.triangles.size();
        out_delaunator.triangles.push_back(v_split);
        out_delaunator.triangles.push_back(w);
        out_delaunator.triangles.push_back(r);
        out_delaunator.halfedges.push_back(-1);
        out_delaunator.halfedges.push_back(opp1);
        out_delaunator.halfedges.push_back(e1);
        he_to_border_entry.push_back(-1);
        he_to_border_entry.push_back(-1);
        he_to_border_entry.push_back(-1);

        int n0 = base_new;
        int n1 = base_new + 1;
        int n2 = base_new + 2;

        out_delaunator.triangles[e1] = v_split;
        out_delaunator.halfedges[e0] = -1;
        out_delaunator.halfedges[e1] = n2;

        if (opp1 >= 0)
        {
            out_delaunator.halfedges[opp1] = n1;
        }

        int old_e1_entry = he_to_border_entry[e1];
        if (old_e1_entry != -1)
        {
            stitch_border_entries[old_e1_entry].halfedge = n1;
            he_to_border_entry[n1] = old_e1_entry;
            he_to_border_entry[e1] = -1;
        }

        int new_tri = base_new / 3;
        if ((int)split_next_triangle.size() <= new_tri)
        {
            split_next_triangle.resize(new_tri + 1, -1);
        }
        split_next_triangle[new_tri] = split_next_triangle[t];
        split_next_triangle[t] = new_tri;

        out_triangles_walkability.push_back(out_triangles_walkability[t]);
        out_triangle_walkable_region_ids.push_back(out_triangle_walkable_region_ids[t]);
        out_delaunator.trianglesLen = out_delaunator.triangles.size();

        out_he_u_vsplit = e0;
        out_he_vsplit_w = n0;
    }

    void TiledFixedPointNavMeshBuilder::StitchSharedBorder(
        int a_start,
        int a_count,
        int b_start,
        int b_count,
        Delaunator &out_delaunator,
        vector<ConstraintEdge> &out_constraint_edges,
        vector<int> &out_triangles_walkability,
        vector<int> &out_triangle_walkable_region_ids)
    {
        if (a_count == 0 || b_count == 0)
        {
            return;
        }

        int ia = 0;
        int ib = 0;
        int max_steps = (a_count + b_count) * 4 + 64;
        int steps = 0;

        while (ia < a_count && ib < b_count)
        {
            if (steps >= max_steps)
            {
                Debug::log("TiledFixedPointNavMeshBuilder StitchSharedBorder step limit reached");
                break;
            }
            steps++;

            int entry_a = a_start + ia;
            int entry_b = b_start + ib;
            NavMeshTileBorderEdge ea = stitch_border_entries[entry_a];
            NavMeshTileBorderEdge eb = stitch_border_entries[entry_b];

            if (ea.high_coord == eb.high_coord)
            {
                int he_a = ea.halfedge;
                int he_b = eb.halfedge;
                int pa = out_delaunator.triangles[he_a];
                int qa = out_delaunator.triangles[Delaunator::NextHalfedge(he_a)];
                int pb = out_delaunator.triangles[he_b];
                int qb = out_delaunator.triangles[Delaunator::NextHalfedge(he_b)];

                if (pa == qb && qa == pb)
                {
                    out_delaunator.halfedges[he_a] = he_b;
                    out_delaunator.halfedges[he_b] = he_a;
                    stitched_border_he_a.push_back(he_a);
                    stitched_border_he_b.push_back(he_b);
                    out_constraint_edges.push_back(ConstraintEdge{
                        .p = pa,
                        .q = qa});
                }
                else
                {
                    Debug::log("TiledFixedPointNavMeshBuilder border vertex mismatch during exact stitch");
                }

                he_to_border_entry[he_a] = -1;
                he_to_border_entry[he_b] = -1;
                ia++;
                ib++;
            }
            else if (ea.high_coord < eb.high_coord)
            {
                int he_a = ea.halfedge;
                int he_b = eb.halfedge;
                int pa = out_delaunator.triangles[he_a];
                int qa = out_delaunator.triangles[Delaunator::NextHalfedge(he_a)];
                int v_split = ea.start_is_low != 0 ? qa : pa;

                int out_first = -1;
                int out_second = -1;
                SplitBorderTriangleAtVertex(
                    he_b,
                    v_split,
                    out_delaunator,
                    out_triangles_walkability,
                    out_triangle_walkable_region_ids,
                    out_first,
                    out_second);

                int he_b_match = eb.start_is_low != 0 ? out_first : out_second;
                int he_b_rem = eb.start_is_low != 0 ? out_second : out_first;

                out_delaunator.halfedges[he_a] = he_b_match;
                out_delaunator.halfedges[he_b_match] = he_a;
                stitched_border_he_a.push_back(he_a);
                stitched_border_he_b.push_back(he_b_match);
                out_constraint_edges.push_back(ConstraintEdge{
                    .p = pa,
                    .q = qa});

                he_to_border_entry[he_a] = -1;
                he_to_border_entry[he_b_match] = -1;
                stitch_border_entries[entry_b].halfedge = he_b_rem;
                stitch_border_entries[entry_b].low_coord = ea.high_coord;
                he_to_border_entry[he_b_rem] = entry_b;

                ia++;
            }
            else
            {
                int he_a = ea.halfedge;
                int he_b = eb.halfedge;
                int pb = out_delaunator.triangles[he_b];
                int qb = out_delaunator.triangles[Delaunator::NextHalfedge(he_b)];
                int v_split = eb.start_is_low != 0 ? qb : pb;

                int out_first = -1;
                int out_second = -1;
                SplitBorderTriangleAtVertex(
                    he_a,
                    v_split,
                    out_delaunator,
                    out_triangles_walkability,
                    out_triangle_walkable_region_ids,
                    out_first,
                    out_second);

                int he_a_match = ea.start_is_low != 0 ? out_first : out_second;
                int he_a_rem = ea.start_is_low != 0 ? out_second : out_first;

                out_delaunator.halfedges[he_a_match] = he_b;
                out_delaunator.halfedges[he_b] = he_a_match;
                stitched_border_he_a.push_back(he_a_match);
                stitched_border_he_b.push_back(he_b);
                out_constraint_edges.push_back(ConstraintEdge{
                    .p = pb,
                    .q = qb});

                he_to_border_entry[he_b] = -1;
                he_to_border_entry[he_a_match] = -1;
                stitch_border_entries[entry_a].halfedge = he_a_rem;
                stitch_border_entries[entry_a].low_coord = eb.high_coord;
                he_to_border_entry[he_a_rem] = entry_a;

                ib++;
            }
        }
    }

    void TiledFixedPointNavMeshBuilder::ConfigureStreamingTileGrid(
        float tile_size,
        int tile_cols_count,
        int tile_rows_count,
        Float2 world_center)
    {
        streaming_enabled = true;
        streaming_tile_size = tile_size > 1.0f ? tile_size : 1.0f;
        streaming_tile_cols = tile_cols_count > 1 ? tile_cols_count : 1;
        streaming_tile_rows = tile_rows_count > 1 ? tile_rows_count : 1;
        int center_tx = (int)MathUtils::floor(world_center.x / streaming_tile_size);
        int center_ty = (int)MathUtils::floor(world_center.y / streaming_tile_size);
        streaming_world_tile_origin_x = center_tx - (streaming_tile_cols / 2);
        streaming_world_tile_origin_y = center_ty - (streaming_tile_rows / 2);
        has_grid = false;
        InvalidateStaticObstacleCache();
    }

    void TiledFixedPointNavMeshBuilder::DisableStreamingTileGrid()
    {
        if (streaming_enabled)
        {
            streaming_enabled = false;
            has_grid = false;
            InvalidateStaticObstacleCache();
        }
    }

    bool TiledFixedPointNavMeshBuilder::UpdateStreamingWorldBounds(Float2 world_center, Aabb &out_bounds)
    {
        if (!streaming_enabled)
        {
            return false;
        }
        int center_tx = (int)MathUtils::floor(world_center.x / streaming_tile_size);
        int center_ty = (int)MathUtils::floor(world_center.y / streaming_tile_size);
        int new_origin_x = center_tx - (streaming_tile_cols / 2);
        int new_origin_y = center_ty - (streaming_tile_rows / 2);
        out_bounds.minX = (float)new_origin_x * streaming_tile_size;
        out_bounds.minY = (float)new_origin_y * streaming_tile_size;
        out_bounds.maxX = (float)(new_origin_x + streaming_tile_cols) * streaming_tile_size;
        out_bounds.maxY = (float)(new_origin_y + streaming_tile_rows) * streaming_tile_size;
        bool changed = !has_grid ||
            new_origin_x != streaming_world_tile_origin_x ||
            new_origin_y != streaming_world_tile_origin_y ||
            tile_cols != streaming_tile_cols ||
            tile_rows != streaming_tile_rows;
        return changed;
    }

    bool TiledFixedPointNavMeshBuilder::EnsureTileGrid(Aabb &bounds)
    {
        if (streaming_enabled)
        {
            int new_origin_x = MathUtils::round_to_int(bounds.minX / streaming_tile_size);
            int new_origin_y = MathUtils::round_to_int(bounds.minY / streaming_tile_size);
            bool streaming_match =
                has_grid &&
                tile_cols == streaming_tile_cols &&
                tile_rows == streaming_tile_rows &&
                streaming_world_tile_origin_x == new_origin_x &&
                streaming_world_tile_origin_y == new_origin_y &&
                cached_world_bounds.minX == bounds.minX &&
                cached_world_bounds.maxX == bounds.maxX &&
                cached_world_bounds.minY == bounds.minY &&
                cached_world_bounds.maxY == bounds.maxY;

            if (streaming_match)
            {
                return false;
            }

            bool can_reuse =
                has_grid &&
                tile_cols > 0 &&
                tile_rows > 0 &&
                (int)tiles.size() == tile_cols * tile_rows;
            int old_cols = tile_cols;
            int old_rows = tile_rows;
            int old_origin_x = streaming_world_tile_origin_x;
            int old_origin_y = streaming_world_tile_origin_y;
            double old_scale = coordinate_scale;

            double span_x = (double)streaming_tile_cols * (double)streaming_tile_size;
            double span_y = (double)streaming_tile_rows * (double)streaming_tile_size;
            double max_span = span_x > span_y ? span_x : span_y;
            if (max_span < 1.0)
            {
                max_span = 1.0;
            }

            double scale_from_span = 1048576.0 / max_span;
            double target_scale = 256.0;
            int scale_steps = 0;
            while (target_scale > scale_from_span && target_scale > 1.0 && scale_steps < 16)
            {
                target_scale = target_scale * 0.5;
                scale_steps++;
            }
            if (scale_steps >= 16)
            {
                Debug::log("TiledFixedPointNavMeshBuilder streaming scale step limit reached");
            }
            if (target_scale < 1.0)
            {
                target_scale = 1.0;
            }

            coordinate_scale = target_scale;
            inverse_coordinate_scale = 1.0 / coordinate_scale;

            int64_t tile_fixed_w = FixedPointGridNavMeshBuilder::MaxInt64(
                1,
                FixedPointGridNavMeshBuilder::RoundDoubleToInt64((double)streaming_tile_size * coordinate_scale));
            int64_t tile_fixed_h = tile_fixed_w;

            tile_cols = streaming_tile_cols;
            tile_rows = streaming_tile_rows;
            bounds_width_fixed = tile_fixed_w * (int64_t)tile_cols;
            bounds_height_fixed = tile_fixed_h * (int64_t)tile_rows;

            origin_x = (double)new_origin_x * (double)streaming_tile_size;
            origin_y = (double)new_origin_y * (double)streaming_tile_size;
            cached_world_bounds = bounds;

            tile_x_fixed.resize(tile_cols + 1);
            tile_x_world.resize(tile_cols + 1);
            for (int tx = 0; tx <= tile_cols; tx++)
            {
                tile_x_fixed[tx] = tile_fixed_w * (int64_t)tx;
                tile_x_world[tx] = (float)(origin_x + (double)tile_x_fixed[tx] * inverse_coordinate_scale);
            }
            tile_x_world[0] = bounds.minX;
            tile_x_world[tile_cols] = bounds.maxX;

            tile_y_fixed.resize(tile_rows + 1);
            tile_y_world.resize(tile_rows + 1);
            for (int ty = 0; ty <= tile_rows; ty++)
            {
                tile_y_fixed[ty] = tile_fixed_h * (int64_t)ty;
                tile_y_world[ty] = (float)(origin_y + (double)tile_y_fixed[ty] * inverse_coordinate_scale);
            }
            tile_y_world[0] = bounds.minY;
            tile_y_world[tile_rows] = bounds.maxY;

            vector<NavMeshTile> old_tiles;
            if (can_reuse && old_scale == coordinate_scale)
            {
                old_tiles.swap(tiles);
            }
            else
            {
                tiles.clear();
            }

            int total_tiles = tile_cols * tile_rows;
            tiles.resize(total_tiles);
            last_reused_tiles_count = 0;

            bool track_shift = can_reuse && old_scale == coordinate_scale && slotted_mesh_valid;
            streaming_shift_pending = track_shift;
            streaming_scale_changed = (old_scale != coordinate_scale);
            streaming_old_cols = old_cols;
            streaming_old_rows = old_rows;
            streaming_old_origin_x = old_origin_x;
            streaming_old_origin_y = old_origin_y;
            streaming_old_to_new_tile.clear();
            streaming_old_tile_reused.clear();
            if (track_shift)
            {
                int old_total = old_cols * old_rows;
                streaming_old_to_new_tile.resize(old_total, -1);
                streaming_old_tile_reused.resize(old_total, 0);
            }

            for (int ty = 0; ty < tile_rows; ty++)
            {
                for (int tx = 0; tx < tile_cols; tx++)
                {
                    int t = ty * tile_cols + tx;
                    int wtx = new_origin_x + tx;
                    int wty = new_origin_y + ty;
                    bool reused = false;

                    if (can_reuse && old_scale == coordinate_scale)
                    {
                        int old_tx = wtx - old_origin_x;
                        int old_ty = wty - old_origin_y;
                        if (old_tx >= 0 && old_tx < old_cols && old_ty >= 0 && old_ty < old_rows)
                        {
                            int old_idx = old_ty * old_cols + old_tx;
                            if (old_tiles[old_idx].has_built &&
                                old_tiles[old_idx].world_tile_x == wtx &&
                                old_tiles[old_idx].world_tile_y == wty &&
                                old_tiles[old_idx].fixed_width == tile_fixed_w &&
                                old_tiles[old_idx].fixed_height == tile_fixed_h)
                            {
                                std::swap(tiles[t], old_tiles[old_idx]);
                                tiles[t].tile_x = tx;
                                tiles[t].tile_y = ty;
                                tiles[t].fixed_origin_x = tile_x_fixed[tx];
                                tiles[t].fixed_origin_y = tile_y_fixed[ty];
                                tiles[t].bounds = Aabb{
                                    .minX = tile_x_world[tx],
                                    .maxX = tile_x_world[tx + 1],
                                    .minY = tile_y_world[ty],
                                    .maxY = tile_y_world[ty + 1]};
                                if (track_shift)
                                {
                                    streaming_old_to_new_tile[old_idx] = t;
                                    streaming_old_tile_reused[old_idx] = 1;
                                }
                                last_reused_tiles_count++;
                                reused = true;
                            }
                        }
                    }

                    if (!reused)
                    {
                        tiles[t].tile_x = tx;
                        tiles[t].tile_y = ty;
                        tiles[t].world_tile_x = wtx;
                        tiles[t].world_tile_y = wty;
                        tiles[t].bounds = Aabb{
                            .minX = tile_x_world[tx],
                            .maxX = tile_x_world[tx + 1],
                            .minY = tile_y_world[ty],
                            .maxY = tile_y_world[ty + 1]};
                        tiles[t].fixed_origin_x = tile_x_fixed[tx];
                        tiles[t].fixed_origin_y = tile_y_fixed[ty];
                        tiles[t].fixed_width = tile_fixed_w;
                        tiles[t].fixed_height = tile_fixed_h;
                        tiles[t].has_built = false;
                        tiles[t].is_inserted_in_slots = false;
                    }
                }
            }

            if (track_shift)
            {
                evicted_vertex_ids.clear();
                evicted_triangle_ids.clear();
                int old_total = old_tiles.size();
                for (int oi = 0; oi < old_total; oi++)
                {
                    if (streaming_old_tile_reused[oi] == 0 && old_tiles[oi].is_inserted_in_slots)
                    {
                        int v_count = old_tiles[oi].global_vertex_ids.size();
                        for (int vi = 0; vi < v_count; vi++)
                        {
                            evicted_vertex_ids.push_back(old_tiles[oi].global_vertex_ids[vi]);
                        }
                        int t_count = old_tiles[oi].global_triangle_ids.size();
                        for (int ti = 0; ti < t_count; ti++)
                        {
                            evicted_triangle_ids.push_back(old_tiles[oi].global_triangle_ids[ti]);
                        }
                        int ex_count = old_tiles[oi].extra_split_triangle_ids.size();
                        for (int ei = 0; ei < ex_count; ei++)
                        {
                            evicted_triangle_ids.push_back(old_tiles[oi].extra_split_triangle_ids[ei]);
                        }
                    }
                }
            }

            streaming_world_tile_origin_x = new_origin_x;
            streaming_world_tile_origin_y = new_origin_y;
            has_static_tile_cache = false;
            cached_static_tile_count = -1;
            cached_static_tile_version = -1;
            has_grid = true;
            return true;
        }

        bool bounds_match =
            has_grid &&
            cached_world_bounds.minX == bounds.minX &&
            cached_world_bounds.maxX == bounds.maxX &&
            cached_world_bounds.minY == bounds.minY &&
            cached_world_bounds.maxY == bounds.maxY;

        if (bounds_match)
        {
            return false;
        }

        last_reused_tiles_count = 0;
        has_static_tile_cache = false;
        cached_static_tile_count = -1;
        cached_static_tile_version = -1;

        cached_world_bounds = bounds;
        origin_x = (double)bounds.minX;
        origin_y = (double)bounds.minY;
        double span_x = (double)bounds.maxX - origin_x;
        double span_y = (double)bounds.maxY - origin_y;
        double max_span = span_x > span_y ? span_x : span_y;
        if (max_span < 1.0)
        {
            max_span = 1.0;
        }

        double max_abs_x = MathUtils::max(MathUtils::abs((double)bounds.minX), MathUtils::abs((double)bounds.maxX));
        double max_abs_y = MathUtils::max(MathUtils::abs((double)bounds.minY), MathUtils::abs((double)bounds.maxY));
        double max_abs_coord = MathUtils::max(MathUtils::max(max_abs_x, max_abs_y), 1.0);

        double scale_from_span = 1048576.0 / max_span;
        double scale_from_float_ulp = 1.0 / (max_abs_coord * 1.0e-6);
        coordinate_scale = scale_from_span < scale_from_float_ulp ? scale_from_span : scale_from_float_ulp;
        if (coordinate_scale < 1.0)
        {
            coordinate_scale = 1.0;
        }
        inverse_coordinate_scale = 1.0 / coordinate_scale;

        bounds_width_fixed = FixedPointGridNavMeshBuilder::MaxInt64(
            1,
            FixedPointGridNavMeshBuilder::RoundDoubleToInt64(span_x * coordinate_scale));
        bounds_height_fixed = FixedPointGridNavMeshBuilder::MaxInt64(
            1,
            FixedPointGridNavMeshBuilder::RoundDoubleToInt64(span_y * coordinate_scale));

        if (max_span >= 500.0)
        {
            tile_cols = FixedPointGridNavMeshBuilder::ClampInt(MathUtils::round_to_int((float)(span_x / 250.0)), 2, 16);
            tile_rows = FixedPointGridNavMeshBuilder::ClampInt(MathUtils::round_to_int((float)(span_y / 250.0)), 2, 16);
        }
        else if (span_x >= 1.0 && span_y >= 1.0)
        {
            tile_cols = 4;
            tile_rows = 4;
        }
        else
        {
            tile_cols = 1;
            tile_rows = 1;
        }

        tile_x_fixed.resize(tile_cols + 1);
        tile_x_world.resize(tile_cols + 1);
        for (int tx = 0; tx <= tile_cols; tx++)
        {
            tile_x_fixed[tx] = (bounds_width_fixed * (int64_t)tx) / (int64_t)tile_cols;
            tile_x_world[tx] = (float)(origin_x + (double)tile_x_fixed[tx] * inverse_coordinate_scale);
        }
        tile_x_world[0] = bounds.minX;
        tile_x_world[tile_cols] = bounds.maxX;

        tile_y_fixed.resize(tile_rows + 1);
        tile_y_world.resize(tile_rows + 1);
        for (int ty = 0; ty <= tile_rows; ty++)
        {
            tile_y_fixed[ty] = (bounds_height_fixed * (int64_t)ty) / (int64_t)tile_rows;
            tile_y_world[ty] = (float)(origin_y + (double)tile_y_fixed[ty] * inverse_coordinate_scale);
        }
        tile_y_world[0] = bounds.minY;
        tile_y_world[tile_rows] = bounds.maxY;

        int total_tiles = tile_cols * tile_rows;
        tiles.clear();
        tiles.resize(total_tiles);

        for (int ty = 0; ty < tile_rows; ty++)
        {
            for (int tx = 0; tx < tile_cols; tx++)
            {
                int t = ty * tile_cols + tx;
                tiles[t].tile_x = tx;
                tiles[t].tile_y = ty;
                tiles[t].world_tile_x = tx;
                tiles[t].world_tile_y = ty;
                tiles[t].bounds = Aabb{
                    .minX = tile_x_world[tx],
                    .maxX = tile_x_world[tx + 1],
                    .minY = tile_y_world[ty],
                    .maxY = tile_y_world[ty + 1]};
                tiles[t].fixed_origin_x = tile_x_fixed[tx];
                tiles[t].fixed_origin_y = tile_y_fixed[ty];
                tiles[t].fixed_width = tile_x_fixed[tx + 1] - tile_x_fixed[tx];
                tiles[t].fixed_height = tile_y_fixed[ty + 1] - tile_y_fixed[ty];
                tiles[t].has_built = false;
            }
        }

        has_grid = true;
        return true;
    }

    void TiledFixedPointNavMeshBuilder::RebuildDirtyTiles(
        vector<Obstacle> &obstacles,
        Aabb &bounds,
        int static_obstacles_count,
        int static_obstacles_version,
        const string &reason)
    {
        EnsureTileGrid(bounds);

        int obstacles_count = obstacles.size();
        int clamped_static_count = static_obstacles_count;
        if (clamped_static_count < 0)
        {
            clamped_static_count = 0;
        }
        if (clamped_static_count > obstacles_count)
        {
            clamped_static_count = obstacles_count;
        }

        if (clamped_static_count > 0)
        {
            if (!has_static_cache ||
                cached_static_count != clamped_static_count ||
                cached_static_version != static_obstacles_version)
            {
                cached_static_aabbs.resize(clamped_static_count);
                cached_static_geom_hashes.resize(clamped_static_count);
                for (int i = 0; i < clamped_static_count; i++)
                {
                    cached_static_aabbs[i] = ComputeObstacleAabb(obstacles[i]);
                    cached_static_geom_hashes[i] = ComputeObstacleGeometryHash(obstacles[i]);
                }
                has_static_cache = true;
                cached_static_count = clamped_static_count;
                cached_static_version = static_obstacles_version;
                has_static_tile_cache = false;
            }
        }
        else if (cached_static_count != 0 || cached_static_version != static_obstacles_version)
        {
            has_static_cache = false;
            cached_static_count = 0;
            cached_static_version = static_obstacles_version;
            has_static_tile_cache = false;
        }

        obs_aabbs.resize(obstacles_count);
        obs_geom_hashes.resize(obstacles_count);
        obs_walk_states.resize(obstacles_count);
        obs_is_included.resize(obstacles_count);
        obs_tile_min_x.resize(obstacles_count);
        obs_tile_max_x.resize(obstacles_count);
        obs_tile_min_y.resize(obstacles_count);
        obs_tile_max_y.resize(obstacles_count);

        int total_tiles = tiles.size();
        float tile_w_world = (float)(((double)bounds_width_fixed * inverse_coordinate_scale) / (double)tile_cols);
        float tile_h_world = (float)(((double)bounds_height_fixed * inverse_coordinate_scale) / (double)tile_rows);
        float inv_tile_w = tile_w_world > 0.0f ? (1.0f / tile_w_world) : 0.0f;
        float inv_tile_h = tile_h_world > 0.0f ? (1.0f / tile_h_world) : 0.0f;
        float overlap_eps = 1.0e-3f;

        if (!has_static_tile_cache ||
            cached_static_tile_count != clamped_static_count ||
            cached_static_tile_version != static_obstacles_version ||
            (int)cached_static_tile_offsets.size() != total_tiles + 1)
        {
            tile_obs_counts.resize(total_tiles);
            for (int t = 0; t < total_tiles; t++)
            {
                tile_obs_counts[t] = 0;
            }

            for (int i = 0; i < clamped_static_count; i++)
            {
                bool include_obstacle =
                    obstacles[i].obstacleCorners.size() >= 3 &&
                    (obstacles[i].is_walkability_enabled || obstacles[i].is_dynamic_walkability);
                if (include_obstacle)
                {
                    Aabb ob = cached_static_aabbs[i];
                    if (ob.maxX + overlap_eps < bounds.minX ||
                        ob.minX - overlap_eps > bounds.maxX ||
                        ob.maxY + overlap_eps < bounds.minY ||
                        ob.minY - overlap_eps > bounds.maxY)
                    {
                        include_obstacle = false;
                    }
                    else
                    {
                        int tx0 = FixedPointGridNavMeshBuilder::ClampInt(
                            MathUtils::floor((ob.minX - overlap_eps - bounds.minX) * inv_tile_w),
                            0,
                            tile_cols - 1);
                        int tx1 = FixedPointGridNavMeshBuilder::ClampInt(
                            MathUtils::floor((ob.maxX + overlap_eps - bounds.minX) * inv_tile_w),
                            0,
                            tile_cols - 1);
                        int ty0 = FixedPointGridNavMeshBuilder::ClampInt(
                            MathUtils::floor((ob.minY - overlap_eps - bounds.minY) * inv_tile_h),
                            0,
                            tile_rows - 1);
                        int ty1 = FixedPointGridNavMeshBuilder::ClampInt(
                            MathUtils::floor((ob.maxY + overlap_eps - bounds.minY) * inv_tile_h),
                            0,
                            tile_rows - 1);

                        int steps_x0 = 0;
                        int max_tile_x_steps = tile_cols + 4;
                        while (tx0 > 0 && ob.minX - overlap_eps < tile_x_world[tx0] && steps_x0 < max_tile_x_steps)
                        {
                            tx0--;
                            steps_x0++;
                        }
                        if (steps_x0 >= max_tile_x_steps)
                        {
                            Debug::log("TiledFixedPointNavMeshBuilder static tx0 adjust step limit reached");
                        }

                        int steps_x1 = 0;
                        while (tx1 + 1 < tile_cols && ob.maxX + overlap_eps > tile_x_world[tx1 + 1] && steps_x1 < max_tile_x_steps)
                        {
                            tx1++;
                            steps_x1++;
                        }
                        if (steps_x1 >= max_tile_x_steps)
                        {
                            Debug::log("TiledFixedPointNavMeshBuilder static tx1 adjust step limit reached");
                        }

                        int steps_y0 = 0;
                        int max_tile_y_steps = tile_rows + 4;
                        while (ty0 > 0 && ob.minY - overlap_eps < tile_y_world[ty0] && steps_y0 < max_tile_y_steps)
                        {
                            ty0--;
                            steps_y0++;
                        }
                        if (steps_y0 >= max_tile_y_steps)
                        {
                            Debug::log("TiledFixedPointNavMeshBuilder static ty0 adjust step limit reached");
                        }

                        int steps_y1 = 0;
                        while (ty1 + 1 < tile_rows && ob.maxY + overlap_eps > tile_y_world[ty1 + 1] && steps_y1 < max_tile_y_steps)
                        {
                            ty1++;
                            steps_y1++;
                        }
                        if (steps_y1 >= max_tile_y_steps)
                        {
                            Debug::log("TiledFixedPointNavMeshBuilder static ty1 adjust step limit reached");
                        }

                        obs_tile_min_x[i] = tx0;
                        obs_tile_max_x[i] = tx1;
                        obs_tile_min_y[i] = ty0;
                        obs_tile_max_y[i] = ty1;

                        for (int ty = ty0; ty <= ty1; ty++)
                        {
                            int row_base = ty * tile_cols;
                            for (int tx = tx0; tx <= tx1; tx++)
                            {
                                tile_obs_counts[row_base + tx]++;
                            }
                        }
                    }
                }
                obs_is_included[i] = include_obstacle ? 1 : 0;
            }

            cached_static_tile_offsets.resize(total_tiles + 1);
            temp_tile_write_cursor.resize(total_tiles);
            int static_running = 0;
            for (int t = 0; t < total_tiles; t++)
            {
                cached_static_tile_offsets[t] = static_running;
                temp_tile_write_cursor[t] = static_running;
                static_running += tile_obs_counts[t];
            }
            cached_static_tile_offsets[total_tiles] = static_running;
            cached_static_tile_indices.resize(static_running);

            for (int i = 0; i < clamped_static_count; i++)
            {
                if (obs_is_included[i] != 0)
                {
                    int tx0 = obs_tile_min_x[i];
                    int tx1 = obs_tile_max_x[i];
                    int ty0 = obs_tile_min_y[i];
                    int ty1 = obs_tile_max_y[i];
                    for (int ty = ty0; ty <= ty1; ty++)
                    {
                        int row_base = ty * tile_cols;
                        for (int tx = tx0; tx <= tx1; tx++)
                        {
                            int t = row_base + tx;
                            int slot = temp_tile_write_cursor[t];
                            temp_tile_write_cursor[t] = slot + 1;
                            cached_static_tile_indices[slot] = i;
                        }
                    }
                }
            }

            has_static_tile_cache = true;
            cached_static_tile_count = clamped_static_count;
            cached_static_tile_version = static_obstacles_version;
        }

        temp_dynamic_tile_counts.resize(total_tiles);
        temp_dynamic_tile_offsets.resize(total_tiles + 1);
        for (int t = 0; t < total_tiles; t++)
        {
            temp_dynamic_tile_counts[t] = 0;
        }

        for (int i = clamped_static_count; i < obstacles_count; i++)
        {
            bool include_obstacle =
                obstacles[i].obstacleCorners.size() >= 3 &&
                (obstacles[i].is_walkability_enabled || obstacles[i].is_dynamic_walkability);
            if (include_obstacle)
            {
                Aabb ob = ComputeObstacleAabb(obstacles[i]);
                if (ob.maxX + overlap_eps < bounds.minX ||
                    ob.minX - overlap_eps > bounds.maxX ||
                    ob.maxY + overlap_eps < bounds.minY ||
                    ob.minY - overlap_eps > bounds.maxY)
                {
                    include_obstacle = false;
                }
                else
                {
                    obs_aabbs[i] = ob;
                    obs_geom_hashes[i] = ComputeObstacleGeometryHash(obstacles[i]);
                    obs_walk_states[i] = obstacles[i].is_walkability_enabled ? 1 : 0;

                    int tx0 = FixedPointGridNavMeshBuilder::ClampInt(
                        MathUtils::floor((ob.minX - overlap_eps - bounds.minX) * inv_tile_w),
                        0,
                        tile_cols - 1);
                    int tx1 = FixedPointGridNavMeshBuilder::ClampInt(
                        MathUtils::floor((ob.maxX + overlap_eps - bounds.minX) * inv_tile_w),
                        0,
                        tile_cols - 1);
                    int ty0 = FixedPointGridNavMeshBuilder::ClampInt(
                        MathUtils::floor((ob.minY - overlap_eps - bounds.minY) * inv_tile_h),
                        0,
                        tile_rows - 1);
                    int ty1 = FixedPointGridNavMeshBuilder::ClampInt(
                        MathUtils::floor((ob.maxY + overlap_eps - bounds.minY) * inv_tile_h),
                        0,
                        tile_rows - 1);

                    int steps_x0 = 0;
                    int max_tile_x_steps = tile_cols + 4;
                    while (tx0 > 0 && ob.minX - overlap_eps < tile_x_world[tx0] && steps_x0 < max_tile_x_steps)
                    {
                        tx0--;
                        steps_x0++;
                    }
                    if (steps_x0 >= max_tile_x_steps)
                    {
                        Debug::log("TiledFixedPointNavMeshBuilder dynamic tx0 adjust step limit reached");
                    }

                    int steps_x1 = 0;
                    while (tx1 + 1 < tile_cols && ob.maxX + overlap_eps > tile_x_world[tx1 + 1] && steps_x1 < max_tile_x_steps)
                    {
                        tx1++;
                        steps_x1++;
                    }
                    if (steps_x1 >= max_tile_x_steps)
                    {
                        Debug::log("TiledFixedPointNavMeshBuilder dynamic tx1 adjust step limit reached");
                    }

                    int steps_y0 = 0;
                    int max_tile_y_steps = tile_rows + 4;
                    while (ty0 > 0 && ob.minY - overlap_eps < tile_y_world[ty0] && steps_y0 < max_tile_y_steps)
                    {
                        ty0--;
                        steps_y0++;
                    }
                    if (steps_y0 >= max_tile_y_steps)
                    {
                        Debug::log("TiledFixedPointNavMeshBuilder dynamic ty0 adjust step limit reached");
                    }

                    int steps_y1 = 0;
                    while (ty1 + 1 < tile_rows && ob.maxY + overlap_eps > tile_y_world[ty1 + 1] && steps_y1 < max_tile_y_steps)
                    {
                        ty1++;
                        steps_y1++;
                    }
                    if (steps_y1 >= max_tile_y_steps)
                    {
                        Debug::log("TiledFixedPointNavMeshBuilder dynamic ty1 adjust step limit reached");
                    }

                    obs_tile_min_x[i] = tx0;
                    obs_tile_max_x[i] = tx1;
                    obs_tile_min_y[i] = ty0;
                    obs_tile_max_y[i] = ty1;

                    for (int ty = ty0; ty <= ty1; ty++)
                    {
                        int row_base = ty * tile_cols;
                        for (int tx = tx0; tx <= tx1; tx++)
                        {
                            temp_dynamic_tile_counts[row_base + tx]++;
                        }
                    }
                }
            }
            obs_is_included[i] = include_obstacle ? 1 : 0;
        }

        int dynamic_running = 0;
        temp_tile_write_cursor.resize(total_tiles);
        for (int t = 0; t < total_tiles; t++)
        {
            temp_dynamic_tile_offsets[t] = dynamic_running;
            temp_tile_write_cursor[t] = dynamic_running;
            dynamic_running += temp_dynamic_tile_counts[t];
        }
        temp_dynamic_tile_offsets[total_tiles] = dynamic_running;

        temp_dynamic_tile_indices.resize(dynamic_running);
        for (int i = clamped_static_count; i < obstacles_count; i++)
        {
            if (obs_is_included[i] != 0)
            {
                int tx0 = obs_tile_min_x[i];
                int tx1 = obs_tile_max_x[i];
                int ty0 = obs_tile_min_y[i];
                int ty1 = obs_tile_max_y[i];
                for (int ty = ty0; ty <= ty1; ty++)
                {
                    int row_base = ty * tile_cols;
                    for (int tx = tx0; tx <= tx1; tx++)
                    {
                        int t = row_base + tx;
                        int slot = temp_tile_write_cursor[t];
                        temp_tile_write_cursor[t] = slot + 1;
                        temp_dynamic_tile_indices[slot] = i;
                    }
                }
            }
        }

        last_dirty_tiles_count = 0;
        last_walkability_only_tiles_count = 0;
        tile_geom_dirty.resize(total_tiles);
        tile_walk_dirty.resize(total_tiles);
        for (int t = 0; t < total_tiles; t++)
        {
            tile_geom_dirty[t] = 0;
            tile_walk_dirty[t] = 0;
        }

        for (int t = 0; t < total_tiles; t++)
        {
            int s_start = cached_static_tile_offsets[t];
            int s_end = cached_static_tile_offsets[t + 1];
            int s_count = s_end - s_start;
            int d_start = temp_dynamic_tile_offsets[t];
            int d_end = temp_dynamic_tile_offsets[t + 1];
            int d_count = d_end - d_start;
            int count = s_count + d_count;

            temp_tile_hashes.resize(count);
            temp_tile_walk_states.resize(count);

            for (int k = 0; k < s_count; k++)
            {
                int obs_i = cached_static_tile_indices[s_start + k];
                temp_tile_hashes[k] = cached_static_geom_hashes[obs_i];
                temp_tile_walk_states[k] = obstacles[obs_i].is_walkability_enabled ? 1 : 0;
            }
            for (int k = 0; k < d_count; k++)
            {
                int obs_i = temp_dynamic_tile_indices[d_start + k];
                temp_tile_hashes[s_count + k] = obs_geom_hashes[obs_i];
                temp_tile_walk_states[s_count + k] = obs_walk_states[obs_i];
            }

            bool raw_hashes_match =
                tiles[t].has_built &&
                (int)tiles[t].last_geom_hashes.size() == count &&
                tiles[t].last_static_obstacles_count == s_count;
            bool raw_walk_match =
                raw_hashes_match &&
                (int)tiles[t].last_walk_states.size() == count;

            if (raw_hashes_match)
            {
                for (int k = 0; k < count; k++)
                {
                    if (tiles[t].last_geom_hashes[k] != temp_tile_hashes[k])
                    {
                        raw_hashes_match = false;
                        raw_walk_match = false;
                        break;
                    }
                    if (raw_walk_match && tiles[t].last_walk_states[k] != temp_tile_walk_states[k])
                    {
                        raw_walk_match = false;
                    }
                }
            }

            if (!raw_walk_match)
            {
                temp_sort_indices.resize(count);
                for (int k = 0; k < count; k++)
                {
                    temp_sort_indices[k] = k;
                }
                for (int a = 1; a < count; a++)
                {
                    int key_idx = temp_sort_indices[a];
                    uint64_t key_h = temp_tile_hashes[key_idx];
                    unsigned char key_w = temp_tile_walk_states[key_idx];
                    int insert_pos = a;
                    for (int b = a - 1; b >= 0; b--)
                    {
                        int cmp_idx = temp_sort_indices[b];
                        uint64_t cmp_h = temp_tile_hashes[cmp_idx];
                        unsigned char cmp_w = temp_tile_walk_states[cmp_idx];
                        if (cmp_h > key_h || (cmp_h == key_h && cmp_w > key_w))
                        {
                            temp_sort_indices[b + 1] = cmp_idx;
                            insert_pos = b;
                        }
                        else
                        {
                            break;
                        }
                    }
                    temp_sort_indices[insert_pos] = key_idx;
                }

                temp_sorted_geom_hashes.resize(count);
                temp_sorted_walk_states.resize(count);
                for (int k = 0; k < count; k++)
                {
                    int src_idx = temp_sort_indices[k];
                    temp_sorted_geom_hashes[k] = temp_tile_hashes[src_idx];
                    temp_sorted_walk_states[k] = temp_tile_walk_states[src_idx];
                }

                bool sorted_clean =
                    tiles[t].has_built &&
                    (int)tiles[t].last_sorted_geom_hashes.size() == count &&
                    (int)tiles[t].last_sorted_walk_states.size() == count;
                if (sorted_clean)
                {
                    for (int k = 0; k < count; k++)
                    {
                        if (tiles[t].last_sorted_geom_hashes[k] != temp_sorted_geom_hashes[k] ||
                            tiles[t].last_sorted_walk_states[k] != temp_sorted_walk_states[k])
                        {
                            sorted_clean = false;
                            break;
                        }
                    }
                }

                if (!sorted_clean)
                {
                    temp_tile_obstacles.clear();
                    temp_tile_obstacles.reserve(count);
                    for (int k = 0; k < s_count; k++)
                    {
                        temp_tile_obstacles.push_back(obstacles[cached_static_tile_indices[s_start + k]]);
                    }
                    for (int k = 0; k < d_count; k++)
                    {
                        temp_tile_obstacles.push_back(obstacles[temp_dynamic_tile_indices[d_start + k]]);
                    }

                    bool can_apply_walkability_only = raw_hashes_match;
                    if (can_apply_walkability_only)
                    {
                        for (int k = 0; k < count; k++)
                        {
                            if (tiles[t].last_walk_states[k] != temp_tile_walk_states[k])
                            {
                                if (!temp_tile_obstacles[k].is_dynamic_walkability)
                                {
                                    can_apply_walkability_only = false;
                                    break;
                                }
                            }
                        }
                    }

                    if (can_apply_walkability_only)
                    {
                        last_walkability_only_tiles_count++;
                        tile_walk_dirty[t] = 1;
                        tiles[t].builder.ApplyDynamicObstacleStates(temp_tile_obstacles);
                        tiles[t].unwalkable_components_count = tiles[t].builder.ResolveWalkabilityAndComponents(
                            tiles[t].delaunator,
                            tiles[t].constrainautor.consd,
                            tiles[t].points,
                            tiles[t].triangles_walkability,
                            tiles[t].edges_walkability,
                            tiles[t].triangle_walkable_region_ids);

                        int max_region = -1;
                        int tri_count = tiles[t].triangle_walkable_region_ids.size();
                        for (int tri = 0; tri < tri_count; tri++)
                        {
                            if (tiles[t].triangle_walkable_region_ids[tri] > max_region)
                            {
                                max_region = tiles[t].triangle_walkable_region_ids[tri];
                            }
                        }
                        tiles[t].walkable_regions_count = max_region + 1;
                        tiles[t].last_walk_states = temp_tile_walk_states;
                        tiles[t].last_sorted_walk_states = temp_sorted_walk_states;
                    }
                    else
                    {
                        last_dirty_tiles_count++;
                        tile_geom_dirty[t] = 1;
                        tiles[t].builder.BuildArrangementWithScale(
                            temp_tile_obstacles,
                            tiles[t].bounds,
                            (double)tiles[t].bounds.minX,
                            (double)tiles[t].bounds.minY,
                            coordinate_scale,
                            tiles[t].fixed_width,
                            tiles[t].fixed_height,
                            false,
                            s_count,
                            static_obstacles_version,
                            tiles[t].points,
                            tiles[t].constraint_edges,
                            tiles[t].world_bound_corners_count);

                        tiles[t].delaunator.Create(tiles[t].points);
                        tiles[t].delaunator.ClearTemporaryLists();
                        tiles[t].constrainautor.Create(tiles[t].delaunator, tiles[t].constraint_edges, reason);

                        tiles[t].unwalkable_components_count = tiles[t].builder.ResolveWalkabilityAndComponents(
                            tiles[t].delaunator,
                            tiles[t].constrainautor.consd,
                            tiles[t].points,
                            tiles[t].triangles_walkability,
                            tiles[t].edges_walkability,
                            tiles[t].triangle_walkable_region_ids);
                        tiles[t].constrainautor.ClearTemporaryListsKeepConstrainedEdges();

                        tiles[t].fixed_x = tiles[t].builder.compacted_vertex_x;
                        tiles[t].fixed_y = tiles[t].builder.compacted_vertex_y;

                        int max_region = -1;
                        int tri_count = tiles[t].triangle_walkable_region_ids.size();
                        for (int tri = 0; tri < tri_count; tri++)
                        {
                            if (tiles[t].triangle_walkable_region_ids[tri] > max_region)
                            {
                                max_region = tiles[t].triangle_walkable_region_ids[tri];
                            }
                        }
                        tiles[t].walkable_regions_count = max_region + 1;

                        ExtractAndSortTileBorderEdges(tiles[t]);

                        int tile_tri_count = tiles[t].delaunator.trianglesLen / 3;
                        int tile_res = FixedPointGridNavMeshBuilder::ClampInt(
                            MathUtils::round_to_int(MathUtils::sqrt((float)(tile_tri_count > 1 ? tile_tri_count : 1))),
                            2,
                            32);
                        float grid_pad = MathUtils::max(1.0e-2f, (tiles[t].bounds.maxX - tiles[t].bounds.minX) * 1.0e-4f);
                        Aabb tile_grid_bounds{
                            .minX = tiles[t].bounds.minX - grid_pad,
                            .maxX = tiles[t].bounds.maxX + grid_pad,
                            .minY = tiles[t].bounds.minY - grid_pad,
                            .maxY = tiles[t].bounds.maxY + grid_pad};
                        tiles[t].triangulation_grid_search.BeginCreate(tile_grid_bounds, tile_res);
                        for (int tri = 0; tri < tile_tri_count; tri++)
                        {
                            int base_e = tri * 3;
                            Float2 p1 = tiles[t].points[tiles[t].delaunator.triangles[base_e]];
                            Float2 p2 = tiles[t].points[tiles[t].delaunator.triangles[base_e + 1]];
                            Float2 p3 = tiles[t].points[tiles[t].delaunator.triangles[base_e + 2]];
                            tiles[t].triangulation_grid_search.RasterizeTriangle(tri, p1, p2, p3);
                        }
                        tiles[t].triangulation_grid_search.FinishCreate();

                        tiles[t].has_built = true;
                        tiles[t].last_static_obstacles_count = s_count;
                        tiles[t].last_static_obstacles_version = static_obstacles_version;
                        tiles[t].last_geom_hashes = temp_tile_hashes;
                        tiles[t].last_walk_states = temp_tile_walk_states;
                        tiles[t].last_sorted_geom_hashes = temp_sorted_geom_hashes;
                        tiles[t].last_sorted_walk_states = temp_sorted_walk_states;
                    }
                }
            }
        }
    }

    void TiledFixedPointNavMeshBuilder::AssembleAndStitch(
        Delaunator &out_delaunator,
        vector<Float2> &out_points,
        vector<ConstraintEdge> &out_constraint_edges,
        vector<int> &out_triangles_walkability,
        vector<bool> &out_edges_walkability,
        vector<int> &out_triangle_walkable_region_ids,
        int &out_unwalkable_components_count)
    {
        int total_tiles = tiles.size();
        int total_border_vertices = 0;
        int total_points_estimate = 0;
        int total_triangles_estimate = 0;
        int total_unwalkable_components = 0;
        int total_walkable_regions = 0;
        int total_border_entries_estimate = 0;

        tile_triangle_bases.resize(total_tiles);
        tile_original_triangle_counts.resize(total_tiles);
        tile_unwalkable_bases.resize(total_tiles);
        tile_walkable_bases.resize(total_tiles);

        for (int t = 0; t < total_tiles; t++)
        {
            int pts_count = tiles[t].points.size();
            total_points_estimate += pts_count;
            int64_t fw = tiles[t].fixed_width;
            int64_t fh = tiles[t].fixed_height;
            for (int v = 0; v < pts_count; v++)
            {
                int64_t lx = tiles[t].fixed_x[v];
                int64_t ly = tiles[t].fixed_y[v];
                if (lx == 0 || lx == fw || ly == 0 || ly == fh)
                {
                    total_border_vertices++;
                }
            }

            tile_triangle_bases[t] = total_triangles_estimate;
            int tile_orig_tris = tiles[t].delaunator.trianglesLen / 3;
            tile_original_triangle_counts[t] = tile_orig_tris;
            total_triangles_estimate += tile_orig_tris;

            tile_unwalkable_bases[t] = total_unwalkable_components;
            total_unwalkable_components += tiles[t].unwalkable_components_count;

            tile_walkable_bases[t] = total_walkable_regions;
            total_walkable_regions += tiles[t].walkable_regions_count;

            total_border_entries_estimate +=
                tiles[t].border_left.size() +
                tiles[t].border_right.size() +
                tiles[t].border_bottom.size() +
                tiles[t].border_top.size();
        }

        const int max_table_size = 1 << 23;
        int border_table_size = 64;
        int target_border_table = total_border_vertices > (max_table_size / 2) ? max_table_size : (total_border_vertices * 2 + 16);
        int table_steps = 0;
        while (border_table_size < target_border_table && border_table_size < max_table_size && table_steps < 32)
        {
            border_table_size = border_table_size * 2;
            table_steps++;
        }
        if (table_steps >= 32)
        {
            Debug::log("TiledFixedPointNavMeshBuilder border hash table step limit reached");
        }

        border_vertex_hash_table.resize(border_table_size);
        for (int h = 0; h < border_table_size; h++)
        {
            border_vertex_hash_table[h] = -1;
        }

        out_points.clear();
        out_points.reserve(total_points_estimate);
        global_vertex_fixed_x.clear();
        global_vertex_fixed_x.reserve(total_points_estimate);
        global_vertex_fixed_y.clear();
        global_vertex_fixed_y.reserve(total_points_estimate);

        out_delaunator.triangles.clear();
        out_delaunator.triangles.reserve(total_triangles_estimate * 3 + 64);
        out_delaunator.halfedges.clear();
        out_delaunator.halfedges.reserve(total_triangles_estimate * 3 + 64);
        out_triangles_walkability.clear();
        out_triangles_walkability.reserve(total_triangles_estimate + 32);
        out_triangle_walkable_region_ids.clear();
        out_triangle_walkable_region_ids.reserve(total_triangles_estimate + 32);
        out_constraint_edges.clear();
        out_constraint_edges.reserve(total_triangles_estimate * 2);

        stitch_border_entries.clear();
        stitch_border_entries.reserve(total_border_entries_estimate);
        tile_left_entry_starts.resize(total_tiles);
        tile_left_entry_counts.resize(total_tiles);
        tile_right_entry_starts.resize(total_tiles);
        tile_right_entry_counts.resize(total_tiles);
        tile_bottom_entry_starts.resize(total_tiles);
        tile_bottom_entry_counts.resize(total_tiles);
        tile_top_entry_starts.resize(total_tiles);
        tile_top_entry_counts.resize(total_tiles);

        for (int t = 0; t < total_tiles; t++)
        {
            int pts_count = tiles[t].points.size();
            tile_vertex_map.resize(pts_count);
            int64_t ox = tiles[t].fixed_origin_x;
            int64_t oy = tiles[t].fixed_origin_y;
            int64_t fw = tiles[t].fixed_width;
            int64_t fh = tiles[t].fixed_height;

            for (int v = 0; v < pts_count; v++)
            {
                int64_t lx = tiles[t].fixed_x[v];
                int64_t ly = tiles[t].fixed_y[v];
                int64_t gfx = ox + lx;
                int64_t gfy = oy + ly;
                if (lx > 0 && lx < fw && ly > 0 && ly < fh)
                {
                    int new_v = out_points.size();
                    global_vertex_fixed_x.push_back(gfx);
                    global_vertex_fixed_y.push_back(gfy);
                    float wx = (float)(origin_x + (double)gfx * inverse_coordinate_scale);
                    float wy = (float)(origin_y + (double)gfy * inverse_coordinate_scale);
                    out_points.push_back(Float2(wx, wy));
                    tile_vertex_map[v] = new_v;
                }
                else
                {
                    tile_vertex_map[v] = FindOrInsertBorderVertex(gfx, gfy, out_points);
                }
            }

            int he_base = tile_triangle_bases[t] * 3;
            int tile_he_count = tiles[t].delaunator.trianglesLen;
            for (int e = 0; e < tile_he_count; e++)
            {
                out_delaunator.triangles.push_back(tile_vertex_map[tiles[t].delaunator.triangles[e]]);
                int local_opp = tiles[t].delaunator.halfedges[e];
                out_delaunator.halfedges.push_back(local_opp >= 0 ? (he_base + local_opp) : -1);
            }

            int tile_tri_count = tile_he_count / 3;
            int u_base = tile_unwalkable_bases[t];
            int w_base = tile_walkable_bases[t];
            for (int tri = 0; tri < tile_tri_count; tri++)
            {
                int local_walk = tiles[t].triangles_walkability[tri];
                out_triangles_walkability.push_back(local_walk >= 0 ? (u_base + local_walk) : -1);
                int local_reg = tiles[t].triangle_walkable_region_ids[tri];
                out_triangle_walkable_region_ids.push_back(local_reg >= 0 ? (w_base + local_reg) : -1);
            }

            int c_edges_count = tiles[t].constraint_edges.size();
            for (int ce = 0; ce < c_edges_count; ce++)
            {
                int lp = tiles[t].constraint_edges[ce].p;
                int lq = tiles[t].constraint_edges[ce].q;
                int64_t lpx = tiles[t].fixed_x[lp];
                int64_t lpy = tiles[t].fixed_y[lp];
                int64_t lqx = tiles[t].fixed_x[lq];
                int64_t lqy = tiles[t].fixed_y[lq];

                bool on_same_tile_border =
                    (lpx == 0 && lqx == 0) ||
                    (lpx == fw && lqx == fw) ||
                    (lpy == 0 && lqy == 0) ||
                    (lpy == fh && lqy == fh);
                if (!on_same_tile_border)
                {
                    out_constraint_edges.push_back(ConstraintEdge{
                        .p = tile_vertex_map[lp],
                        .q = tile_vertex_map[lq]});
                }
            }

            int left_start = stitch_border_entries.size();
            int left_count = tiles[t].border_left.size();
            tile_left_entry_starts[t] = left_start;
            tile_left_entry_counts[t] = left_count;
            for (int b = 0; b < left_count; b++)
            {
                NavMeshTileBorderEdge entry = tiles[t].border_left[b];
                entry.halfedge += he_base;
                stitch_border_entries.push_back(entry);
            }

            int right_start = stitch_border_entries.size();
            int right_count = tiles[t].border_right.size();
            tile_right_entry_starts[t] = right_start;
            tile_right_entry_counts[t] = right_count;
            for (int b = 0; b < right_count; b++)
            {
                NavMeshTileBorderEdge entry = tiles[t].border_right[b];
                entry.halfedge += he_base;
                stitch_border_entries.push_back(entry);
            }

            int bottom_start = stitch_border_entries.size();
            int bottom_count = tiles[t].border_bottom.size();
            tile_bottom_entry_starts[t] = bottom_start;
            tile_bottom_entry_counts[t] = bottom_count;
            for (int b = 0; b < bottom_count; b++)
            {
                NavMeshTileBorderEdge entry = tiles[t].border_bottom[b];
                entry.halfedge += he_base;
                stitch_border_entries.push_back(entry);
            }

            int top_start = stitch_border_entries.size();
            int top_count = tiles[t].border_top.size();
            tile_top_entry_starts[t] = top_start;
            tile_top_entry_counts[t] = top_count;
            for (int b = 0; b < top_count; b++)
            {
                NavMeshTileBorderEdge entry = tiles[t].border_top[b];
                entry.halfedge += he_base;
                stitch_border_entries.push_back(entry);
            }
        }

        int initial_he_count = out_delaunator.triangles.size();
        int initial_tri_count = initial_he_count / 3;
        split_next_triangle.resize(initial_tri_count);
        for (int tri = 0; tri < initial_tri_count; tri++)
        {
            split_next_triangle[tri] = -1;
        }
        stitched_border_he_a.clear();
        stitched_border_he_b.clear();

        out_delaunator.trianglesLen = initial_he_count;
        he_to_border_entry.resize(initial_he_count);
        for (int e = 0; e < initial_he_count; e++)
        {
            he_to_border_entry[e] = -1;
        }

        int border_entries_count = stitch_border_entries.size();
        for (int b = 0; b < border_entries_count; b++)
        {
            he_to_border_entry[stitch_border_entries[b].halfedge] = b;
        }

        for (int ty = 0; ty < tile_rows; ty++)
        {
            for (int tx = 0; tx + 1 < tile_cols; tx++)
            {
                int ta = ty * tile_cols + tx;
                int tb = ta + 1;
                StitchSharedBorder(
                    tile_right_entry_starts[ta],
                    tile_right_entry_counts[ta],
                    tile_left_entry_starts[tb],
                    tile_left_entry_counts[tb],
                    out_delaunator,
                    out_constraint_edges,
                    out_triangles_walkability,
                    out_triangle_walkable_region_ids);
            }
        }

        for (int ty = 0; ty + 1 < tile_rows; ty++)
        {
            for (int tx = 0; tx < tile_cols; tx++)
            {
                int ta = ty * tile_cols + tx;
                int tb = (ty + 1) * tile_cols + tx;
                StitchSharedBorder(
                    tile_top_entry_starts[ta],
                    tile_top_entry_counts[ta],
                    tile_bottom_entry_starts[tb],
                    tile_bottom_entry_counts[tb],
                    out_delaunator,
                    out_constraint_edges,
                    out_triangles_walkability,
                    out_triangle_walkable_region_ids);
            }
        }

        for (int ty = 0; ty < tile_rows; ty++)
        {
            int left_tile = ty * tile_cols;
            int left_s = tile_left_entry_starts[left_tile];
            int left_n = tile_left_entry_counts[left_tile];
            for (int b = 0; b < left_n; b++)
            {
                int he = stitch_border_entries[left_s + b].halfedge;
                out_constraint_edges.push_back(ConstraintEdge{
                    .p = out_delaunator.triangles[he],
                    .q = out_delaunator.triangles[Delaunator::NextHalfedge(he)]});
            }

            int right_tile = ty * tile_cols + (tile_cols - 1);
            int right_s = tile_right_entry_starts[right_tile];
            int right_n = tile_right_entry_counts[right_tile];
            for (int b = 0; b < right_n; b++)
            {
                int he = stitch_border_entries[right_s + b].halfedge;
                out_constraint_edges.push_back(ConstraintEdge{
                    .p = out_delaunator.triangles[he],
                    .q = out_delaunator.triangles[Delaunator::NextHalfedge(he)]});
            }
        }

        for (int tx = 0; tx < tile_cols; tx++)
        {
            int bottom_tile = tx;
            int bottom_s = tile_bottom_entry_starts[bottom_tile];
            int bottom_n = tile_bottom_entry_counts[bottom_tile];
            for (int b = 0; b < bottom_n; b++)
            {
                int he = stitch_border_entries[bottom_s + b].halfedge;
                out_constraint_edges.push_back(ConstraintEdge{
                    .p = out_delaunator.triangles[he],
                    .q = out_delaunator.triangles[Delaunator::NextHalfedge(he)]});
            }

            int top_tile = (tile_rows - 1) * tile_cols + tx;
            int top_s = tile_top_entry_starts[top_tile];
            int top_n = tile_top_entry_counts[top_tile];
            for (int b = 0; b < top_n; b++)
            {
                int he = stitch_border_entries[top_s + b].halfedge;
                out_constraint_edges.push_back(ConstraintEdge{
                    .p = out_delaunator.triangles[he],
                    .q = out_delaunator.triangles[Delaunator::NextHalfedge(he)]});
            }
        }

        uf_unwalkable_parent.resize(total_unwalkable_components);
        for (int i = 0; i < total_unwalkable_components; i++)
        {
            uf_unwalkable_parent[i] = i;
        }

        uf_walkable_parent.resize(total_walkable_regions);
        for (int i = 0; i < total_walkable_regions; i++)
        {
            uf_walkable_parent[i] = i;
        }

        int final_he_count = out_delaunator.triangles.size();
        out_delaunator.trianglesLen = final_he_count;
        out_edges_walkability.resize(final_he_count);

        for (int e = 0; e < final_he_count; e++)
        {
            int opp = out_delaunator.halfedges[e];
            int ta = e / 3;
            int wa = out_triangles_walkability[ta];

            if (opp >= 0)
            {
                int tb = opp / 3;
                int wb = out_triangles_walkability[tb];
                out_edges_walkability[e] = !(wa >= 0 && wb >= 0);

                if (e < opp)
                {
                    if (wa >= 0 && wb >= 0)
                    {
                        UnionSets(uf_unwalkable_parent, wa, wb);
                    }
                    else if (wa == -1 && wb == -1)
                    {
                        int ra = out_triangle_walkable_region_ids[ta];
                        int rb = out_triangle_walkable_region_ids[tb];
                        if (ra >= 0 && rb >= 0)
                        {
                            UnionSets(uf_walkable_parent, ra, rb);
                        }
                    }
                }
            }
            else
            {
                out_edges_walkability[e] = (wa == -1);
            }
        }

        unwalkable_remap.resize(total_unwalkable_components);
        for (int i = 0; i < total_unwalkable_components; i++)
        {
            unwalkable_remap[i] = -1;
        }

        walkable_remap.resize(total_walkable_regions);
        for (int i = 0; i < total_walkable_regions; i++)
        {
            walkable_remap[i] = -1;
        }

        int global_unwalkable_count = 0;
        int global_walkable_count = 0;
        int final_tri_count = final_he_count / 3;

        for (int t = 0; t < final_tri_count; t++)
        {
            int wa = out_triangles_walkability[t];
            if (wa >= 0)
            {
                int root = FindRoot(uf_unwalkable_parent, wa);
                int mapped = unwalkable_remap[root];
                if (mapped == -1)
                {
                    mapped = global_unwalkable_count;
                    unwalkable_remap[root] = mapped;
                    global_unwalkable_count++;
                }
                out_triangles_walkability[t] = mapped;
            }
            else
            {
                int ra = out_triangle_walkable_region_ids[t];
                if (ra >= 0)
                {
                    int root = FindRoot(uf_walkable_parent, ra);
                    int mapped = walkable_remap[root];
                    if (mapped == -1)
                    {
                        mapped = global_walkable_count;
                        walkable_remap[root] = mapped;
                        global_walkable_count++;
                    }
                    out_triangle_walkable_region_ids[t] = mapped;
                }
            }
        }

        out_unwalkable_components_count = global_unwalkable_count;

        int final_points_count = out_points.size();
        out_delaunator.coords.resize(final_points_count * 2);
        for (int i = 0; i < final_points_count; i++)
        {
            out_delaunator.coords[2 * i] = (double)out_points[i].x;
            out_delaunator.coords[2 * i + 1] = (double)out_points[i].y;
        }
    }

    void TiledFixedPointNavMeshBuilder::UpdateWalkabilityInPlace(
        Delaunator &out_delaunator,
        vector<int> &out_triangles_walkability,
        vector<bool> &out_edges_walkability,
        vector<int> &out_triangle_walkable_region_ids,
        int &out_unwalkable_components_count)
    {
        int total_tiles = tiles.size();
        int final_he_count = out_delaunator.trianglesLen;
        int final_tri_count = final_he_count / 3;
        if (total_tiles == 0 || final_tri_count == 0)
        {
            out_unwalkable_components_count = 0;
            return;
        }

        tile_unwalkable_bases.resize(total_tiles);
        tile_walkable_bases.resize(total_tiles);
        int total_unwalkable_components = 0;
        int total_walkable_regions = 0;
        for (int t = 0; t < total_tiles; t++)
        {
            tile_unwalkable_bases[t] = total_unwalkable_components;
            total_unwalkable_components += tiles[t].unwalkable_components_count;
            tile_walkable_bases[t] = total_walkable_regions;
            total_walkable_regions += tiles[t].walkable_regions_count;
        }

        int split_size = split_next_triangle.size();
        int max_chain_steps = final_tri_count + 4;
        for (int t = 0; t < total_tiles; t++)
        {
            int tri_base = tile_triangle_bases[t];
            int orig_tris = tile_original_triangle_counts[t];
            int u_base = tile_unwalkable_bases[t];
            int w_base = tile_walkable_bases[t];

            for (int local_tri = 0; local_tri < orig_tris; local_tri++)
            {
                int local_walk = tiles[t].triangles_walkability[local_tri];
                int local_reg = tiles[t].triangle_walkable_region_ids[local_tri];
                int global_walk = local_walk >= 0 ? (u_base + local_walk) : -1;
                int global_reg = local_reg >= 0 ? (w_base + local_reg) : -1;

                int cur = tri_base + local_tri;
                int chain_steps = 0;
                while (cur >= 0 && cur < final_tri_count && chain_steps < max_chain_steps)
                {
                    out_triangles_walkability[cur] = global_walk;
                    out_triangle_walkable_region_ids[cur] = global_reg;
                    cur = cur < split_size ? split_next_triangle[cur] : -1;
                    chain_steps++;
                }
                if (chain_steps >= max_chain_steps)
                {
                    Debug::log("TiledFixedPointNavMeshBuilder UpdateWalkabilityInPlace split chain step limit reached");
                }
            }
        }

        uf_unwalkable_parent.resize(total_unwalkable_components);
        for (int i = 0; i < total_unwalkable_components; i++)
        {
            uf_unwalkable_parent[i] = i;
        }

        uf_walkable_parent.resize(total_walkable_regions);
        for (int i = 0; i < total_walkable_regions; i++)
        {
            uf_walkable_parent[i] = i;
        }

        int seam_count = stitched_border_he_a.size();
        for (int s = 0; s < seam_count; s++)
        {
            int he_a = stitched_border_he_a[s];
            int he_b = stitched_border_he_b[s];
            int ta = he_a / 3;
            int tb = he_b / 3;
            int wa = out_triangles_walkability[ta];
            int wb = out_triangles_walkability[tb];

            if (wa >= 0 && wb >= 0)
            {
                UnionSets(uf_unwalkable_parent, wa, wb);
            }
            else if (wa == -1 && wb == -1)
            {
                int ra = out_triangle_walkable_region_ids[ta];
                int rb = out_triangle_walkable_region_ids[tb];
                if (ra >= 0 && rb >= 0)
                {
                    UnionSets(uf_walkable_parent, ra, rb);
                }
            }
        }

        unwalkable_remap.resize(total_unwalkable_components);
        for (int i = 0; i < total_unwalkable_components; i++)
        {
            unwalkable_remap[i] = -1;
        }

        walkable_remap.resize(total_walkable_regions);
        for (int i = 0; i < total_walkable_regions; i++)
        {
            walkable_remap[i] = -1;
        }

        int global_unwalkable_count = 0;
        int global_walkable_count = 0;

        for (int t = 0; t < final_tri_count; t++)
        {
            int wa = out_triangles_walkability[t];
            if (wa >= 0)
            {
                int root = FindRoot(uf_unwalkable_parent, wa);
                int mapped = unwalkable_remap[root];
                if (mapped == -1)
                {
                    mapped = global_unwalkable_count;
                    unwalkable_remap[root] = mapped;
                    global_unwalkable_count++;
                }
                out_triangles_walkability[t] = mapped;
            }
            else
            {
                int ra = out_triangle_walkable_region_ids[t];
                if (ra >= 0)
                {
                    int root = FindRoot(uf_walkable_parent, ra);
                    int mapped = walkable_remap[root];
                    if (mapped == -1)
                    {
                        mapped = global_walkable_count;
                        walkable_remap[root] = mapped;
                        global_walkable_count++;
                    }
                    out_triangle_walkable_region_ids[t] = mapped;
                }
            }
        }

        out_unwalkable_components_count = global_unwalkable_count;

        out_edges_walkability.resize(final_he_count);
        for (int e = 0; e < final_he_count; e++)
        {
            int opp = out_delaunator.halfedges[e];
            int ta = e / 3;
            int wa = out_triangles_walkability[ta];
            if (opp >= 0)
            {
                int tb = opp / 3;
                int wb = out_triangles_walkability[tb];
                out_edges_walkability[e] = !(wa >= 0 && wb >= 0);
            }
            else
            {
                out_edges_walkability[e] = (wa == -1);
            }
        }
    }

    int TiledFixedPointNavMeshBuilder::FindTriangleInTile(
        int tile_index,
        Float2 position,
        vector<float> &triangle_coords,
        vector<int> &triangles_walkability,
        bool filter_walkability,
        int required_walkability)
    {
        if (tile_index < 0 || tile_index >= (int)tiles.size())
        {
            return -1;
        }
        if (!tiles[tile_index].has_built || tiles[tile_index].triangulation_grid_search.resolution <= 0)
        {
            return -1;
        }

        float overlap_eps = 1.0e-3f;
        Aabb tb = tiles[tile_index].bounds;
        if (position.x + overlap_eps < tb.minX ||
            position.x - overlap_eps > tb.maxX ||
            position.y + overlap_eps < tb.minY ||
            position.y - overlap_eps > tb.maxY)
        {
            return -1;
        }

        int res = tiles[tile_index].triangulation_grid_search.resolution;
        int ix = FixedPointGridNavMeshBuilder::ClampInt(
            tiles[tile_index].triangulation_grid_search.GetGridIndexX(position),
            0,
            res - 1);
        int iy = FixedPointGridNavMeshBuilder::ClampInt(
            tiles[tile_index].triangulation_grid_search.GetGridIndexY(position),
            0,
            res - 1);

        int cell = ix * res + iy;
        if (cell < 0 || cell >= (int)tiles[tile_index].triangulation_grid_search.trianglesStart.size())
        {
            return -1;
        }

        int start = tiles[tile_index].triangulation_grid_search.trianglesStart[cell];
        int count = tiles[tile_index].triangulation_grid_search.trianglesCount[cell];
        bool use_slotted_ids = slotted_mesh_valid && tiles[tile_index].is_inserted_in_slots;
        int tri_base = use_slotted_ids ? 0 : tile_triangle_bases[tile_index];
        int slotted_ids_count = tiles[tile_index].global_triangle_ids.size();
        int coords_count = triangle_coords.size();
        int walk_count = triangles_walkability.size();
        int split_size = split_next_triangle.size();
        int max_chain_steps = walk_count + 4;

        for (int i = 0; i < count; i++)
        {
            int local_tri = tiles[tile_index].triangulation_grid_search.trianglesByCells[start + i];
            int cur = -1;
            if (use_slotted_ids)
            {
                if (local_tri >= 0 && local_tri < slotted_ids_count)
                {
                    cur = tiles[tile_index].global_triangle_ids[local_tri];
                }
            }
            else
            {
                cur = tri_base + local_tri;
            }
            int chain_steps = 0;
            while (cur >= 0 && cur < walk_count && chain_steps < max_chain_steps)
            {
                int w = triangles_walkability[cur];
                if (w != -2)
                {
                    bool walk_ok = true;
                    if (filter_walkability)
                    {
                        walk_ok = required_walkability == -1 ? (w == -1) : (w >= 0);
                    }

                    if (walk_ok)
                    {
                        int coord_base = cur * 6;
                        if (coord_base + 5 < coords_count)
                        {
                            Float2 p0 = Float2(triangle_coords[coord_base], triangle_coords[coord_base + 1]);
                            Float2 p1 = Float2(triangle_coords[coord_base + 2], triangle_coords[coord_base + 3]);
                            Float2 p2 = Float2(triangle_coords[coord_base + 4], triangle_coords[coord_base + 5]);
                            if (VectorUtils::PointInTriangle(position, p0, p1, p2))
                            {
                                return cur;
                            }
                        }
                    }
                }

                cur = cur < split_size ? split_next_triangle[cur] : -1;
                chain_steps++;
            }
            if (chain_steps >= max_chain_steps)
            {
                Debug::log("TiledFixedPointNavMeshBuilder FindTriangleInTile split chain step limit reached");
            }
        }

        return -1;
    }

    int TiledFixedPointNavMeshBuilder::FindTriangleForPoint(
        Float2 position,
        vector<float> &triangle_coords,
        vector<int> &triangles_walkability)
    {
        if (!has_grid || tiles.size() == 0 || tile_cols <= 0 || tile_rows <= 0)
        {
            return -1;
        }

        float tile_w_world = (float)(((double)bounds_width_fixed * inverse_coordinate_scale) / (double)tile_cols);
        float tile_h_world = (float)(((double)bounds_height_fixed * inverse_coordinate_scale) / (double)tile_rows);
        float inv_tile_w = tile_w_world > 0.0f ? (1.0f / tile_w_world) : 0.0f;
        float inv_tile_h = tile_h_world > 0.0f ? (1.0f / tile_h_world) : 0.0f;
        float overlap_eps = 1.0e-3f;

        int tx_primary = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.x - cached_world_bounds.minX) * inv_tile_w),
            0,
            tile_cols - 1);
        int ty_primary = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.y - cached_world_bounds.minY) * inv_tile_h),
            0,
            tile_rows - 1);

        int found = FindTriangleInTile(
            ty_primary * tile_cols + tx_primary,
            position,
            triangle_coords,
            triangles_walkability,
            false,
            0);
        if (found != -1)
        {
            return found;
        }

        int tx0 = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.x - overlap_eps - cached_world_bounds.minX) * inv_tile_w),
            0,
            tile_cols - 1);
        int tx1 = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.x + overlap_eps - cached_world_bounds.minX) * inv_tile_w),
            0,
            tile_cols - 1);
        int ty0 = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.y - overlap_eps - cached_world_bounds.minY) * inv_tile_h),
            0,
            tile_rows - 1);
        int ty1 = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.y + overlap_eps - cached_world_bounds.minY) * inv_tile_h),
            0,
            tile_rows - 1);

        int steps_x0 = 0;
        int max_x_steps = tile_cols + 4;
        while (tx0 > 0 && position.x - overlap_eps < tile_x_world[tx0] && steps_x0 < max_x_steps)
        {
            tx0--;
            steps_x0++;
        }
        if (steps_x0 >= max_x_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder FindTriangleForPoint tx0 step limit reached");
        }

        int steps_x1 = 0;
        while (tx1 + 1 < tile_cols && position.x + overlap_eps > tile_x_world[tx1 + 1] && steps_x1 < max_x_steps)
        {
            tx1++;
            steps_x1++;
        }
        if (steps_x1 >= max_x_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder FindTriangleForPoint tx1 step limit reached");
        }

        int steps_y0 = 0;
        int max_y_steps = tile_rows + 4;
        while (ty0 > 0 && position.y - overlap_eps < tile_y_world[ty0] && steps_y0 < max_y_steps)
        {
            ty0--;
            steps_y0++;
        }
        if (steps_y0 >= max_y_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder FindTriangleForPoint ty0 step limit reached");
        }

        int steps_y1 = 0;
        while (ty1 + 1 < tile_rows && position.y + overlap_eps > tile_y_world[ty1 + 1] && steps_y1 < max_y_steps)
        {
            ty1++;
            steps_y1++;
        }
        if (steps_y1 >= max_y_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder FindTriangleForPoint ty1 step limit reached");
        }

        for (int ty = ty0; ty <= ty1; ty++)
        {
            for (int tx = tx0; tx <= tx1; tx++)
            {
                if (!(tx == tx_primary && ty == ty_primary))
                {
                    found = FindTriangleInTile(
                        ty * tile_cols + tx,
                        position,
                        triangle_coords,
                        triangles_walkability,
                        false,
                        0);
                    if (found != -1)
                    {
                        return found;
                    }
                }
            }
        }

        return -1;
    }

    int TiledFixedPointNavMeshBuilder::FindWalkableTriangleForPoint(
        Float2 position,
        vector<float> &triangle_coords,
        vector<int> &triangles_walkability)
    {
        if (!has_grid || tiles.size() == 0 || tile_cols <= 0 || tile_rows <= 0)
        {
            return -1;
        }

        float tile_w_world = (float)(((double)bounds_width_fixed * inverse_coordinate_scale) / (double)tile_cols);
        float tile_h_world = (float)(((double)bounds_height_fixed * inverse_coordinate_scale) / (double)tile_rows);
        float inv_tile_w = tile_w_world > 0.0f ? (1.0f / tile_w_world) : 0.0f;
        float inv_tile_h = tile_h_world > 0.0f ? (1.0f / tile_h_world) : 0.0f;
        float overlap_eps = 1.0e-3f;

        int tx_primary = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.x - cached_world_bounds.minX) * inv_tile_w),
            0,
            tile_cols - 1);
        int ty_primary = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.y - cached_world_bounds.minY) * inv_tile_h),
            0,
            tile_rows - 1);

        int found = FindTriangleInTile(
            ty_primary * tile_cols + tx_primary,
            position,
            triangle_coords,
            triangles_walkability,
            true,
            -1);
        if (found != -1)
        {
            return found;
        }

        int tx0 = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.x - overlap_eps - cached_world_bounds.minX) * inv_tile_w),
            0,
            tile_cols - 1);
        int tx1 = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.x + overlap_eps - cached_world_bounds.minX) * inv_tile_w),
            0,
            tile_cols - 1);
        int ty0 = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.y - overlap_eps - cached_world_bounds.minY) * inv_tile_h),
            0,
            tile_rows - 1);
        int ty1 = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.y + overlap_eps - cached_world_bounds.minY) * inv_tile_h),
            0,
            tile_rows - 1);

        int steps_x0 = 0;
        int max_x_steps = tile_cols + 4;
        while (tx0 > 0 && position.x - overlap_eps < tile_x_world[tx0] && steps_x0 < max_x_steps)
        {
            tx0--;
            steps_x0++;
        }
        if (steps_x0 >= max_x_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder FindWalkableTriangleForPoint tx0 step limit reached");
        }

        int steps_x1 = 0;
        while (tx1 + 1 < tile_cols && position.x + overlap_eps > tile_x_world[tx1 + 1] && steps_x1 < max_x_steps)
        {
            tx1++;
            steps_x1++;
        }
        if (steps_x1 >= max_x_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder FindWalkableTriangleForPoint tx1 step limit reached");
        }

        int steps_y0 = 0;
        int max_y_steps = tile_rows + 4;
        while (ty0 > 0 && position.y - overlap_eps < tile_y_world[ty0] && steps_y0 < max_y_steps)
        {
            ty0--;
            steps_y0++;
        }
        if (steps_y0 >= max_y_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder FindWalkableTriangleForPoint ty0 step limit reached");
        }

        int steps_y1 = 0;
        while (ty1 + 1 < tile_rows && position.y + overlap_eps > tile_y_world[ty1 + 1] && steps_y1 < max_y_steps)
        {
            ty1++;
            steps_y1++;
        }
        if (steps_y1 >= max_y_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder FindWalkableTriangleForPoint ty1 step limit reached");
        }

        for (int ty = ty0; ty <= ty1; ty++)
        {
            for (int tx = tx0; tx <= tx1; tx++)
            {
                if (!(tx == tx_primary && ty == ty_primary))
                {
                    found = FindTriangleInTile(
                        ty * tile_cols + tx,
                        position,
                        triangle_coords,
                        triangles_walkability,
                        true,
                        -1);
                    if (found != -1)
                    {
                        return found;
                    }
                }
            }
        }

        return -1;
    }

    int TiledFixedPointNavMeshBuilder::FindUnwalkableTriangleForPoint(
        Float2 position,
        vector<float> &triangle_coords,
        vector<int> &triangles_walkability)
    {
        if (!has_grid || tiles.size() == 0 || tile_cols <= 0 || tile_rows <= 0)
        {
            return -1;
        }

        float tile_w_world = (float)(((double)bounds_width_fixed * inverse_coordinate_scale) / (double)tile_cols);
        float tile_h_world = (float)(((double)bounds_height_fixed * inverse_coordinate_scale) / (double)tile_rows);
        float inv_tile_w = tile_w_world > 0.0f ? (1.0f / tile_w_world) : 0.0f;
        float inv_tile_h = tile_h_world > 0.0f ? (1.0f / tile_h_world) : 0.0f;
        float overlap_eps = 1.0e-3f;

        int tx_primary = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.x - cached_world_bounds.minX) * inv_tile_w),
            0,
            tile_cols - 1);
        int ty_primary = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.y - cached_world_bounds.minY) * inv_tile_h),
            0,
            tile_rows - 1);

        int found = FindTriangleInTile(
            ty_primary * tile_cols + tx_primary,
            position,
            triangle_coords,
            triangles_walkability,
            true,
            0);
        if (found != -1)
        {
            return found;
        }

        int tx0 = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.x - overlap_eps - cached_world_bounds.minX) * inv_tile_w),
            0,
            tile_cols - 1);
        int tx1 = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.x + overlap_eps - cached_world_bounds.minX) * inv_tile_w),
            0,
            tile_cols - 1);
        int ty0 = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.y - overlap_eps - cached_world_bounds.minY) * inv_tile_h),
            0,
            tile_rows - 1);
        int ty1 = FixedPointGridNavMeshBuilder::ClampInt(
            MathUtils::floor((position.y + overlap_eps - cached_world_bounds.minY) * inv_tile_h),
            0,
            tile_rows - 1);

        int steps_x0 = 0;
        int max_x_steps = tile_cols + 4;
        while (tx0 > 0 && position.x - overlap_eps < tile_x_world[tx0] && steps_x0 < max_x_steps)
        {
            tx0--;
            steps_x0++;
        }
        if (steps_x0 >= max_x_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder FindUnwalkableTriangleForPoint tx0 step limit reached");
        }

        int steps_x1 = 0;
        while (tx1 + 1 < tile_cols && position.x + overlap_eps > tile_x_world[tx1 + 1] && steps_x1 < max_x_steps)
        {
            tx1++;
            steps_x1++;
        }
        if (steps_x1 >= max_x_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder FindUnwalkableTriangleForPoint tx1 step limit reached");
        }

        int steps_y0 = 0;
        int max_y_steps = tile_rows + 4;
        while (ty0 > 0 && position.y - overlap_eps < tile_y_world[ty0] && steps_y0 < max_y_steps)
        {
            ty0--;
            steps_y0++;
        }
        if (steps_y0 >= max_y_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder FindUnwalkableTriangleForPoint ty0 step limit reached");
        }

        int steps_y1 = 0;
        while (ty1 + 1 < tile_rows && position.y + overlap_eps > tile_y_world[ty1 + 1] && steps_y1 < max_y_steps)
        {
            ty1++;
            steps_y1++;
        }
        if (steps_y1 >= max_y_steps)
        {
            Debug::log("TiledFixedPointNavMeshBuilder FindUnwalkableTriangleForPoint ty1 step limit reached");
        }

        for (int ty = ty0; ty <= ty1; ty++)
        {
            for (int tx = tx0; tx <= tx1; tx++)
            {
                if (!(tx == tx_primary && ty == ty_primary))
                {
                    found = FindTriangleInTile(
                        ty * tile_cols + tx,
                        position,
                        triangle_coords,
                        triangles_walkability,
                        true,
                        0);
                    if (found != -1)
                    {
                        return found;
                    }
                }
            }
        }

        return -1;
    }

    void TiledFixedPointNavMeshBuilder::ClearSlottedState()
    {
        slotted_mesh_valid = false;
        last_build_was_incremental = false;
        active_points_count = 0;
        active_triangles_count = 0;
        active_walkable_triangles_count = 0;
        active_unwalkable_triangles_count = 0;
        active_shared_edge_pairs = 0;
        active_edges_count = 0;
        border_hash_live_count = 0;
        border_hash_tombstone_count = 0;
        free_vertex_slots.clear();
        vertex_ref_counts.clear();
        vertex_is_active.clear();
        vertex_is_border.clear();
        free_triangle_slots.clear();
        triangle_owner_tile.clear();
        triangle_local_walk.clear();
        triangle_local_reg.clear();
        seams.clear();
        he_to_seam_id.clear();
        he_to_seam_pos.clear();
        he_to_seam_side.clear();
        global_unwalkable_slot_claimed_stamp.clear();
        current_comp_claim_stamp = 0;
        global_unwalkable_slot_capacity = 0;
        free_unwalkable_comp_slots.clear();
        global_walkable_slot_claimed_stamp.clear();
        current_region_claim_stamp = 0;
        global_walkable_slot_capacity = 0;
        free_walkable_region_slots.clear();
        last_removed_triangles.clear();
        last_added_triangles.clear();
        removed_tri_marks.clear();
        added_tri_marks.clear();
        current_delta_mark = 0;
        streaming_shift_pending = false;
        streaming_scale_changed = false;
        streaming_old_to_new_tile.clear();
        streaming_old_tile_reused.clear();
        evicted_vertex_ids.clear();
        evicted_triangle_ids.clear();
        border_vertex_hash_table.clear();
        int tiles_count = tiles.size();
        for (int t = 0; t < tiles_count; t++)
        {
            tiles[t].is_inserted_in_slots = false;
            tiles[t].global_vertex_ids.clear();
            tiles[t].global_triangle_ids.clear();
            tiles[t].extra_split_triangle_ids.clear();
            tiles[t].extra_split_local_walk.clear();
            tiles[t].extra_split_local_reg.clear();
            tiles[t].mapped_unwalkable_ids.clear();
            tiles[t].mapped_walkable_ids.clear();
        }
    }

    void TiledFixedPointNavMeshBuilder::BeginDeltaTracking()
    {
        last_removed_triangles.clear();
        last_added_triangles.clear();
        current_delta_mark++;
        if (current_delta_mark <= 0 || current_delta_mark > 2000000000)
        {
            current_delta_mark = 1;
            int r_count = removed_tri_marks.size();
            for (int i = 0; i < r_count; i++)
            {
                removed_tri_marks[i] = 0;
            }
            int a_count = added_tri_marks.size();
            for (int i = 0; i < a_count; i++)
            {
                added_tri_marks[i] = 0;
            }
        }
    }

    void TiledFixedPointNavMeshBuilder::MarkTriangleRemoved(int tri)
    {
        if (tri >= 0)
        {
            if (tri >= (int)removed_tri_marks.size())
            {
                removed_tri_marks.resize(tri + 1, 0);
            }
            if (removed_tri_marks[tri] != current_delta_mark)
            {
                removed_tri_marks[tri] = current_delta_mark;
                last_removed_triangles.push_back(tri);
            }
        }
    }

    void TiledFixedPointNavMeshBuilder::MarkTriangleAdded(int tri)
    {
        if (tri >= 0)
        {
            if (tri >= (int)added_tri_marks.size())
            {
                added_tri_marks.resize(tri + 1, 0);
            }
            if (added_tri_marks[tri] != current_delta_mark)
            {
                added_tri_marks[tri] = current_delta_mark;
                last_added_triangles.push_back(tri);
            }
        }
    }

    void TiledFixedPointNavMeshBuilder::RehashBorderVertexTable(int min_capacity)
    {
        const int max_table_size = 1 << 23;
        int needed = border_hash_live_count * 2 + 16;
        if (min_capacity > needed)
        {
            needed = min_capacity;
        }
        if (needed > max_table_size)
        {
            needed = max_table_size;
        }
        int new_size = 64;
        int steps = 0;
        while (new_size < needed && new_size < max_table_size && steps < 32)
        {
            new_size = new_size * 2;
            steps++;
        }
        if (steps >= 32)
        {
            Debug::log("TiledFixedPointNavMeshBuilder RehashBorderVertexTable step limit reached");
        }

        border_vertex_hash_table.resize(new_size);
        for (int i = 0; i < new_size; i++)
        {
            border_vertex_hash_table[i] = -1;
        }
        border_hash_live_count = 0;
        border_hash_tombstone_count = 0;

        int mask = new_size - 1;
        int v_count = vertex_is_active.size();
        for (int v = 0; v < v_count; v++)
        {
            if (vertex_is_active[v] != 0 && vertex_is_border[v] != 0)
            {
                int64_t gfx = global_vertex_fixed_x[v];
                int64_t gfy = global_vertex_fixed_y[v];
                int slot = (int)(FixedPointGridNavMeshBuilder::HashVertexKey(gfx, gfy) & (uint64_t)mask);
                int probe_steps = 0;
                bool inserted = false;
                while (probe_steps < new_size)
                {
                    if (border_vertex_hash_table[slot] == -1)
                    {
                        border_vertex_hash_table[slot] = v;
                        border_hash_live_count++;
                        inserted = true;
                        break;
                    }
                    slot = (slot + 1) & mask;
                    probe_steps++;
                }
                if (!inserted)
                {
                    Debug::log("TiledFixedPointNavMeshBuilder RehashBorderVertexTable insert limit reached");
                }
            }
        }
    }

    int TiledFixedPointNavMeshBuilder::AcquireBorderVertexSlot(
        int64_t gfx,
        int64_t gfy,
        Delaunator &out_delaunator,
        vector<Float2> &out_points)
    {
        if (border_vertex_hash_table.size() == 0)
        {
            RehashBorderVertexTable(64);
        }

        int table_size = border_vertex_hash_table.size();
        int table_mask = table_size - 1;
        int slot = (int)(FixedPointGridNavMeshBuilder::HashVertexKey(gfx, gfy) & (uint64_t)table_mask);
        int first_tombstone = -1;
        int probe_steps = 0;

        while (probe_steps < table_size)
        {
            int existing = border_vertex_hash_table[slot];
            if (existing == -1)
            {
                break;
            }
            if (existing == -2)
            {
                if (first_tombstone == -1)
                {
                    first_tombstone = slot;
                }
            }
            else if (global_vertex_fixed_x[existing] == gfx && global_vertex_fixed_y[existing] == gfy)
            {
                vertex_ref_counts[existing]++;
                return existing;
            }
            slot = (slot + 1) & table_mask;
            probe_steps++;
        }

        if ((border_hash_live_count + border_hash_tombstone_count + 1) * 10 >= table_size * 7)
        {
            int next_cap = table_size;
            if (border_hash_live_count * 2 + 16 >= table_size && table_size < (1 << 23))
            {
                next_cap = table_size * 2;
            }
            RehashBorderVertexTable(next_cap);
            table_size = border_vertex_hash_table.size();
            table_mask = table_size - 1;
            slot = (int)(FixedPointGridNavMeshBuilder::HashVertexKey(gfx, gfy) & (uint64_t)table_mask);
            first_tombstone = -1;
            probe_steps = 0;
            while (probe_steps < table_size)
            {
                int existing = border_vertex_hash_table[slot];
                if (existing == -1)
                {
                    break;
                }
                if (global_vertex_fixed_x[existing] == gfx && global_vertex_fixed_y[existing] == gfy)
                {
                    vertex_ref_counts[existing]++;
                    return existing;
                }
                slot = (slot + 1) & table_mask;
                probe_steps++;
            }
        }

        int v = -1;
        double base_ox = streaming_enabled ? slotted_anchor_origin_x : origin_x;
        double base_oy = streaming_enabled ? slotted_anchor_origin_y : origin_y;
        float wx = (float)(base_ox + (double)gfx * inverse_coordinate_scale);
        float wy = (float)(base_oy + (double)gfy * inverse_coordinate_scale);

        if (free_vertex_slots.size() > 0)
        {
            v = free_vertex_slots.back();
            free_vertex_slots.pop_back();
            global_vertex_fixed_x[v] = gfx;
            global_vertex_fixed_y[v] = gfy;
            out_points[v] = Float2(wx, wy);
            out_delaunator.coords[2 * v] = (double)wx;
            out_delaunator.coords[2 * v + 1] = (double)wy;
            vertex_ref_counts[v] = 1;
            vertex_is_active[v] = 1;
            vertex_is_border[v] = 1;
        }
        else
        {
            v = out_points.size();
            global_vertex_fixed_x.push_back(gfx);
            global_vertex_fixed_y.push_back(gfy);
            out_points.push_back(Float2(wx, wy));
            out_delaunator.coords.push_back((double)wx);
            out_delaunator.coords.push_back((double)wy);
            vertex_ref_counts.push_back(1);
            vertex_is_active.push_back(1);
            vertex_is_border.push_back(1);
        }
        active_points_count++;

        int insert_slot = first_tombstone != -1 ? first_tombstone : slot;
        if (first_tombstone != -1)
        {
            border_hash_tombstone_count--;
        }
        if (insert_slot >= 0 && insert_slot < table_size)
        {
            border_vertex_hash_table[insert_slot] = v;
            border_hash_live_count++;
        }
        else
        {
            Debug::log("TiledFixedPointNavMeshBuilder AcquireBorderVertexSlot invalid insert slot");
        }
        return v;
    }

    int TiledFixedPointNavMeshBuilder::AllocateInteriorVertexSlot(
        int64_t gfx,
        int64_t gfy,
        Delaunator &out_delaunator,
        vector<Float2> &out_points)
    {
        double base_ox = streaming_enabled ? slotted_anchor_origin_x : origin_x;
        double base_oy = streaming_enabled ? slotted_anchor_origin_y : origin_y;
        float wx = (float)(base_ox + (double)gfx * inverse_coordinate_scale);
        float wy = (float)(base_oy + (double)gfy * inverse_coordinate_scale);
        int v = -1;

        if (free_vertex_slots.size() > 0)
        {
            v = free_vertex_slots.back();
            free_vertex_slots.pop_back();
            global_vertex_fixed_x[v] = gfx;
            global_vertex_fixed_y[v] = gfy;
            out_points[v] = Float2(wx, wy);
            out_delaunator.coords[2 * v] = (double)wx;
            out_delaunator.coords[2 * v + 1] = (double)wy;
            vertex_ref_counts[v] = 1;
            vertex_is_active[v] = 1;
            vertex_is_border[v] = 0;
        }
        else
        {
            v = out_points.size();
            global_vertex_fixed_x.push_back(gfx);
            global_vertex_fixed_y.push_back(gfy);
            out_points.push_back(Float2(wx, wy));
            out_delaunator.coords.push_back((double)wx);
            out_delaunator.coords.push_back((double)wy);
            vertex_ref_counts.push_back(1);
            vertex_is_active.push_back(1);
            vertex_is_border.push_back(0);
        }
        active_points_count++;
        return v;
    }

    void TiledFixedPointNavMeshBuilder::ReleaseVertexSlot(int v)
    {
        if (v < 0 || v >= (int)vertex_ref_counts.size())
        {
            return;
        }
        if (vertex_is_active[v] == 0)
        {
            return;
        }
        vertex_ref_counts[v]--;
        if (vertex_ref_counts[v] <= 0)
        {
            vertex_ref_counts[v] = 0;
            vertex_is_active[v] = 0;
            if (vertex_is_border[v] != 0)
            {
                int table_size = border_vertex_hash_table.size();
                if (table_size > 0)
                {
                    int table_mask = table_size - 1;
                    int64_t gfx = global_vertex_fixed_x[v];
                    int64_t gfy = global_vertex_fixed_y[v];
                    int slot = (int)(FixedPointGridNavMeshBuilder::HashVertexKey(gfx, gfy) & (uint64_t)table_mask);
                    int probe_steps = 0;
                    while (probe_steps < table_size)
                    {
                        int existing = border_vertex_hash_table[slot];
                        if (existing == -1)
                        {
                            break;
                        }
                        if (existing == v)
                        {
                            border_vertex_hash_table[slot] = -2;
                            border_hash_live_count--;
                            border_hash_tombstone_count++;
                            break;
                        }
                        slot = (slot + 1) & table_mask;
                        probe_steps++;
                    }
                    if (probe_steps >= table_size)
                    {
                        Debug::log("TiledFixedPointNavMeshBuilder ReleaseVertexSlot hash probe limit reached");
                    }
                }
                vertex_is_border[v] = 0;
            }
            free_vertex_slots.push_back(v);
            active_points_count--;
        }
    }

    int TiledFixedPointNavMeshBuilder::AllocateTriangleSlot(
        Delaunator &out_delaunator,
        vector<int> &out_triangles_walkability,
        vector<bool> &out_edges_walkability,
        vector<int> &out_triangle_walkable_region_ids,
        vector<float> &out_triangle_coords,
        vector<Float2> &out_triangle_centroids)
    {
        int tri = -1;
        if (free_triangle_slots.size() > 0)
        {
            tri = free_triangle_slots.back();
            free_triangle_slots.pop_back();
            int e0 = tri * 3;
            out_delaunator.triangles[e0] = -1;
            out_delaunator.triangles[e0 + 1] = -1;
            out_delaunator.triangles[e0 + 2] = -1;
            out_delaunator.halfedges[e0] = -1;
            out_delaunator.halfedges[e0 + 1] = -1;
            out_delaunator.halfedges[e0 + 2] = -1;
            out_edges_walkability[e0] = false;
            out_edges_walkability[e0 + 1] = false;
            out_edges_walkability[e0 + 2] = false;
            he_to_border_entry[e0] = -1;
            he_to_border_entry[e0 + 1] = -1;
            he_to_border_entry[e0 + 2] = -1;
            he_to_seam_id[e0] = -1;
            he_to_seam_id[e0 + 1] = -1;
            he_to_seam_id[e0 + 2] = -1;
            he_to_seam_pos[e0] = -1;
            he_to_seam_pos[e0 + 1] = -1;
            he_to_seam_pos[e0 + 2] = -1;
            he_to_seam_side[e0] = -1;
            he_to_seam_side[e0 + 1] = -1;
            he_to_seam_side[e0 + 2] = -1;
            out_triangles_walkability[tri] = -2;
            out_triangle_walkable_region_ids[tri] = -1;
            triangle_owner_tile[tri] = -1;
            triangle_local_walk[tri] = -1;
            triangle_local_reg[tri] = -1;
            split_next_triangle[tri] = -1;
        }
        else
        {
            tri = out_triangles_walkability.size();
            out_delaunator.triangles.push_back(-1);
            out_delaunator.triangles.push_back(-1);
            out_delaunator.triangles.push_back(-1);
            out_delaunator.halfedges.push_back(-1);
            out_delaunator.halfedges.push_back(-1);
            out_delaunator.halfedges.push_back(-1);
            out_edges_walkability.push_back(false);
            out_edges_walkability.push_back(false);
            out_edges_walkability.push_back(false);
            he_to_border_entry.push_back(-1);
            he_to_border_entry.push_back(-1);
            he_to_border_entry.push_back(-1);
            he_to_seam_id.push_back(-1);
            he_to_seam_id.push_back(-1);
            he_to_seam_id.push_back(-1);
            he_to_seam_pos.push_back(-1);
            he_to_seam_pos.push_back(-1);
            he_to_seam_pos.push_back(-1);
            he_to_seam_side.push_back(-1);
            he_to_seam_side.push_back(-1);
            he_to_seam_side.push_back(-1);
            out_triangles_walkability.push_back(-2);
            out_triangle_walkable_region_ids.push_back(-1);
            out_triangle_coords.push_back(0.0f);
            out_triangle_coords.push_back(0.0f);
            out_triangle_coords.push_back(0.0f);
            out_triangle_coords.push_back(0.0f);
            out_triangle_coords.push_back(0.0f);
            out_triangle_coords.push_back(0.0f);
            out_triangle_centroids.push_back(Float2(0.0f, 0.0f));
            triangle_owner_tile.push_back(-1);
            triangle_local_walk.push_back(-1);
            triangle_local_reg.push_back(-1);
            split_next_triangle.push_back(-1);
            removed_tri_marks.push_back(0);
            added_tri_marks.push_back(0);
            out_delaunator.trianglesLen = out_delaunator.triangles.size();
        }
        active_triangles_count++;
        return tri;
    }

    void TiledFixedPointNavMeshBuilder::WriteTriangleGeometry(
        int tri,
        int p0,
        int p1,
        int p2,
        vector<Float2> &out_points,
        Delaunator &out_delaunator,
        vector<float> &out_triangle_coords,
        vector<Float2> &out_triangle_centroids)
    {
        int e0 = tri * 3;
        out_delaunator.triangles[e0] = p0;
        out_delaunator.triangles[e0 + 1] = p1;
        out_delaunator.triangles[e0 + 2] = p2;
        Float2 v0 = out_points[p0];
        Float2 v1 = out_points[p1];
        Float2 v2 = out_points[p2];
        int c0 = tri * 6;
        out_triangle_coords[c0] = v0.x;
        out_triangle_coords[c0 + 1] = v0.y;
        out_triangle_coords[c0 + 2] = v1.x;
        out_triangle_coords[c0 + 3] = v1.y;
        out_triangle_coords[c0 + 4] = v2.x;
        out_triangle_coords[c0 + 5] = v2.y;
        out_triangle_centroids[tri] = Float2(
            (v0.x + v1.x + v2.x) / 3.0f,
            (v0.y + v1.y + v2.y) / 3.0f);
    }

    void TiledFixedPointNavMeshBuilder::FreeTriangleSlot(
        int tri,
        Delaunator &out_delaunator,
        vector<int> &out_triangles_walkability,
        vector<bool> &out_edges_walkability,
        vector<int> &out_triangle_walkable_region_ids)
    {
        if (tri < 0 || tri >= (int)out_triangles_walkability.size())
        {
            return;
        }
        int old_w = out_triangles_walkability[tri];
        if (old_w == -2)
        {
            return;
        }
        if (old_w == -1)
        {
            active_walkable_triangles_count--;
        }
        else if (old_w >= 0)
        {
            active_unwalkable_triangles_count--;
        }

        MarkTriangleRemoved(tri);

        int e0 = tri * 3;
        for (int k = 0; k < 3; k++)
        {
            int e = e0 + k;
            int opp = out_delaunator.halfedges[e];
            if (opp >= 0)
            {
                if (opp > e)
                {
                    active_shared_edge_pairs--;
                }
                else
                {
                    int opp_tri = opp / 3;
                    if (out_triangles_walkability[opp_tri] == -2)
                    {
                        // Partner already freed; pair count was already decremented.
                    }
                    else
                    {
                        out_delaunator.halfedges[opp] = -1;
                        active_shared_edge_pairs--;
                    }
                }
            }
            out_delaunator.triangles[e] = -1;
            out_delaunator.halfedges[e] = -1;
            out_edges_walkability[e] = false;
            he_to_border_entry[e] = -1;
            he_to_seam_id[e] = -1;
            he_to_seam_pos[e] = -1;
            he_to_seam_side[e] = -1;
        }

        out_triangles_walkability[tri] = -2;
        out_triangle_walkable_region_ids[tri] = -1;
        triangle_owner_tile[tri] = -1;
        triangle_local_walk[tri] = -1;
        triangle_local_reg[tri] = -1;
        split_next_triangle[tri] = -1;
        free_triangle_slots.push_back(tri);
        active_triangles_count--;
    }

    void TiledFixedPointNavMeshBuilder::UnstitchSeam(
        int seam_index,
        Delaunator &out_delaunator,
        vector<int> &out_triangles_walkability,
        bool save_edges,
        vector<int> &out_saved_he_a,
        vector<int> &out_saved_he_b)
    {
        if (seam_index < 0 || seam_index >= (int)seams.size())
        {
            return;
        }
        int count = seams[seam_index].he_a.size();
        if (save_edges)
        {
            out_saved_he_a.clear();
            out_saved_he_b.clear();
            out_saved_he_a.reserve(count);
            out_saved_he_b.reserve(count);
        }
        for (int k = 0; k < count; k++)
        {
            int ha = seams[seam_index].he_a[k];
            int hb = seams[seam_index].he_b[k];
            if (save_edges)
            {
                out_saved_he_a.push_back(ha);
                out_saved_he_b.push_back(hb);
            }
            if (ha >= 0 && ha < out_delaunator.trianglesLen)
            {
                if (out_delaunator.halfedges[ha] == hb)
                {
                    active_shared_edge_pairs--;
                }
                out_delaunator.halfedges[ha] = -1;
                he_to_seam_id[ha] = -1;
                he_to_seam_pos[ha] = -1;
                he_to_seam_side[ha] = -1;
                int ta = ha / 3;
                if (out_triangles_walkability[ta] != -2)
                {
                    MarkTriangleRemoved(ta);
                    MarkTriangleAdded(ta);
                }
            }
            if (hb >= 0 && hb < out_delaunator.trianglesLen)
            {
                out_delaunator.halfedges[hb] = -1;
                he_to_seam_id[hb] = -1;
                he_to_seam_pos[hb] = -1;
                he_to_seam_side[hb] = -1;
                int tb = hb / 3;
                if (out_triangles_walkability[tb] != -2)
                {
                    MarkTriangleRemoved(tb);
                    MarkTriangleAdded(tb);
                }
            }
        }
    }

    void TiledFixedPointNavMeshBuilder::RetireTileSlots(
        int tile_index,
        Delaunator &out_delaunator,
        vector<int> &out_triangles_walkability,
        vector<bool> &out_edges_walkability,
        vector<int> &out_triangle_walkable_region_ids)
    {
        if (!tiles[tile_index].is_inserted_in_slots)
        {
            return;
        }
        int tri_count = tiles[tile_index].global_triangle_ids.size();
        for (int i = 0; i < tri_count; i++)
        {
            FreeTriangleSlot(
                tiles[tile_index].global_triangle_ids[i],
                out_delaunator,
                out_triangles_walkability,
                out_edges_walkability,
                out_triangle_walkable_region_ids);
        }
        int extra_count = tiles[tile_index].extra_split_triangle_ids.size();
        for (int i = 0; i < extra_count; i++)
        {
            FreeTriangleSlot(
                tiles[tile_index].extra_split_triangle_ids[i],
                out_delaunator,
                out_triangles_walkability,
                out_edges_walkability,
                out_triangle_walkable_region_ids);
        }
        int v_count = tiles[tile_index].global_vertex_ids.size();
        for (int i = 0; i < v_count; i++)
        {
            ReleaseVertexSlot(tiles[tile_index].global_vertex_ids[i]);
        }
        tiles[tile_index].global_triangle_ids.clear();
        tiles[tile_index].extra_split_triangle_ids.clear();
        tiles[tile_index].extra_split_local_walk.clear();
        tiles[tile_index].extra_split_local_reg.clear();
        tiles[tile_index].global_vertex_ids.clear();
        tiles[tile_index].mapped_unwalkable_ids.clear();
        tiles[tile_index].mapped_walkable_ids.clear();
        tiles[tile_index].is_inserted_in_slots = false;
    }

    void TiledFixedPointNavMeshBuilder::InsertTileSlots(
        int tile_index,
        Delaunator &out_delaunator,
        vector<Float2> &out_points,
        vector<int> &out_triangles_walkability,
        vector<bool> &out_edges_walkability,
        vector<int> &out_triangle_walkable_region_ids,
        vector<float> &out_triangle_coords,
        vector<Float2> &out_triangle_centroids)
    {
        int pts_count = tiles[tile_index].points.size();
        tiles[tile_index].global_vertex_ids.resize(pts_count);
        int64_t fw = tiles[tile_index].fixed_width;
        int64_t fh = tiles[tile_index].fixed_height;
        int64_t ox = tiles[tile_index].fixed_origin_x;
        int64_t oy = tiles[tile_index].fixed_origin_y;
        if (streaming_enabled)
        {
            ox = (int64_t)(tiles[tile_index].world_tile_x - slotted_anchor_world_tile_x) * fw;
            oy = (int64_t)(tiles[tile_index].world_tile_y - slotted_anchor_world_tile_y) * fh;
        }

        for (int v = 0; v < pts_count; v++)
        {
            int64_t lx = tiles[tile_index].fixed_x[v];
            int64_t ly = tiles[tile_index].fixed_y[v];
            int64_t gfx = ox + lx;
            int64_t gfy = oy + ly;
            if (lx > 0 && lx < fw && ly > 0 && ly < fh)
            {
                tiles[tile_index].global_vertex_ids[v] = AllocateInteriorVertexSlot(
                    gfx,
                    gfy,
                    out_delaunator,
                    out_points);
            }
            else
            {
                tiles[tile_index].global_vertex_ids[v] = AcquireBorderVertexSlot(
                    gfx,
                    gfy,
                    out_delaunator,
                    out_points);
            }
        }

        int tile_he_count = tiles[tile_index].delaunator.trianglesLen;
        int tile_tri_count = tile_he_count / 3;
        tiles[tile_index].global_triangle_ids.resize(tile_tri_count);
        tiles[tile_index].extra_split_triangle_ids.clear();
        tiles[tile_index].extra_split_local_walk.clear();
        tiles[tile_index].extra_split_local_reg.clear();

        for (int local_tri = 0; local_tri < tile_tri_count; local_tri++)
        {
            int gtri = AllocateTriangleSlot(
                out_delaunator,
                out_triangles_walkability,
                out_edges_walkability,
                out_triangle_walkable_region_ids,
                out_triangle_coords,
                out_triangle_centroids);
            tiles[tile_index].global_triangle_ids[local_tri] = gtri;
            int le0 = local_tri * 3;
            int gp0 = tiles[tile_index].global_vertex_ids[tiles[tile_index].delaunator.triangles[le0]];
            int gp1 = tiles[tile_index].global_vertex_ids[tiles[tile_index].delaunator.triangles[le0 + 1]];
            int gp2 = tiles[tile_index].global_vertex_ids[tiles[tile_index].delaunator.triangles[le0 + 2]];
            WriteTriangleGeometry(
                gtri,
                gp0,
                gp1,
                gp2,
                out_points,
                out_delaunator,
                out_triangle_coords,
                out_triangle_centroids);
            int local_walk = tiles[tile_index].triangles_walkability[local_tri];
            int local_reg = tiles[tile_index].triangle_walkable_region_ids[local_tri];
            triangle_owner_tile[gtri] = tile_index;
            triangle_local_walk[gtri] = local_walk;
            triangle_local_reg[gtri] = local_reg;
            out_triangles_walkability[gtri] = local_walk >= 0 ? 0 : -1;
            out_triangle_walkable_region_ids[gtri] = local_reg >= 0 ? 0 : -1;
            if (local_walk >= 0)
            {
                active_unwalkable_triangles_count++;
            }
            else
            {
                active_walkable_triangles_count++;
            }
            MarkTriangleAdded(gtri);
        }

        for (int local_tri = 0; local_tri < tile_tri_count; local_tri++)
        {
            int gtri = tiles[tile_index].global_triangle_ids[local_tri];
            int ge0 = gtri * 3;
            int le0 = local_tri * 3;
            for (int k = 0; k < 3; k++)
            {
                int le = le0 + k;
                int local_opp = tiles[tile_index].delaunator.halfedges[le];
                if (local_opp >= 0)
                {
                    int global_opp = tiles[tile_index].global_triangle_ids[local_opp / 3] * 3 + (local_opp % 3);
                    out_delaunator.halfedges[ge0 + k] = global_opp;
                    if (local_opp > le)
                    {
                        active_shared_edge_pairs++;
                    }
                }
                else
                {
                    out_delaunator.halfedges[ge0 + k] = -1;
                }
            }
        }

        tiles[tile_index].is_inserted_in_slots = true;
    }

    void TiledFixedPointNavMeshBuilder::SplitBorderTriangleAtVertexSlotted(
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
        int &out_he_vsplit_w)
    {
        int t = border_he / 3;
        int e0 = border_he;
        int e1 = (e0 % 3 == 2) ? (e0 - 2) : (e0 + 1);
        int e2 = (e0 % 3 == 0) ? (e0 + 2) : (e0 - 1);

        int u = out_delaunator.triangles[e0];
        int w = out_delaunator.triangles[e1];
        int r = out_delaunator.triangles[e2];
        int opp1 = out_delaunator.halfedges[e1];
        int old_e1_border_entry = he_to_border_entry[e1];
        int old_e1_seam_id = he_to_seam_id[e1];
        int old_e1_seam_pos = he_to_seam_pos[e1];
        int old_e1_seam_side = he_to_seam_side[e1];
        int owner = triangle_owner_tile[t];
        int local_walk = triangle_local_walk[t];
        int local_reg = triangle_local_reg[t];
        int cur_walk = out_triangles_walkability[t];
        int cur_reg = out_triangle_walkable_region_ids[t];

        MarkTriangleRemoved(t);
        MarkTriangleAdded(t);
        if (opp1 >= 0)
        {
            int opp_tri = opp1 / 3;
            MarkTriangleRemoved(opp_tri);
            MarkTriangleAdded(opp_tri);
        }

        int new_tri = AllocateTriangleSlot(
            out_delaunator,
            out_triangles_walkability,
            out_edges_walkability,
            out_triangle_walkable_region_ids,
            out_triangle_coords,
            out_triangle_centroids);

        int base_new = new_tri * 3;
        int n0 = base_new;
        int n1 = base_new + 1;
        int n2 = base_new + 2;

        WriteTriangleGeometry(
            new_tri,
            v_split,
            w,
            r,
            out_points,
            out_delaunator,
            out_triangle_coords,
            out_triangle_centroids);

        int t_e0 = t * 3;
        int t_p0 = (e0 == t_e0) ? u : ((e1 == t_e0) ? v_split : r);
        int t_p1 = (e0 == t_e0 + 1) ? u : ((e1 == t_e0 + 1) ? v_split : r);
        int t_p2 = (e0 == t_e0 + 2) ? u : ((e1 == t_e0 + 2) ? v_split : r);
        WriteTriangleGeometry(
            t,
            t_p0,
            t_p1,
            t_p2,
            out_points,
            out_delaunator,
            out_triangle_coords,
            out_triangle_centroids);

        out_delaunator.halfedges[n0] = -1;
        out_delaunator.halfedges[n1] = opp1;
        out_delaunator.halfedges[n2] = e1;
        out_delaunator.halfedges[e0] = -1;
        out_delaunator.halfedges[e1] = n2;
        active_shared_edge_pairs++;

        if (opp1 >= 0)
        {
            out_delaunator.halfedges[opp1] = n1;
        }

        if (old_e1_border_entry != -1)
        {
            stitch_border_entries[old_e1_border_entry].halfedge = n1;
            he_to_border_entry[n1] = old_e1_border_entry;
            he_to_border_entry[e1] = -1;
        }

        if (old_e1_seam_id != -1)
        {
            if (old_e1_seam_side == 0)
            {
                seams[old_e1_seam_id].he_a[old_e1_seam_pos] = n1;
            }
            else
            {
                seams[old_e1_seam_id].he_b[old_e1_seam_pos] = n1;
            }
            he_to_seam_id[n1] = old_e1_seam_id;
            he_to_seam_pos[n1] = old_e1_seam_pos;
            he_to_seam_side[n1] = old_e1_seam_side;
            he_to_seam_id[e1] = -1;
            he_to_seam_pos[e1] = -1;
            he_to_seam_side[e1] = -1;
        }

        split_next_triangle[new_tri] = split_next_triangle[t];
        split_next_triangle[t] = new_tri;

        out_triangles_walkability[new_tri] = cur_walk;
        out_triangle_walkable_region_ids[new_tri] = cur_reg;
        triangle_owner_tile[new_tri] = owner;
        triangle_local_walk[new_tri] = local_walk;
        triangle_local_reg[new_tri] = local_reg;
        if (cur_walk >= 0)
        {
            active_unwalkable_triangles_count++;
        }
        else if (cur_walk == -1)
        {
            active_walkable_triangles_count++;
        }

        if (owner >= 0 && owner < (int)tiles.size())
        {
            tiles[owner].extra_split_triangle_ids.push_back(new_tri);
            tiles[owner].extra_split_local_walk.push_back(local_walk);
            tiles[owner].extra_split_local_reg.push_back(local_reg);
            vertex_ref_counts[v_split]++;
            tiles[owner].global_vertex_ids.push_back(v_split);
        }

        MarkTriangleAdded(new_tri);

        out_he_u_vsplit = e0;
        out_he_vsplit_w = n0;
    }

    void TiledFixedPointNavMeshBuilder::CollectLiveBorderEdgesForTileSide(
        int tile_index,
        int side,
        Delaunator &out_delaunator,
        vector<NavMeshTileBorderEdge> &out_entries)
    {
        out_entries.clear();
        int64_t fw = tiles[tile_index].fixed_width;
        int64_t fh = tiles[tile_index].fixed_height;
        int64_t ox = tiles[tile_index].fixed_origin_x;
        int64_t oy = tiles[tile_index].fixed_origin_y;
        if (streaming_enabled)
        {
            ox = (int64_t)(tiles[tile_index].world_tile_x - slotted_anchor_world_tile_x) * fw;
            oy = (int64_t)(tiles[tile_index].world_tile_y - slotted_anchor_world_tile_y) * fh;
        }
        int64_t target_x_left = ox;
        int64_t target_x_right = ox + fw;
        int64_t target_y_bottom = oy;
        int64_t target_y_top = oy + fh;

        int base_tris_count = tiles[tile_index].global_triangle_ids.size();
        int extra_tris_count = tiles[tile_index].extra_split_triangle_ids.size();
        int total_tile_tris = base_tris_count + extra_tris_count;

        for (int ti = 0; ti < total_tile_tris; ti++)
        {
            int tri = ti < base_tris_count
                ? tiles[tile_index].global_triangle_ids[ti]
                : tiles[tile_index].extra_split_triangle_ids[ti - base_tris_count];
            int e0 = tri * 3;
            for (int k = 0; k < 3; k++)
            {
                int e = e0 + k;
                if (out_delaunator.halfedges[e] == -1)
                {
                    int p = out_delaunator.triangles[e];
                    int q = out_delaunator.triangles[Delaunator::NextHalfedge(e)];
                    if (p >= 0 && q >= 0)
                    {
                        int64_t px = global_vertex_fixed_x[p];
                        int64_t py = global_vertex_fixed_y[p];
                        int64_t qx = global_vertex_fixed_x[q];
                        int64_t qy = global_vertex_fixed_y[q];
                        if (side == 0 && px == target_x_left && qx == target_x_left && py != qy)
                        {
                            out_entries.push_back(NavMeshTileBorderEdge{
                                .halfedge = e,
                                .low_coord = (py < qy ? py : qy) - oy,
                                .high_coord = (py < qy ? qy : py) - oy,
                                .start_is_low = (unsigned char)(py < qy ? 1 : 0)});
                        }
                        else if (side == 1 && px == target_x_right && qx == target_x_right && py != qy)
                        {
                            out_entries.push_back(NavMeshTileBorderEdge{
                                .halfedge = e,
                                .low_coord = (py < qy ? py : qy) - oy,
                                .high_coord = (py < qy ? qy : py) - oy,
                                .start_is_low = (unsigned char)(py < qy ? 1 : 0)});
                        }
                        else if (side == 2 && py == target_y_bottom && qy == target_y_bottom && px != qx)
                        {
                            out_entries.push_back(NavMeshTileBorderEdge{
                                .halfedge = e,
                                .low_coord = (px < qx ? px : qx) - ox,
                                .high_coord = (px < qx ? qx : px) - ox,
                                .start_is_low = (unsigned char)(px < qx ? 1 : 0)});
                        }
                        else if (side == 3 && py == target_y_top && qy == target_y_top && px != qx)
                        {
                            out_entries.push_back(NavMeshTileBorderEdge{
                                .halfedge = e,
                                .low_coord = (px < qx ? px : qx) - ox,
                                .high_coord = (px < qx ? qx : px) - ox,
                                .start_is_low = (unsigned char)(px < qx ? 1 : 0)});
                        }
                    }
                }
            }
        }
        SortBorderEdges(out_entries);
    }

    void TiledFixedPointNavMeshBuilder::StitchSeamIncremental(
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
        int &out_seam_index)
    {
        out_seam_index = -1;
        if (a_count == 0 || b_count == 0)
        {
            return;
        }

        int seam_index = seams.size();
        seams.push_back(NavMeshTileSeam());
        seams[seam_index].tile_a = tile_a;
        seams[seam_index].tile_b = tile_b;
        seams[seam_index].is_vertical = is_vertical;
        out_seam_index = seam_index;

        int ia = 0;
        int ib = 0;
        int max_steps = (a_count + b_count) * 4 + 64;
        int steps = 0;

        while (ia < a_count && ib < b_count)
        {
            if (steps >= max_steps)
            {
                Debug::log("TiledFixedPointNavMeshBuilder StitchSeamIncremental step limit reached");
                break;
            }
            steps++;

            int entry_a = a_start + ia;
            int entry_b = b_start + ib;
            NavMeshTileBorderEdge ea = stitch_border_entries[entry_a];
            NavMeshTileBorderEdge eb = stitch_border_entries[entry_b];

            if (ea.high_coord == eb.high_coord)
            {
                int he_a = ea.halfedge;
                int he_b = eb.halfedge;
                int pa = out_delaunator.triangles[he_a];
                int qa = out_delaunator.triangles[Delaunator::NextHalfedge(he_a)];
                int pb = out_delaunator.triangles[he_b];
                int qb = out_delaunator.triangles[Delaunator::NextHalfedge(he_b)];

                if (pa == qb && qa == pb)
                {
                    out_delaunator.halfedges[he_a] = he_b;
                    out_delaunator.halfedges[he_b] = he_a;
                    active_shared_edge_pairs++;
                    int pos = seams[seam_index].he_a.size();
                    seams[seam_index].he_a.push_back(he_a);
                    seams[seam_index].he_b.push_back(he_b);
                    he_to_seam_id[he_a] = seam_index;
                    he_to_seam_pos[he_a] = pos;
                    he_to_seam_side[he_a] = 0;
                    he_to_seam_id[he_b] = seam_index;
                    he_to_seam_pos[he_b] = pos;
                    he_to_seam_side[he_b] = 1;
                    MarkTriangleRemoved(he_a / 3);
                    MarkTriangleAdded(he_a / 3);
                    MarkTriangleRemoved(he_b / 3);
                    MarkTriangleAdded(he_b / 3);
                }
                else
                {
                    Debug::log("TiledFixedPointNavMeshBuilder border vertex mismatch during incremental stitch");
                }

                he_to_border_entry[he_a] = -1;
                he_to_border_entry[he_b] = -1;
                ia++;
                ib++;
            }
            else if (ea.high_coord < eb.high_coord)
            {
                int he_a = ea.halfedge;
                int he_b = eb.halfedge;
                int pa = out_delaunator.triangles[he_a];
                int qa = out_delaunator.triangles[Delaunator::NextHalfedge(he_a)];
                int v_split = ea.start_is_low != 0 ? qa : pa;

                int out_first = -1;
                int out_second = -1;
                SplitBorderTriangleAtVertexSlotted(
                    he_b,
                    v_split,
                    out_delaunator,
                    out_points,
                    out_triangles_walkability,
                    out_edges_walkability,
                    out_triangle_walkable_region_ids,
                    out_triangle_coords,
                    out_triangle_centroids,
                    out_first,
                    out_second);

                int he_b_match = eb.start_is_low != 0 ? out_first : out_second;
                int he_b_rem = eb.start_is_low != 0 ? out_second : out_first;

                out_delaunator.halfedges[he_a] = he_b_match;
                out_delaunator.halfedges[he_b_match] = he_a;
                active_shared_edge_pairs++;
                int pos = seams[seam_index].he_a.size();
                seams[seam_index].he_a.push_back(he_a);
                seams[seam_index].he_b.push_back(he_b_match);
                he_to_seam_id[he_a] = seam_index;
                he_to_seam_pos[he_a] = pos;
                he_to_seam_side[he_a] = 0;
                he_to_seam_id[he_b_match] = seam_index;
                he_to_seam_pos[he_b_match] = pos;
                he_to_seam_side[he_b_match] = 1;
                MarkTriangleRemoved(he_a / 3);
                MarkTriangleAdded(he_a / 3);
                MarkTriangleAdded(he_b_match / 3);

                he_to_border_entry[he_a] = -1;
                he_to_border_entry[he_b_match] = -1;
                stitch_border_entries[entry_b].halfedge = he_b_rem;
                stitch_border_entries[entry_b].low_coord = ea.high_coord;
                he_to_border_entry[he_b_rem] = entry_b;

                ia++;
            }
            else
            {
                int he_a = ea.halfedge;
                int he_b = eb.halfedge;
                int pb = out_delaunator.triangles[he_b];
                int qb = out_delaunator.triangles[Delaunator::NextHalfedge(he_b)];
                int v_split = eb.start_is_low != 0 ? qb : pb;

                int out_first = -1;
                int out_second = -1;
                SplitBorderTriangleAtVertexSlotted(
                    he_a,
                    v_split,
                    out_delaunator,
                    out_points,
                    out_triangles_walkability,
                    out_edges_walkability,
                    out_triangle_walkable_region_ids,
                    out_triangle_coords,
                    out_triangle_centroids,
                    out_first,
                    out_second);

                int he_a_match = ea.start_is_low != 0 ? out_first : out_second;
                int he_a_rem = ea.start_is_low != 0 ? out_second : out_first;

                out_delaunator.halfedges[he_a_match] = he_b;
                out_delaunator.halfedges[he_b] = he_a_match;
                active_shared_edge_pairs++;
                int pos = seams[seam_index].he_a.size();
                seams[seam_index].he_a.push_back(he_a_match);
                seams[seam_index].he_b.push_back(he_b);
                he_to_seam_id[he_a_match] = seam_index;
                he_to_seam_pos[he_a_match] = pos;
                he_to_seam_side[he_a_match] = 0;
                he_to_seam_id[he_b] = seam_index;
                he_to_seam_pos[he_b] = pos;
                he_to_seam_side[he_b] = 1;
                MarkTriangleAdded(he_a_match / 3);
                MarkTriangleRemoved(he_b / 3);
                MarkTriangleAdded(he_b / 3);

                he_to_border_entry[he_b] = -1;
                he_to_border_entry[he_a_match] = -1;
                stitch_border_entries[entry_a].halfedge = he_a_rem;
                stitch_border_entries[entry_a].low_coord = eb.high_coord;
                he_to_border_entry[he_a_rem] = entry_a;

                ib++;
            }
        }
    }

    void TiledFixedPointNavMeshBuilder::ResolveComponentsIncremental(
        bool is_full_rebuild,
        Delaunator &out_delaunator,
        vector<int> &out_triangles_walkability,
        vector<bool> &out_edges_walkability,
        vector<int> &out_triangle_walkable_region_ids,
        int &out_unwalkable_components_count)
    {
        int total_tiles = tiles.size();
        tile_unwalkable_bases.resize(total_tiles);
        tile_walkable_bases.resize(total_tiles);
        int total_u = 0;
        int total_w = 0;
        for (int t = 0; t < total_tiles; t++)
        {
            tile_unwalkable_bases[t] = total_u;
            total_u += tiles[t].unwalkable_components_count;
            tile_walkable_bases[t] = total_w;
            total_w += tiles[t].walkable_regions_count;
        }

        uf_unwalkable_parent.resize(total_u);
        for (int i = 0; i < total_u; i++)
        {
            uf_unwalkable_parent[i] = i;
        }
        uf_walkable_parent.resize(total_w);
        for (int i = 0; i < total_w; i++)
        {
            uf_walkable_parent[i] = i;
        }

        int seams_count = seams.size();
        for (int s = 0; s < seams_count; s++)
        {
            int pair_count = seams[s].he_a.size();
            for (int k = 0; k < pair_count; k++)
            {
                int ha = seams[s].he_a[k];
                int hb = seams[s].he_b[k];
                int ta = ha / 3;
                int tb = hb / 3;
                int oa = triangle_owner_tile[ta];
                int ob = triangle_owner_tile[tb];
                if (oa >= 0 && ob >= 0)
                {
                    int la = triangle_local_walk[ta];
                    int lb = triangle_local_walk[tb];
                    if (la >= 0 && lb >= 0)
                    {
                        UnionSets(uf_unwalkable_parent, tile_unwalkable_bases[oa] + la, tile_unwalkable_bases[ob] + lb);
                    }
                    else if (la == -1 && lb == -1)
                    {
                        int ra = triangle_local_reg[ta];
                        int rb = triangle_local_reg[tb];
                        if (ra >= 0 && rb >= 0)
                        {
                            UnionSets(uf_walkable_parent, tile_walkable_bases[oa] + ra, tile_walkable_bases[ob] + rb);
                        }
                    }
                }
            }
        }

        unwalkable_remap.resize(total_u);
        for (int i = 0; i < total_u; i++)
        {
            unwalkable_remap[i] = -1;
        }
        walkable_remap.resize(total_w);
        for (int i = 0; i < total_w; i++)
        {
            walkable_remap[i] = -1;
        }

        if (is_full_rebuild)
        {
            int next_u = 0;
            int next_w = 0;
            for (int i = 0; i < total_u; i++)
            {
                int root = FindRoot(uf_unwalkable_parent, i);
                if (unwalkable_remap[root] == -1)
                {
                    unwalkable_remap[root] = next_u;
                    next_u++;
                }
            }
            for (int i = 0; i < total_w; i++)
            {
                int root = FindRoot(uf_walkable_parent, i);
                if (walkable_remap[root] == -1)
                {
                    walkable_remap[root] = next_w;
                    next_w++;
                }
            }
            global_unwalkable_slot_capacity = next_u;
            global_unwalkable_slot_claimed_stamp.assign(next_u, 0);
            free_unwalkable_comp_slots.clear();
            current_comp_claim_stamp = 0;

            global_walkable_slot_capacity = next_w;
            global_walkable_slot_claimed_stamp.assign(next_w, 0);
            free_walkable_region_slots.clear();
            current_region_claim_stamp = 0;
        }
        else
        {
            current_comp_claim_stamp++;
            if (current_comp_claim_stamp <= 0 || current_comp_claim_stamp > 2000000000)
            {
                current_comp_claim_stamp = 1;
                int cap = global_unwalkable_slot_claimed_stamp.size();
                for (int i = 0; i < cap; i++)
                {
                    global_unwalkable_slot_claimed_stamp[i] = 0;
                }
            }
            current_region_claim_stamp++;
            if (current_region_claim_stamp <= 0 || current_region_claim_stamp > 2000000000)
            {
                current_region_claim_stamp = 1;
                int cap = global_walkable_slot_claimed_stamp.size();
                for (int i = 0; i < cap; i++)
                {
                    global_walkable_slot_claimed_stamp[i] = 0;
                }
            }

            // Pass 1: preserve existing global IDs for clean tiles.
            for (int t = 0; t < total_tiles; t++)
            {
                if (tile_reinsert_mask[t] == 0 && tile_walk_dirty[t] == 0)
                {
                    int u_cnt = tiles[t].mapped_unwalkable_ids.size();
                    int u_base = tile_unwalkable_bases[t];
                    if (u_cnt == tiles[t].unwalkable_components_count)
                    {
                        for (int c = 0; c < u_cnt; c++)
                        {
                            int old_gid = tiles[t].mapped_unwalkable_ids[c];
                            if (old_gid >= 0 && old_gid < global_unwalkable_slot_capacity)
                            {
                                int root = FindRoot(uf_unwalkable_parent, u_base + c);
                                if (unwalkable_remap[root] == -1 &&
                                    global_unwalkable_slot_claimed_stamp[old_gid] != current_comp_claim_stamp)
                                {
                                    unwalkable_remap[root] = old_gid;
                                    global_unwalkable_slot_claimed_stamp[old_gid] = current_comp_claim_stamp;
                                }
                            }
                        }
                    }
                    int w_cnt = tiles[t].mapped_walkable_ids.size();
                    int w_base = tile_walkable_bases[t];
                    if (w_cnt == tiles[t].walkable_regions_count)
                    {
                        for (int r = 0; r < w_cnt; r++)
                        {
                            int old_gid = tiles[t].mapped_walkable_ids[r];
                            if (old_gid >= 0 && old_gid < global_walkable_slot_capacity)
                            {
                                int root = FindRoot(uf_walkable_parent, w_base + r);
                                if (walkable_remap[root] == -1 &&
                                    global_walkable_slot_claimed_stamp[old_gid] != current_region_claim_stamp)
                                {
                                    walkable_remap[root] = old_gid;
                                    global_walkable_slot_claimed_stamp[old_gid] = current_region_claim_stamp;
                                }
                            }
                        }
                    }
                }
            }

            free_unwalkable_comp_slots.clear();
            for (int gid = 0; gid < global_unwalkable_slot_capacity; gid++)
            {
                if (global_unwalkable_slot_claimed_stamp[gid] != current_comp_claim_stamp)
                {
                    free_unwalkable_comp_slots.push_back(gid);
                }
            }
            free_walkable_region_slots.clear();
            for (int gid = 0; gid < global_walkable_slot_capacity; gid++)
            {
                if (global_walkable_slot_claimed_stamp[gid] != current_region_claim_stamp)
                {
                    free_walkable_region_slots.push_back(gid);
                }
            }

            // Pass 2: assign unclaimed roots to recycled slots or fresh IDs.
            for (int i = 0; i < total_u; i++)
            {
                int root = FindRoot(uf_unwalkable_parent, i);
                if (unwalkable_remap[root] == -1)
                {
                    int gid = -1;
                    if (free_unwalkable_comp_slots.size() > 0)
                    {
                        gid = free_unwalkable_comp_slots.back();
                        free_unwalkable_comp_slots.pop_back();
                    }
                    else
                    {
                        gid = global_unwalkable_slot_capacity;
                        global_unwalkable_slot_capacity++;
                        global_unwalkable_slot_claimed_stamp.push_back(0);
                    }
                    unwalkable_remap[root] = gid;
                    global_unwalkable_slot_claimed_stamp[gid] = current_comp_claim_stamp;
                }
            }
            for (int i = 0; i < total_w; i++)
            {
                int root = FindRoot(uf_walkable_parent, i);
                if (walkable_remap[root] == -1)
                {
                    int gid = -1;
                    if (free_walkable_region_slots.size() > 0)
                    {
                        gid = free_walkable_region_slots.back();
                        free_walkable_region_slots.pop_back();
                    }
                    else
                    {
                        gid = global_walkable_slot_capacity;
                        global_walkable_slot_capacity++;
                        global_walkable_slot_claimed_stamp.push_back(0);
                    }
                    walkable_remap[root] = gid;
                    global_walkable_slot_claimed_stamp[gid] = current_region_claim_stamp;
                }
            }
        }

        // Patch tiles whose mapping changed, were reinserted, or had walkability-only updates.
        int max_chain_steps = (int)out_triangles_walkability.size() + 4;
        int split_size = split_next_triangle.size();

        for (int t = 0; t < total_tiles; t++)
        {
            int u_cnt = tiles[t].unwalkable_components_count;
            int w_cnt = tiles[t].walkable_regions_count;
            int u_base = tile_unwalkable_bases[t];
            int w_base = tile_walkable_bases[t];

            bool need_patch = is_full_rebuild || tile_reinsert_mask[t] != 0 || tile_walk_dirty[t] != 0;
            if (!need_patch)
            {
                if ((int)tiles[t].mapped_unwalkable_ids.size() != u_cnt ||
                    (int)tiles[t].mapped_walkable_ids.size() != w_cnt)
                {
                    need_patch = true;
                }
                else
                {
                    for (int c = 0; c < u_cnt; c++)
                    {
                        int root = FindRoot(uf_unwalkable_parent, u_base + c);
                        if (tiles[t].mapped_unwalkable_ids[c] != unwalkable_remap[root])
                        {
                            need_patch = true;
                            break;
                        }
                    }
                    if (!need_patch)
                    {
                        for (int r = 0; r < w_cnt; r++)
                        {
                            int root = FindRoot(uf_walkable_parent, w_base + r);
                            if (tiles[t].mapped_walkable_ids[r] != walkable_remap[root])
                            {
                                need_patch = true;
                                break;
                            }
                        }
                    }
                }
            }

            if (need_patch)
            {
                tiles[t].mapped_unwalkable_ids.resize(u_cnt);
                for (int c = 0; c < u_cnt; c++)
                {
                    tiles[t].mapped_unwalkable_ids[c] = unwalkable_remap[FindRoot(uf_unwalkable_parent, u_base + c)];
                }
                tiles[t].mapped_walkable_ids.resize(w_cnt);
                for (int r = 0; r < w_cnt; r++)
                {
                    tiles[t].mapped_walkable_ids[r] = walkable_remap[FindRoot(uf_walkable_parent, w_base + r)];
                }

                if (tile_walk_dirty[t] != 0 && tile_reinsert_mask[t] == 0)
                {
                    int orig_tris = tiles[t].global_triangle_ids.size();
                    for (int local_tri = 0; local_tri < orig_tris; local_tri++)
                    {
                        int local_walk = tiles[t].triangles_walkability[local_tri];
                        int local_reg = tiles[t].triangle_walkable_region_ids[local_tri];
                        int new_w = local_walk >= 0 ? tiles[t].mapped_unwalkable_ids[local_walk] : -1;
                        int new_r = local_reg >= 0 ? tiles[t].mapped_walkable_ids[local_reg] : -1;
                        int cur = tiles[t].global_triangle_ids[local_tri];
                        int chain_steps = 0;
                        while (cur >= 0 && cur < (int)out_triangles_walkability.size() && chain_steps < max_chain_steps)
                        {
                            int old_w = out_triangles_walkability[cur];
                            int old_r = out_triangle_walkable_region_ids[cur];
                            triangle_local_walk[cur] = local_walk;
                            triangle_local_reg[cur] = local_reg;
                            if (old_w != new_w || old_r != new_r)
                            {
                                if (old_w == -1 && new_w >= 0)
                                {
                                    active_walkable_triangles_count--;
                                    active_unwalkable_triangles_count++;
                                }
                                else if (old_w >= 0 && new_w == -1)
                                {
                                    active_unwalkable_triangles_count--;
                                    active_walkable_triangles_count++;
                                }
                                out_triangles_walkability[cur] = new_w;
                                out_triangle_walkable_region_ids[cur] = new_r;
                                MarkTriangleRemoved(cur);
                                MarkTriangleAdded(cur);
                            }
                            cur = cur < split_size ? split_next_triangle[cur] : -1;
                            chain_steps++;
                        }
                        if (chain_steps >= max_chain_steps)
                        {
                            Debug::log("TiledFixedPointNavMeshBuilder ResolveComponentsIncremental split chain limit reached");
                        }
                    }
                    int ex_count = tiles[t].extra_split_triangle_ids.size();
                    for (int ei = 0; ei < ex_count; ei++)
                    {
                        int ex_tri = tiles[t].extra_split_triangle_ids[ei];
                        tiles[t].extra_split_local_walk[ei] = triangle_local_walk[ex_tri];
                        tiles[t].extra_split_local_reg[ei] = triangle_local_reg[ex_tri];
                    }
                }
                else
                {
                    int base_count = tiles[t].global_triangle_ids.size();
                    int ex_count = tiles[t].extra_split_triangle_ids.size();
                    int total_t_tris = base_count + ex_count;
                    for (int ti = 0; ti < total_t_tris; ti++)
                    {
                        int tri = ti < base_count
                            ? tiles[t].global_triangle_ids[ti]
                            : tiles[t].extra_split_triangle_ids[ti - base_count];
                        int lw = triangle_local_walk[tri];
                        int lr = triangle_local_reg[tri];
                        int new_w = lw >= 0 ? tiles[t].mapped_unwalkable_ids[lw] : -1;
                        int new_r = lr >= 0 ? tiles[t].mapped_walkable_ids[lr] : -1;
                        int old_w = out_triangles_walkability[tri];
                        int old_r = out_triangle_walkable_region_ids[tri];
                        if (old_w != new_w || old_r != new_r)
                        {
                            out_triangles_walkability[tri] = new_w;
                            out_triangle_walkable_region_ids[tri] = new_r;
                            if (!is_full_rebuild && tile_reinsert_mask[t] == 0)
                            {
                                MarkTriangleRemoved(tri);
                                MarkTriangleAdded(tri);
                            }
                        }
                    }
                }
            }
        }

        if (is_full_rebuild)
        {
            int final_he_count = out_delaunator.trianglesLen;
            for (int e = 0; e < final_he_count; e++)
            {
                int ta = e / 3;
                int wa = out_triangles_walkability[ta];
                if (wa == -2)
                {
                    out_edges_walkability[e] = false;
                }
                else
                {
                    int opp = out_delaunator.halfedges[e];
                    if (opp >= 0)
                    {
                        int wb = out_triangles_walkability[opp / 3];
                        out_edges_walkability[e] = !(wa >= 0 && wb >= 0);
                    }
                    else
                    {
                        out_edges_walkability[e] = (wa == -1);
                    }
                }
            }
        }
        else
        {
            int added_count = last_added_triangles.size();
            for (int i = 0; i < added_count; i++)
            {
                int tri = last_added_triangles[i];
                int wa = out_triangles_walkability[tri];
                if (wa != -2)
                {
                    int e0 = tri * 3;
                    for (int k = 0; k < 3; k++)
                    {
                        int e = e0 + k;
                        int opp = out_delaunator.halfedges[e];
                        if (opp >= 0)
                        {
                            int wb = out_triangles_walkability[opp / 3];
                            bool walk = !(wa >= 0 && wb >= 0);
                            out_edges_walkability[e] = walk;
                            out_edges_walkability[opp] = walk;
                        }
                        else
                        {
                            out_edges_walkability[e] = (wa == -1);
                        }
                    }
                }
            }
        }

        active_edges_count = active_triangles_count * 3 - active_shared_edge_pairs;
        out_unwalkable_components_count = global_unwalkable_slot_capacity;
    }

    void TiledFixedPointNavMeshBuilder::AssembleAndStitchSlottedFull(
        Delaunator &out_delaunator,
        vector<Float2> &out_points,
        vector<int> &out_triangles_walkability,
        vector<bool> &out_edges_walkability,
        vector<int> &out_triangle_walkable_region_ids,
        vector<float> &out_triangle_coords,
        vector<Float2> &out_triangle_centroids,
        int &out_unwalkable_components_count)
    {
        ClearSlottedState();
        out_points.clear();
        global_vertex_fixed_x.clear();
        global_vertex_fixed_y.clear();
        out_delaunator.coords.clear();
        out_delaunator.triangles.clear();
        out_delaunator.halfedges.clear();
        out_delaunator.trianglesLen = 0;
        out_triangles_walkability.clear();
        out_triangle_walkable_region_ids.clear();
        out_edges_walkability.clear();
        out_triangle_coords.clear();
        out_triangle_centroids.clear();
        he_to_border_entry.clear();
        split_next_triangle.clear();

        slotted_anchor_origin_x = origin_x;
        slotted_anchor_origin_y = origin_y;
        slotted_anchor_world_tile_x = streaming_enabled ? streaming_world_tile_origin_x : 0;
        slotted_anchor_world_tile_y = streaming_enabled ? streaming_world_tile_origin_y : 0;

        int total_tiles = tiles.size();
        int total_border_vertices = 0;
        int total_points_estimate = 0;
        int total_triangles_estimate = 0;
        int total_border_entries_estimate = 0;

        for (int t = 0; t < total_tiles; t++)
        {
            int pts_count = tiles[t].points.size();
            total_points_estimate += pts_count;
            int64_t fw = tiles[t].fixed_width;
            int64_t fh = tiles[t].fixed_height;
            for (int v = 0; v < pts_count; v++)
            {
                int64_t lx = tiles[t].fixed_x[v];
                int64_t ly = tiles[t].fixed_y[v];
                if (lx == 0 || lx == fw || ly == 0 || ly == fh)
                {
                    total_border_vertices++;
                }
            }
            total_triangles_estimate += tiles[t].delaunator.trianglesLen / 3;
            total_border_entries_estimate +=
                tiles[t].border_left.size() +
                tiles[t].border_right.size() +
                tiles[t].border_bottom.size() +
                tiles[t].border_top.size();
        }

        RehashBorderVertexTable(total_border_vertices * 2 + 16);

        out_points.reserve(total_points_estimate + 64);
        global_vertex_fixed_x.reserve(total_points_estimate + 64);
        global_vertex_fixed_y.reserve(total_points_estimate + 64);
        out_delaunator.coords.reserve(total_points_estimate * 2 + 128);
        out_delaunator.triangles.reserve(total_triangles_estimate * 3 + 192);
        out_delaunator.halfedges.reserve(total_triangles_estimate * 3 + 192);
        out_edges_walkability.reserve(total_triangles_estimate * 3 + 192);
        he_to_border_entry.reserve(total_triangles_estimate * 3 + 192);
        he_to_seam_id.reserve(total_triangles_estimate * 3 + 192);
        he_to_seam_pos.reserve(total_triangles_estimate * 3 + 192);
        he_to_seam_side.reserve(total_triangles_estimate * 3 + 192);
        out_triangles_walkability.reserve(total_triangles_estimate + 64);
        out_triangle_walkable_region_ids.reserve(total_triangles_estimate + 64);
        out_triangle_coords.reserve(total_triangles_estimate * 6 + 384);
        out_triangle_centroids.reserve(total_triangles_estimate + 64);
        triangle_owner_tile.reserve(total_triangles_estimate + 64);
        triangle_local_walk.reserve(total_triangles_estimate + 64);
        triangle_local_reg.reserve(total_triangles_estimate + 64);
        split_next_triangle.reserve(total_triangles_estimate + 64);
        removed_tri_marks.reserve(total_triangles_estimate + 64);
        added_tri_marks.reserve(total_triangles_estimate + 64);

        BeginDeltaTracking();
        tile_reinsert_mask.assign(total_tiles, 1);

        stitch_border_entries.clear();
        stitch_border_entries.reserve(total_border_entries_estimate);
        tile_left_entry_starts.resize(total_tiles);
        tile_left_entry_counts.resize(total_tiles);
        tile_right_entry_starts.resize(total_tiles);
        tile_right_entry_counts.resize(total_tiles);
        tile_bottom_entry_starts.resize(total_tiles);
        tile_bottom_entry_counts.resize(total_tiles);
        tile_top_entry_starts.resize(total_tiles);
        tile_top_entry_counts.resize(total_tiles);

        for (int t = 0; t < total_tiles; t++)
        {
            InsertTileSlots(
                t,
                out_delaunator,
                out_points,
                out_triangles_walkability,
                out_edges_walkability,
                out_triangle_walkable_region_ids,
                out_triangle_coords,
                out_triangle_centroids);

            int left_start = stitch_border_entries.size();
            int left_count = tiles[t].border_left.size();
            tile_left_entry_starts[t] = left_start;
            tile_left_entry_counts[t] = left_count;
            for (int b = 0; b < left_count; b++)
            {
                NavMeshTileBorderEdge entry = tiles[t].border_left[b];
                entry.halfedge = tiles[t].global_triangle_ids[entry.halfedge / 3] * 3 + (entry.halfedge % 3);
                stitch_border_entries.push_back(entry);
            }

            int right_start = stitch_border_entries.size();
            int right_count = tiles[t].border_right.size();
            tile_right_entry_starts[t] = right_start;
            tile_right_entry_counts[t] = right_count;
            for (int b = 0; b < right_count; b++)
            {
                NavMeshTileBorderEdge entry = tiles[t].border_right[b];
                entry.halfedge = tiles[t].global_triangle_ids[entry.halfedge / 3] * 3 + (entry.halfedge % 3);
                stitch_border_entries.push_back(entry);
            }

            int bottom_start = stitch_border_entries.size();
            int bottom_count = tiles[t].border_bottom.size();
            tile_bottom_entry_starts[t] = bottom_start;
            tile_bottom_entry_counts[t] = bottom_count;
            for (int b = 0; b < bottom_count; b++)
            {
                NavMeshTileBorderEdge entry = tiles[t].border_bottom[b];
                entry.halfedge = tiles[t].global_triangle_ids[entry.halfedge / 3] * 3 + (entry.halfedge % 3);
                stitch_border_entries.push_back(entry);
            }

            int top_start = stitch_border_entries.size();
            int top_count = tiles[t].border_top.size();
            tile_top_entry_starts[t] = top_start;
            tile_top_entry_counts[t] = top_count;
            for (int b = 0; b < top_count; b++)
            {
                NavMeshTileBorderEdge entry = tiles[t].border_top[b];
                entry.halfedge = tiles[t].global_triangle_ids[entry.halfedge / 3] * 3 + (entry.halfedge % 3);
                stitch_border_entries.push_back(entry);
            }
        }

        int border_entries_count = stitch_border_entries.size();
        for (int b = 0; b < border_entries_count; b++)
        {
            he_to_border_entry[stitch_border_entries[b].halfedge] = b;
        }

        int dummy_seam_idx = -1;
        for (int ty = 0; ty < tile_rows; ty++)
        {
            for (int tx = 0; tx + 1 < tile_cols; tx++)
            {
                int ta = ty * tile_cols + tx;
                int tb = ta + 1;
                StitchSeamIncremental(
                    ta,
                    tb,
                    true,
                    tile_right_entry_starts[ta],
                    tile_right_entry_counts[ta],
                    tile_left_entry_starts[tb],
                    tile_left_entry_counts[tb],
                    out_delaunator,
                    out_points,
                    out_triangles_walkability,
                    out_edges_walkability,
                    out_triangle_walkable_region_ids,
                    out_triangle_coords,
                    out_triangle_centroids,
                    dummy_seam_idx);
            }
        }

        for (int ty = 0; ty + 1 < tile_rows; ty++)
        {
            for (int tx = 0; tx < tile_cols; tx++)
            {
                int ta = ty * tile_cols + tx;
                int tb = (ty + 1) * tile_cols + tx;
                StitchSeamIncremental(
                    ta,
                    tb,
                    false,
                    tile_top_entry_starts[ta],
                    tile_top_entry_counts[ta],
                    tile_bottom_entry_starts[tb],
                    tile_bottom_entry_counts[tb],
                    out_delaunator,
                    out_points,
                    out_triangles_walkability,
                    out_edges_walkability,
                    out_triangle_walkable_region_ids,
                    out_triangle_coords,
                    out_triangle_centroids,
                    dummy_seam_idx);
            }
        }

        for (int b = 0; b < border_entries_count; b++)
        {
            int he = stitch_border_entries[b].halfedge;
            if (he >= 0 && he < (int)he_to_border_entry.size())
            {
                he_to_border_entry[he] = -1;
            }
        }

        ResolveComponentsIncremental(
            true,
            out_delaunator,
            out_triangles_walkability,
            out_edges_walkability,
            out_triangle_walkable_region_ids,
            out_unwalkable_components_count);

        slotted_mesh_valid = true;
        last_build_was_incremental = false;
        incremental_epoch++;
        streaming_shift_pending = false;
        streaming_scale_changed = false;
    }

    void TiledFixedPointNavMeshBuilder::ApplyIncrementalSlottedUpdate(
        bool handle_streaming_shift,
        Delaunator &out_delaunator,
        vector<Float2> &out_points,
        vector<int> &out_triangles_walkability,
        vector<bool> &out_edges_walkability,
        vector<int> &out_triangle_walkable_region_ids,
        vector<float> &out_triangle_coords,
        vector<Float2> &out_triangle_centroids,
        int &out_unwalkable_components_count)
    {
        BeginDeltaTracking();
        int total_tiles = tiles.size();
        tile_reinsert_mask.resize(total_tiles);
        bool any_reinsert = false;
        for (int t = 0; t < total_tiles; t++)
        {
            bool reinsert = (tile_geom_dirty[t] != 0) || (!tiles[t].is_inserted_in_slots);
            tile_reinsert_mask[t] = reinsert ? 1 : 0;
            if (reinsert)
            {
                any_reinsert = true;
            }
        }

        if (any_reinsert)
        {
            for (int ty = 0; ty < tile_rows; ty++)
            {
                for (int tx = 0; tx < tile_cols; tx++)
                {
                    int t = ty * tile_cols + tx;
                    if (tile_reinsert_mask[t] == 0 &&
                        tiles[t].is_inserted_in_slots &&
                        tiles[t].extra_split_triangle_ids.size() > 0)
                    {
                        bool touch_dirty = false;
                        if (tx > 0)
                        {
                            int nb = t - 1;
                            if (tile_geom_dirty[nb] != 0 || !tiles[nb].is_inserted_in_slots)
                            {
                                touch_dirty = true;
                            }
                        }
                        if (!touch_dirty && tx + 1 < tile_cols)
                        {
                            int nb = t + 1;
                            if (tile_geom_dirty[nb] != 0 || !tiles[nb].is_inserted_in_slots)
                            {
                                touch_dirty = true;
                            }
                        }
                        if (!touch_dirty && ty > 0)
                        {
                            int nb = t - tile_cols;
                            if (tile_geom_dirty[nb] != 0 || !tiles[nb].is_inserted_in_slots)
                            {
                                touch_dirty = true;
                            }
                        }
                        if (!touch_dirty && ty + 1 < tile_rows)
                        {
                            int nb = t + tile_cols;
                            if (tile_geom_dirty[nb] != 0 || !tiles[nb].is_inserted_in_slots)
                            {
                                touch_dirty = true;
                            }
                        }
                        if (touch_dirty)
                        {
                            tile_reinsert_mask[t] = 1;
                        }
                    }
                }
            }
        }

        if (any_reinsert || handle_streaming_shift)
        {
            int side_slots = total_tiles * 4;
            saved_side_he_starts.assign(side_slots, 0);
            saved_side_he_counts.assign(side_slots, 0);
            saved_side_hes.clear();

            temp_old_seams.swap(seams);
            seams.clear();
            int old_seams_count = temp_old_seams.size();
            for (int s = 0; s < old_seams_count; s++)
            {
                int old_ta = temp_old_seams[s].tile_a;
                int old_tb = temp_old_seams[s].tile_b;
                int new_ta = old_ta;
                int new_tb = old_tb;
                if (handle_streaming_shift)
                {
                    new_ta = (old_ta >= 0 && old_ta < (int)streaming_old_to_new_tile.size()) ? streaming_old_to_new_tile[old_ta] : -1;
                    new_tb = (old_tb >= 0 && old_tb < (int)streaming_old_to_new_tile.size()) ? streaming_old_to_new_tile[old_tb] : -1;
                }
                bool ta_clean = new_ta >= 0 && new_ta < total_tiles && tile_reinsert_mask[new_ta] == 0;
                bool tb_clean = new_tb >= 0 && new_tb < total_tiles && tile_reinsert_mask[new_tb] == 0;

                if (ta_clean && tb_clean)
                {
                    int new_sid = seams.size();
                    seams.push_back(temp_old_seams[s]);
                    seams[new_sid].tile_a = new_ta;
                    seams[new_sid].tile_b = new_tb;
                    int p_count = seams[new_sid].he_a.size();
                    for (int k = 0; k < p_count; k++)
                    {
                        he_to_seam_id[seams[new_sid].he_a[k]] = new_sid;
                        he_to_seam_id[seams[new_sid].he_b[k]] = new_sid;
                    }
                }
                else
                {
                    int side_a = temp_old_seams[s].is_vertical ? 1 : 3;
                    int side_b = temp_old_seams[s].is_vertical ? 0 : 2;
                    int p_count = temp_old_seams[s].he_a.size();
                    if (ta_clean)
                    {
                        int key = new_ta * 4 + side_a;
                        saved_side_he_starts[key] = saved_side_hes.size();
                        saved_side_he_counts[key] = p_count;
                        for (int k = 0; k < p_count; k++)
                        {
                            saved_side_hes.push_back(temp_old_seams[s].he_a[k]);
                        }
                    }
                    if (tb_clean)
                    {
                        int key = new_tb * 4 + side_b;
                        saved_side_he_starts[key] = saved_side_hes.size();
                        saved_side_he_counts[key] = p_count;
                        for (int k = 0; k < p_count; k++)
                        {
                            saved_side_hes.push_back(temp_old_seams[s].he_b[k]);
                        }
                    }
                    for (int k = 0; k < p_count; k++)
                    {
                        int ha = temp_old_seams[s].he_a[k];
                        int hb = temp_old_seams[s].he_b[k];
                        if (ha >= 0 && ha < out_delaunator.trianglesLen)
                        {
                            if (out_delaunator.halfedges[ha] == hb)
                            {
                                active_shared_edge_pairs--;
                            }
                            out_delaunator.halfedges[ha] = -1;
                            he_to_seam_id[ha] = -1;
                            he_to_seam_pos[ha] = -1;
                            he_to_seam_side[ha] = -1;
                            int tri_a = ha / 3;
                            if (out_triangles_walkability[tri_a] != -2)
                            {
                                MarkTriangleRemoved(tri_a);
                                MarkTriangleAdded(tri_a);
                            }
                        }
                        if (hb >= 0 && hb < out_delaunator.trianglesLen)
                        {
                            out_delaunator.halfedges[hb] = -1;
                            he_to_seam_id[hb] = -1;
                            he_to_seam_pos[hb] = -1;
                            he_to_seam_side[hb] = -1;
                            int tri_b = hb / 3;
                            if (out_triangles_walkability[tri_b] != -2)
                            {
                                MarkTriangleRemoved(tri_b);
                                MarkTriangleAdded(tri_b);
                            }
                        }
                    }
                }
            }

            if (handle_streaming_shift)
            {
                int et_count = evicted_triangle_ids.size();
                for (int i = 0; i < et_count; i++)
                {
                    FreeTriangleSlot(
                        evicted_triangle_ids[i],
                        out_delaunator,
                        out_triangles_walkability,
                        out_edges_walkability,
                        out_triangle_walkable_region_ids);
                }
                int ev_count = evicted_vertex_ids.size();
                for (int i = 0; i < ev_count; i++)
                {
                    ReleaseVertexSlot(evicted_vertex_ids[i]);
                }
                evicted_triangle_ids.clear();
                evicted_vertex_ids.clear();

                for (int t = 0; t < total_tiles; t++)
                {
                    if (tile_reinsert_mask[t] == 0 && tiles[t].is_inserted_in_slots)
                    {
                        int base_tri_count = tiles[t].global_triangle_ids.size();
                        for (int i = 0; i < base_tri_count; i++)
                        {
                            triangle_owner_tile[tiles[t].global_triangle_ids[i]] = t;
                        }
                        int extra_tri_count = tiles[t].extra_split_triangle_ids.size();
                        for (int i = 0; i < extra_tri_count; i++)
                        {
                            triangle_owner_tile[tiles[t].extra_split_triangle_ids[i]] = t;
                        }
                    }
                }
            }

            for (int t = 0; t < total_tiles; t++)
            {
                if (tile_reinsert_mask[t] != 0)
                {
                    if (tiles[t].is_inserted_in_slots)
                    {
                        RetireTileSlots(
                            t,
                            out_delaunator,
                            out_triangles_walkability,
                            out_edges_walkability,
                            out_triangle_walkable_region_ids);
                    }
                    InsertTileSlots(
                        t,
                        out_delaunator,
                        out_points,
                        out_triangles_walkability,
                        out_edges_walkability,
                        out_triangle_walkable_region_ids,
                        out_triangle_coords,
                        out_triangle_centroids);
                }
            }

            // Build border entry slices for every seam touching a reinserted tile.
            stitch_border_entries.clear();
            tile_side_entry_starts.assign(side_slots, -1);
            tile_side_entry_counts.assign(side_slots, 0);
            pending_seam_tile_a.clear();
            pending_seam_tile_b.clear();
            pending_seam_is_vertical.clear();
            pending_seam_a_start.clear();
            pending_seam_a_count.clear();
            pending_seam_b_start.clear();
            pending_seam_b_count.clear();

            for (int ty = 0; ty < tile_rows; ty++)
            {
                for (int tx = 0; tx + 1 < tile_cols; tx++)
                {
                    int ta = ty * tile_cols + tx;
                    int tb = ta + 1;
                    bool seam_dirty = tile_reinsert_mask[ta] != 0 || tile_reinsert_mask[tb] != 0;
                    if (!seam_dirty && handle_streaming_shift)
                    {
                        // Also check if two surviving clean tiles had no seam (cannot happen for same window, safe check).
                        int key_a = ta * 4 + 1;
                        if (saved_side_he_counts[key_a] > 0)
                        {
                            seam_dirty = true;
                        }
                    }
                    if (seam_dirty)
                    {
                        pending_seam_tile_a.push_back(ta);
                        pending_seam_tile_b.push_back(tb);
                        pending_seam_is_vertical.push_back(1);
                    }
                }
            }
            for (int ty = 0; ty + 1 < tile_rows; ty++)
            {
                for (int tx = 0; tx < tile_cols; tx++)
                {
                    int ta = ty * tile_cols + tx;
                    int tb = (ty + 1) * tile_cols + tx;
                    bool seam_dirty = tile_reinsert_mask[ta] != 0 || tile_reinsert_mask[tb] != 0;
                    if (!seam_dirty && handle_streaming_shift)
                    {
                        int key_a = ta * 4 + 3;
                        if (saved_side_he_counts[key_a] > 0)
                        {
                            seam_dirty = true;
                        }
                    }
                    if (seam_dirty)
                    {
                        pending_seam_tile_a.push_back(ta);
                        pending_seam_tile_b.push_back(tb);
                        pending_seam_is_vertical.push_back(0);
                    }
                }
            }

            int pending_count = pending_seam_tile_a.size();
            pending_seam_a_start.resize(pending_count);
            pending_seam_a_count.resize(pending_count);
            pending_seam_b_start.resize(pending_count);
            pending_seam_b_count.resize(pending_count);

            for (int ps = 0; ps < pending_count; ps++)
            {
                int ta = pending_seam_tile_a[ps];
                int tb = pending_seam_tile_b[ps];
                bool is_vert = pending_seam_is_vertical[ps] != 0;
                int side_a = is_vert ? 1 : 3;
                int side_b = is_vert ? 0 : 2;
                int key_a = ta * 4 + side_a;
                int key_b = tb * 4 + side_b;

                int a_start = stitch_border_entries.size();
                int a_count = 0;
                if (tile_reinsert_mask[ta] != 0)
                {
                    if (is_vert)
                    {
                        a_count = tiles[ta].border_right.size();
                        for (int b = 0; b < a_count; b++)
                        {
                            NavMeshTileBorderEdge entry = tiles[ta].border_right[b];
                            entry.halfedge = tiles[ta].global_triangle_ids[entry.halfedge / 3] * 3 + (entry.halfedge % 3);
                            stitch_border_entries.push_back(entry);
                        }
                    }
                    else
                    {
                        a_count = tiles[ta].border_top.size();
                        for (int b = 0; b < a_count; b++)
                        {
                            NavMeshTileBorderEdge entry = tiles[ta].border_top[b];
                            entry.halfedge = tiles[ta].global_triangle_ids[entry.halfedge / 3] * 3 + (entry.halfedge % 3);
                            stitch_border_entries.push_back(entry);
                        }
                    }
                }
                else if (saved_side_he_counts[key_a] > 0)
                {
                    int ss = saved_side_he_starts[key_a];
                    int sc = saved_side_he_counts[key_a];
                    int64_t fw = tiles[ta].fixed_width;
                    int64_t fh = tiles[ta].fixed_height;
                    int64_t ox = streaming_enabled
                        ? (int64_t)(tiles[ta].world_tile_x - slotted_anchor_world_tile_x) * fw
                        : tiles[ta].fixed_origin_x;
                    int64_t oy = streaming_enabled
                        ? (int64_t)(tiles[ta].world_tile_y - slotted_anchor_world_tile_y) * fh
                        : tiles[ta].fixed_origin_y;
                    temp_border_entries_a.clear();
                    for (int k = 0; k < sc; k++)
                    {
                        int he = saved_side_hes[ss + k];
                        int p = out_delaunator.triangles[he];
                        int q = out_delaunator.triangles[Delaunator::NextHalfedge(he)];
                        int64_t c_p = is_vert ? (global_vertex_fixed_y[p] - oy) : (global_vertex_fixed_x[p] - ox);
                        int64_t c_q = is_vert ? (global_vertex_fixed_y[q] - oy) : (global_vertex_fixed_x[q] - ox);
                        temp_border_entries_a.push_back(NavMeshTileBorderEdge{
                            .halfedge = he,
                            .low_coord = c_p < c_q ? c_p : c_q,
                            .high_coord = c_p < c_q ? c_q : c_p,
                            .start_is_low = (unsigned char)(c_p < c_q ? 1 : 0)});
                    }
                    SortBorderEdges(temp_border_entries_a);
                    a_count = temp_border_entries_a.size();
                    for (int b = 0; b < a_count; b++)
                    {
                        stitch_border_entries.push_back(temp_border_entries_a[b]);
                    }
                }
                else
                {
                    CollectLiveBorderEdgesForTileSide(ta, side_a, out_delaunator, temp_border_entries_a);
                    a_count = temp_border_entries_a.size();
                    for (int b = 0; b < a_count; b++)
                    {
                        stitch_border_entries.push_back(temp_border_entries_a[b]);
                    }
                }
                pending_seam_a_start[ps] = a_start;
                pending_seam_a_count[ps] = a_count;
                tile_side_entry_starts[key_a] = a_start;
                tile_side_entry_counts[key_a] = a_count;

                int b_start = stitch_border_entries.size();
                int b_count = 0;
                if (tile_reinsert_mask[tb] != 0)
                {
                    if (is_vert)
                    {
                        b_count = tiles[tb].border_left.size();
                        for (int b = 0; b < b_count; b++)
                        {
                            NavMeshTileBorderEdge entry = tiles[tb].border_left[b];
                            entry.halfedge = tiles[tb].global_triangle_ids[entry.halfedge / 3] * 3 + (entry.halfedge % 3);
                            stitch_border_entries.push_back(entry);
                        }
                    }
                    else
                    {
                        b_count = tiles[tb].border_bottom.size();
                        for (int b = 0; b < b_count; b++)
                        {
                            NavMeshTileBorderEdge entry = tiles[tb].border_bottom[b];
                            entry.halfedge = tiles[tb].global_triangle_ids[entry.halfedge / 3] * 3 + (entry.halfedge % 3);
                            stitch_border_entries.push_back(entry);
                        }
                    }
                }
                else if (saved_side_he_counts[key_b] > 0)
                {
                    int ss = saved_side_he_starts[key_b];
                    int sc = saved_side_he_counts[key_b];
                    int64_t fw = tiles[tb].fixed_width;
                    int64_t fh = tiles[tb].fixed_height;
                    int64_t ox = streaming_enabled
                        ? (int64_t)(tiles[tb].world_tile_x - slotted_anchor_world_tile_x) * fw
                        : tiles[tb].fixed_origin_x;
                    int64_t oy = streaming_enabled
                        ? (int64_t)(tiles[tb].world_tile_y - slotted_anchor_world_tile_y) * fh
                        : tiles[tb].fixed_origin_y;
                    temp_border_entries_b.clear();
                    for (int k = 0; k < sc; k++)
                    {
                        int he = saved_side_hes[ss + k];
                        int p = out_delaunator.triangles[he];
                        int q = out_delaunator.triangles[Delaunator::NextHalfedge(he)];
                        int64_t c_p = is_vert ? (global_vertex_fixed_y[p] - oy) : (global_vertex_fixed_x[p] - ox);
                        int64_t c_q = is_vert ? (global_vertex_fixed_y[q] - oy) : (global_vertex_fixed_x[q] - ox);
                        temp_border_entries_b.push_back(NavMeshTileBorderEdge{
                            .halfedge = he,
                            .low_coord = c_p < c_q ? c_p : c_q,
                            .high_coord = c_p < c_q ? c_q : c_p,
                            .start_is_low = (unsigned char)(c_p < c_q ? 1 : 0)});
                    }
                    SortBorderEdges(temp_border_entries_b);
                    b_count = temp_border_entries_b.size();
                    for (int b = 0; b < b_count; b++)
                    {
                        stitch_border_entries.push_back(temp_border_entries_b[b]);
                    }
                }
                else
                {
                    CollectLiveBorderEdgesForTileSide(tb, side_b, out_delaunator, temp_border_entries_b);
                    b_count = temp_border_entries_b.size();
                    for (int b = 0; b < b_count; b++)
                    {
                        stitch_border_entries.push_back(temp_border_entries_b[b]);
                    }
                }
                pending_seam_b_start[ps] = b_start;
                pending_seam_b_count[ps] = b_count;
                tile_side_entry_starts[key_b] = b_start;
                tile_side_entry_counts[key_b] = b_count;
            }

            int border_entries_count = stitch_border_entries.size();
            for (int b = 0; b < border_entries_count; b++)
            {
                he_to_border_entry[stitch_border_entries[b].halfedge] = b;
            }

            int dummy_seam_idx = -1;
            for (int ps = 0; ps < pending_count; ps++)
            {
                StitchSeamIncremental(
                    pending_seam_tile_a[ps],
                    pending_seam_tile_b[ps],
                    pending_seam_is_vertical[ps] != 0,
                    pending_seam_a_start[ps],
                    pending_seam_a_count[ps],
                    pending_seam_b_start[ps],
                    pending_seam_b_count[ps],
                    out_delaunator,
                    out_points,
                    out_triangles_walkability,
                    out_edges_walkability,
                    out_triangle_walkable_region_ids,
                    out_triangle_coords,
                    out_triangle_centroids,
                    dummy_seam_idx);
            }

            for (int b = 0; b < border_entries_count; b++)
            {
                int he = stitch_border_entries[b].halfedge;
                if (he >= 0 && he < (int)he_to_border_entry.size())
                {
                    he_to_border_entry[he] = -1;
                }
            }
        }

        ResolveComponentsIncremental(
            false,
            out_delaunator,
            out_triangles_walkability,
            out_edges_walkability,
            out_triangle_walkable_region_ids,
            out_unwalkable_components_count);

        last_build_was_incremental = true;
        streaming_shift_pending = false;
        streaming_scale_changed = false;
    }

    void TiledFixedPointNavMeshBuilder::CollectConstraintEdges(
        Delaunator &delaunator,
        vector<ConstraintEdge> &out_constraint_edges)
    {
        out_constraint_edges.clear();
        if (!slotted_mesh_valid)
        {
            return;
        }
        int total_tiles = tiles.size();
        for (int t = 0; t < total_tiles; t++)
        {
            int64_t fw = tiles[t].fixed_width;
            int64_t fh = tiles[t].fixed_height;
            int c_count = tiles[t].constraint_edges.size();
            int g_v_count = tiles[t].global_vertex_ids.size();
            for (int ce = 0; ce < c_count; ce++)
            {
                int lp = tiles[t].constraint_edges[ce].p;
                int lq = tiles[t].constraint_edges[ce].q;
                if (lp >= 0 && lq >= 0 && lp < g_v_count && lq < g_v_count)
                {
                    int64_t lpx = tiles[t].fixed_x[lp];
                    int64_t lpy = tiles[t].fixed_y[lp];
                    int64_t lqx = tiles[t].fixed_x[lq];
                    int64_t lqy = tiles[t].fixed_y[lq];
                    bool on_same_border =
                        (lpx == 0 && lqx == 0) ||
                        (lpx == fw && lqx == fw) ||
                        (lpy == 0 && lqy == 0) ||
                        (lpy == fh && lqy == fh);
                    if (!on_same_border)
                    {
                        out_constraint_edges.push_back(ConstraintEdge{
                            .p = tiles[t].global_vertex_ids[lp],
                            .q = tiles[t].global_vertex_ids[lq]});
                    }
                }
            }
        }
        int seams_count = seams.size();
        for (int s = 0; s < seams_count; s++)
        {
            int p_count = seams[s].he_a.size();
            for (int k = 0; k < p_count; k++)
            {
                int ha = seams[s].he_a[k];
                int p = delaunator.triangles[ha];
                int q = delaunator.triangles[Delaunator::NextHalfedge(ha)];
                if (p >= 0 && q >= 0)
                {
                    out_constraint_edges.push_back(ConstraintEdge{.p = p, .q = q});
                }
            }
        }
        int he_count = delaunator.trianglesLen;
        for (int e = 0; e < he_count; e++)
        {
            if (delaunator.triangles[e] >= 0 && delaunator.halfedges[e] == -1)
            {
                int p = delaunator.triangles[e];
                int q = delaunator.triangles[Delaunator::NextHalfedge(e)];
                if (p >= 0 && q >= 0)
                {
                    out_constraint_edges.push_back(ConstraintEdge{.p = p, .q = q});
                }
            }
        }
    }

    int TiledFixedPointNavMeshBuilder::BuildSlotted(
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
        int &out_unwalkable_components_count)
    {
        bool grid_changed = EnsureTileGrid(bounds);
        if (!grid_changed)
        {
            last_reused_tiles_count = tiles.size();
        }
        RebuildDirtyTiles(obstacles, bounds, static_obstacles_count, static_obstacles_version, reason);

        if (!grid_changed &&
            last_dirty_tiles_count == 0 &&
            last_walkability_only_tiles_count == 0 &&
            slotted_mesh_valid)
        {
            last_build_was_incremental = true;
            BeginDeltaTracking();
            return 0;
        }

        int total_u = 0;
        int total_w = 0;
        int total_tiles = tiles.size();
        for (int t = 0; t < total_tiles; t++)
        {
            total_u += tiles[t].unwalkable_components_count;
            total_w += tiles[t].walkable_regions_count;
        }

        bool anchor_drift_too_large = false;
        if (streaming_enabled && total_tiles > 0)
        {
            int dx = streaming_world_tile_origin_x - slotted_anchor_world_tile_x;
            int dy = streaming_world_tile_origin_y - slotted_anchor_world_tile_y;
            if (dx < -4096 || dx > 4096 || dy < -4096 || dy > 4096)
            {
                anchor_drift_too_large = true;
            }
        }

        bool force_full =
            !slotted_mesh_valid ||
            streaming_scale_changed ||
            anchor_drift_too_large ||
            (!streaming_enabled && grid_changed) ||
            ((int)free_triangle_slots.size() > active_triangles_count + 256) ||
            ((int)free_vertex_slots.size() > active_points_count + 256) ||
            (global_unwalkable_slot_capacity > (total_u * 2 + 128)) ||
            (global_walkable_slot_capacity > (total_w * 2 + 128));

        if (force_full)
        {
            AssembleAndStitchSlottedFull(
                out_delaunator,
                out_points,
                out_triangles_walkability,
                out_edges_walkability,
                out_triangle_walkable_region_ids,
                out_triangle_coords,
                out_triangle_centroids,
                out_unwalkable_components_count);
            return 2;
        }

        bool had_shift = streaming_shift_pending;
        ApplyIncrementalSlottedUpdate(
            had_shift,
            out_delaunator,
            out_points,
            out_triangles_walkability,
            out_edges_walkability,
            out_triangle_walkable_region_ids,
            out_triangle_coords,
            out_triangle_centroids,
            out_unwalkable_components_count);

        if (last_dirty_tiles_count == 0 && !had_shift)
        {
            return 1;
        }
        return 2;
    }

    int TiledFixedPointNavMeshBuilder::UpdateWalkabilityOnlySlotted(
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
        int &out_unwalkable_components_count)
    {
        Aabb bounds = cached_world_bounds;
        return BuildSlotted(
            obstacles,
            bounds,
            static_obstacles_count,
            static_obstacles_version,
            reason,
            out_delaunator,
            out_points,
            out_triangles_walkability,
            out_edges_walkability,
            out_triangle_walkable_region_ids,
            out_triangle_coords,
            out_triangle_centroids,
            out_unwalkable_components_count);
    }

    int TiledFixedPointNavMeshBuilder::Build(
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
        int &out_unwalkable_components_count)
    {
        bool grid_changed = EnsureTileGrid(bounds);
        if (!grid_changed)
        {
            last_reused_tiles_count = tiles.size();
        }
        RebuildDirtyTiles(obstacles, bounds, static_obstacles_count, static_obstacles_version, reason);
        if (!grid_changed &&
            last_dirty_tiles_count == 0 &&
            last_walkability_only_tiles_count == 0 &&
            out_delaunator.trianglesLen > 0)
        {
            return 0;
        }
        if (!grid_changed &&
            last_dirty_tiles_count == 0 &&
            last_walkability_only_tiles_count > 0 &&
            out_delaunator.trianglesLen > 0)
        {
            UpdateWalkabilityInPlace(
                out_delaunator,
                out_triangles_walkability,
                out_edges_walkability,
                out_triangle_walkable_region_ids,
                out_unwalkable_components_count);
            return 1;
        }
        AssembleAndStitch(
            out_delaunator,
            out_points,
            out_constraint_edges,
            out_triangles_walkability,
            out_edges_walkability,
            out_triangle_walkable_region_ids,
            out_unwalkable_components_count);
        return 2;
    }

    int TiledFixedPointNavMeshBuilder::UpdateWalkabilityOnly(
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
        int &out_unwalkable_components_count)
    {
        Aabb bounds = cached_world_bounds;
        bool grid_changed = EnsureTileGrid(bounds);
        if (!grid_changed)
        {
            last_reused_tiles_count = tiles.size();
        }
        RebuildDirtyTiles(obstacles, bounds, static_obstacles_count, static_obstacles_version, reason);
        if (!grid_changed &&
            last_dirty_tiles_count == 0 &&
            last_walkability_only_tiles_count == 0 &&
            out_delaunator.trianglesLen > 0)
        {
            return 0;
        }
        if (!grid_changed &&
            last_dirty_tiles_count == 0 &&
            last_walkability_only_tiles_count > 0 &&
            out_delaunator.trianglesLen > 0)
        {
            UpdateWalkabilityInPlace(
                out_delaunator,
                out_triangles_walkability,
                out_edges_walkability,
                out_triangle_walkable_region_ids,
                out_unwalkable_components_count);
            return 1;
        }
        AssembleAndStitch(
            out_delaunator,
            out_points,
            out_constraint_edges,
            out_triangles_walkability,
            out_edges_walkability,
            out_triangle_walkable_region_ids,
            out_unwalkable_components_count);
        return 2;
    }
}
