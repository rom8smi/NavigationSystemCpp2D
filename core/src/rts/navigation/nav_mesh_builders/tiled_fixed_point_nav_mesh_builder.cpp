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
        int tri_base = tile_triangle_bases[tile_index];
        int coords_count = triangle_coords.size();
        int walk_count = triangles_walkability.size();
        int split_size = split_next_triangle.size();
        int max_chain_steps = walk_count + 4;

        for (int i = 0; i < count; i++)
        {
            int local_tri = tiles[tile_index].triangulation_grid_search.trianglesByCells[start + i];
            int cur = tri_base + local_tri;
            int chain_steps = 0;
            while (cur >= 0 && cur < walk_count && chain_steps < max_chain_steps)
            {
                bool walk_ok = true;
                if (filter_walkability)
                {
                    int w = triangles_walkability[cur];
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
