#include "fixed_point_grid_nav_mesh_builder.hpp"
#include "rts/debug/debug.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    FixedPointGridNavMeshBuilder::FixedPointGridNavMeshBuilder()
    {
        origin_x = 0.0;
        origin_y = 0.0;
        coordinate_scale = 1.0;
        inverse_coordinate_scale = 1.0;
        bounds_width_fixed = 1;
        bounds_height_fixed = 1;
        grid_active_buckets = 0;
        grid_bucket_mask = 0;
    }

    int64_t FixedPointGridNavMeshBuilder::AbsInt64(int64_t value)
    {
        return value < 0 ? -value : value;
    }

    int64_t FixedPointGridNavMeshBuilder::MinInt64(int64_t a, int64_t b)
    {
        return a < b ? a : b;
    }

    int64_t FixedPointGridNavMeshBuilder::MaxInt64(int64_t a, int64_t b)
    {
        return a > b ? a : b;
    }

    int64_t FixedPointGridNavMeshBuilder::ClampInt64(int64_t value, int64_t min_value, int64_t max_value)
    {
        if (value < min_value)
        {
            return min_value;
        }
        if (value > max_value)
        {
            return max_value;
        }
        return value;
    }

    int64_t FixedPointGridNavMeshBuilder::RoundDoubleToInt64(double value)
    {
        if (value >= 0.0)
        {
            return (int64_t)(value + 0.5);
        }
        return (int64_t)(value - 0.5);
    }

    int64_t FixedPointGridNavMeshBuilder::OrientCrossProduct(
        int64_t ax,
        int64_t ay,
        int64_t bx,
        int64_t by,
        int64_t cx,
        int64_t cy)
    {
        return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    }

    int FixedPointGridNavMeshBuilder::HashGridCell(int cell_x, int cell_y, int bucket_mask)
    {
        unsigned int h = ((unsigned int)cell_x * 73856093u) ^ ((unsigned int)cell_y * 19349663u);
        return (int)(h & (unsigned int)bucket_mask);
    }

    uint64_t FixedPointGridNavMeshBuilder::HashVertexKey(int64_t x, int64_t y)
    {
        uint64_t h1 = (uint64_t)x * 11400714819323198485ull;
        uint64_t h2 = (uint64_t)y * 14029467366897019727ull;
        uint64_t h = h1 ^ (h2 >> 17) ^ (h2 << 13);
        h ^= (h >> 30);
        h *= 13787848793156543929ull;
        h ^= (h >> 27);
        return h;
    }

    uint64_t FixedPointGridNavMeshBuilder::HashEdgeKey(int u, int v)
    {
        uint64_t packed = ((uint64_t)(uint32_t)u << 32) | (uint64_t)(uint32_t)v;
        packed ^= (packed >> 30);
        packed *= 13787848793156543929ull;
        packed ^= (packed >> 27);
        return packed;
    }

    void FixedPointGridNavMeshBuilder::ClipPolygonAgainstHalfplane(
        int plane_type,
        double plane_value,
        vector<double> &input_x,
        vector<double> &input_y,
        vector<double> &output_x,
        vector<double> &output_y)
    {
        output_x.clear();
        output_y.clear();

        int input_count = input_x.size();
        if (input_count == 0)
        {
            return;
        }

        double previous_x = input_x[input_count - 1];
        double previous_y = input_y[input_count - 1];
        bool previous_inside = false;
        if (plane_type == 0)
        {
            previous_inside = previous_x >= plane_value;
        }
        else if (plane_type == 1)
        {
            previous_inside = previous_x <= plane_value;
        }
        else if (plane_type == 2)
        {
            previous_inside = previous_y >= plane_value;
        }
        else
        {
            previous_inside = previous_y <= plane_value;
        }

        for (int i = 0; i < input_count; i++)
        {
            double current_x = input_x[i];
            double current_y = input_y[i];
            bool current_inside = false;
            if (plane_type == 0)
            {
                current_inside = current_x >= plane_value;
            }
            else if (plane_type == 1)
            {
                current_inside = current_x <= plane_value;
            }
            else if (plane_type == 2)
            {
                current_inside = current_y >= plane_value;
            }
            else
            {
                current_inside = current_y <= plane_value;
            }

            if (current_inside != previous_inside)
            {
                double intersect_x = current_x;
                double intersect_y = current_y;
                if (plane_type == 0 || plane_type == 1)
                {
                    double delta_x = current_x - previous_x;
                    double t = MathUtils::abs(delta_x) > 1e-12 ? (plane_value - previous_x) / delta_x : 0.0;
                    intersect_x = plane_value;
                    intersect_y = previous_y + t * (current_y - previous_y);
                }
                else
                {
                    double delta_y = current_y - previous_y;
                    double t = MathUtils::abs(delta_y) > 1e-12 ? (plane_value - previous_y) / delta_y : 0.0;
                    intersect_x = previous_x + t * (current_x - previous_x);
                    intersect_y = plane_value;
                }
                output_x.push_back(intersect_x);
                output_y.push_back(intersect_y);
            }

            if (current_inside)
            {
                output_x.push_back(current_x);
                output_y.push_back(current_y);
            }

            previous_x = current_x;
            previous_y = current_y;
            previous_inside = current_inside;
        }
    }

    void FixedPointGridNavMeshBuilder::PushWorkingSegment(
        int64_t ax,
        int64_t ay,
        int64_t bx,
        int64_t by,
        int unwalkable_delta,
        int walkable_delta,
        unsigned char is_world_bound,
        unsigned char is_dirty)
    {
        if (ax == bx && ay == by)
        {
            return;
        }
        segment_ax.push_back(ax);
        segment_ay.push_back(ay);
        segment_bx.push_back(bx);
        segment_by.push_back(by);
        segment_unwalkable_delta.push_back(unwalkable_delta);
        segment_walkable_delta.push_back(walkable_delta);
        segment_is_world_bound.push_back(is_world_bound);
        segment_is_dirty.push_back(is_dirty);
    }

    void FixedPointGridNavMeshBuilder::AddSplitPointToSegment(int segment_index, int64_t x, int64_t y)
    {
        int node_index = split_point_x.size();
        split_point_x.push_back(x);
        split_point_y.push_back(y);
        split_point_next.push_back(segment_split_heads[segment_index]);
        segment_split_heads[segment_index] = node_index;
        segment_split_counts[segment_index]++;
    }

    void FixedPointGridNavMeshBuilder::CheckPointSnappedToSegment(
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
        int64_t day)
    {
        if ((px == ax && py == ay) || (px == bx && py == by))
        {
            return;
        }

        if (px >= min_x - 1 && px <= max_x + 1 && py >= min_y - 1 && py <= max_y + 1)
        {
            int64_t max_axis = MaxInt64(AbsInt64(dax), AbsInt64(day));
            int64_t cross = dax * (py - ay) - day * (px - ax);
            if (2 * AbsInt64(cross) <= max_axis)
            {
                int64_t dot = dax * (px - ax) + day * (py - ay);
                int64_t length_square = dax * dax + day * day;
                if (dot > 0 && dot < length_square)
                {
                    AddSplitPointToSegment(segment_index, px, py);
                }
            }
        }
    }

    void FixedPointGridNavMeshBuilder::TestSegmentPair(int i, int j)
    {
        int64_t min_ax = segment_min_x[i];
        int64_t max_ax = segment_max_x[i];
        int64_t min_cx = segment_min_x[j];
        int64_t max_cx = segment_max_x[j];
        if (max_ax + 1 < min_cx || min_ax - 1 > max_cx)
        {
            return;
        }

        int64_t min_ay = segment_min_y[i];
        int64_t max_ay = segment_max_y[i];
        int64_t min_cy = segment_min_y[j];
        int64_t max_cy = segment_max_y[j];
        if (max_ay + 1 < min_cy || min_ay - 1 > max_cy)
        {
            return;
        }

        int64_t ax = segment_ax[i];
        int64_t ay = segment_ay[i];
        int64_t bx = segment_bx[i];
        int64_t by = segment_by[i];

        int64_t cx = segment_ax[j];
        int64_t cy = segment_ay[j];
        int64_t dx = segment_bx[j];
        int64_t dy = segment_by[j];

        int64_t dax = bx - ax;
        int64_t day = by - ay;
        int64_t dcx = dx - cx;
        int64_t dcy = dy - cy;

        CheckPointSnappedToSegment(i, cx, cy, ax, ay, bx, by, min_ax, max_ax, min_ay, max_ay, dax, day);
        CheckPointSnappedToSegment(i, dx, dy, ax, ay, bx, by, min_ax, max_ax, min_ay, max_ay, dax, day);
        CheckPointSnappedToSegment(j, ax, ay, cx, cy, dx, dy, min_cx, max_cx, min_cy, max_cy, dcx, dcy);
        CheckPointSnappedToSegment(j, bx, by, cx, cy, dx, dy, min_cx, max_cx, min_cy, max_cy, dcx, dcy);

        if ((ax == cx && ay == cy) || (ax == dx && ay == dy) || (bx == cx && by == cy) || (bx == dx && by == dy))
        {
            return;
        }

        int64_t orientation_1 = OrientCrossProduct(ax, ay, bx, by, cx, cy);
        int64_t orientation_2 = OrientCrossProduct(ax, ay, bx, by, dx, dy);
        int64_t orientation_3 = OrientCrossProduct(cx, cy, dx, dy, ax, ay);
        int64_t orientation_4 = OrientCrossProduct(cx, cy, dx, dy, bx, by);

        bool straddles_ab = (orientation_1 > 0 && orientation_2 < 0) || (orientation_1 < 0 && orientation_2 > 0);
        bool straddles_cd = (orientation_3 > 0 && orientation_4 < 0) || (orientation_3 < 0 && orientation_4 > 0);

        if (straddles_ab && straddles_cd)
        {
            double denominator = (double)dax * (double)dcy - (double)day * (double)dcx;
            if (MathUtils::abs(denominator) > 1e-12)
            {
                double t = ((double)(cx - ax) * (double)dcy - (double)(cy - ay) * (double)dcx) / denominator;
                int64_t intersection_x = ClampInt64(RoundDoubleToInt64((double)ax + t * (double)dax), 0, bounds_width_fixed);
                int64_t intersection_y = ClampInt64(RoundDoubleToInt64((double)ay + t * (double)day), 0, bounds_height_fixed);

                AddSplitPointToSegment(i, intersection_x, intersection_y);
                AddSplitPointToSegment(j, intersection_x, intersection_y);
            }
        }
    }

    int FixedPointGridNavMeshBuilder::FindOrInsertVertex(int64_t x, int64_t y)
    {
        int table_size = vertex_hash_table.size();
        int table_mask = table_size - 1;
        int slot = (int)(HashVertexKey(x, y) & (uint64_t)table_mask);
        int probe_steps = 0;

        while (probe_steps < table_size)
        {
            int existing = vertex_hash_table[slot];
            if (existing == -1)
            {
                int new_index = vertex_x.size();
                vertex_x.push_back(x);
                vertex_y.push_back(y);
                vertex_hash_table[slot] = new_index;
                return new_index;
            }
            if (vertex_x[existing] == x && vertex_y[existing] == y)
            {
                return existing;
            }
            slot = (slot + 1) & table_mask;
            probe_steps++;
        }

        Debug::log("FixedPointGridNavMeshBuilder vertex hash table probe limit reached");
        int fallback_index = vertex_x.size();
        vertex_x.push_back(x);
        vertex_y.push_back(y);
        return fallback_index;
    }

    void FixedPointGridNavMeshBuilder::InsertCanonicalDirectedEdge(
        int p,
        int q,
        int unwalkable_delta,
        int walkable_delta,
        unsigned char is_world_bound,
        unsigned char is_dirty)
    {
        if (p == q)
        {
            return;
        }

        int u = p;
        int v = q;
        int sign = 1;
        if (p > q)
        {
            u = q;
            v = p;
            sign = -1;
        }

        int signed_unwalkable = sign * unwalkable_delta;
        int signed_walkable = sign * walkable_delta;

        int table_size = edge_hash_table.size();
        int table_mask = table_size - 1;
        int slot = (int)(HashEdgeKey(u, v) & (uint64_t)table_mask);
        int probe_steps = 0;

        while (probe_steps < table_size)
        {
            int existing = edge_hash_table[slot];
            if (existing == -1)
            {
                int new_edge = canonical_edge_u.size();
                canonical_edge_u.push_back(u);
                canonical_edge_v.push_back(v);
                canonical_edge_unwalkable_delta.push_back(signed_unwalkable);
                canonical_edge_walkable_delta.push_back(signed_walkable);
                canonical_edge_is_world_bound.push_back(is_world_bound);
                canonical_edge_is_dirty.push_back(is_dirty);
                edge_hash_table[slot] = new_edge;
                return;
            }
            if (canonical_edge_u[existing] == u && canonical_edge_v[existing] == v)
            {
                canonical_edge_unwalkable_delta[existing] += signed_unwalkable;
                canonical_edge_walkable_delta[existing] += signed_walkable;
                if (is_world_bound != 0)
                {
                    canonical_edge_is_world_bound[existing] = 1;
                }
                if (is_dirty != 0)
                {
                    canonical_edge_is_dirty[existing] = 1;
                }
                return;
            }
            slot = (slot + 1) & table_mask;
            probe_steps++;
        }

        Debug::log("FixedPointGridNavMeshBuilder edge hash table probe limit reached");
    }

    void FixedPointGridNavMeshBuilder::LookupCanonicalEdgeDelta(
        int p,
        int q,
        int &out_unwalkable_delta,
        int &out_walkable_delta)
    {
        out_unwalkable_delta = 0;
        out_walkable_delta = 0;

        if (p == q || edge_hash_table.size() == 0)
        {
            return;
        }

        int u = p;
        int v = q;
        int sign = 1;
        if (p > q)
        {
            u = q;
            v = p;
            sign = -1;
        }

        int table_size = edge_hash_table.size();
        int table_mask = table_size - 1;
        int slot = (int)(HashEdgeKey(u, v) & (uint64_t)table_mask);
        int probe_steps = 0;

        while (probe_steps < table_size)
        {
            int existing = edge_hash_table[slot];
            if (existing == -1)
            {
                return;
            }
            if (canonical_edge_u[existing] == u && canonical_edge_v[existing] == v)
            {
                out_unwalkable_delta = sign * canonical_edge_unwalkable_delta[existing];
                out_walkable_delta = sign * canonical_edge_walkable_delta[existing];
                return;
            }
            slot = (slot + 1) & table_mask;
            probe_steps++;
        }
    }

    void FixedPointGridNavMeshBuilder::BuildArrangement(
        vector<Obstacle> &obstacles,
        Aabb &world_bounds,
        vector<Float2> &out_points,
        vector<ConstraintEdge> &out_constraint_edges,
        int &out_world_bound_corners_count)
    {
        origin_x = (double)world_bounds.minX;
        origin_y = (double)world_bounds.minY;
        double span_x = (double)world_bounds.maxX - origin_x;
        double span_y = (double)world_bounds.maxY - origin_y;
        double max_span = span_x > span_y ? span_x : span_y;
        if (max_span < 1.0)
        {
            max_span = 1.0;
        }

        double max_abs_x = MathUtils::max(MathUtils::abs((double)world_bounds.minX), MathUtils::abs((double)world_bounds.maxX));
        double max_abs_y = MathUtils::max(MathUtils::abs((double)world_bounds.minY), MathUtils::abs((double)world_bounds.maxY));
        double max_abs_coord = MathUtils::max(MathUtils::max(max_abs_x, max_abs_y), 1.0);

        double scale_from_span = 1048576.0 / max_span;
        double scale_from_float_ulp = 1.0 / (max_abs_coord * 1.0e-6);
        coordinate_scale = scale_from_span < scale_from_float_ulp ? scale_from_span : scale_from_float_ulp;
        if (coordinate_scale < 1.0)
        {
            coordinate_scale = 1.0;
        }
        inverse_coordinate_scale = 1.0 / coordinate_scale;

        bounds_width_fixed = MaxInt64(1, RoundDoubleToInt64(span_x * coordinate_scale));
        bounds_height_fixed = MaxInt64(1, RoundDoubleToInt64(span_y * coordinate_scale));

        segment_ax.clear();
        segment_ay.clear();
        segment_bx.clear();
        segment_by.clear();
        segment_unwalkable_delta.clear();
        segment_walkable_delta.clear();
        segment_is_world_bound.clear();
        segment_is_dirty.clear();

        int64_t min_dist_bottom = bounds_height_fixed;
        int64_t min_dist_right = bounds_width_fixed;
        int64_t min_dist_top = bounds_height_fixed;
        int64_t min_dist_left = bounds_width_fixed;
        bool any_obstacle_touches_world_bounds = false;

        int obstacles_count = obstacles.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            int raw_corners_count = obstacles[i].obstacleCorners.size();
            if (raw_corners_count >= 3)
            {
                bool all_corners_inside = true;
                for (int c = 0; c < raw_corners_count; c++)
                {
                    Float2 corner = obstacles[i].obstacleCorners[c];
                    if (corner.x < world_bounds.minX ||
                        corner.x > world_bounds.maxX ||
                        corner.y < world_bounds.minY ||
                        corner.y > world_bounds.maxY)
                    {
                        all_corners_inside = false;
                        any_obstacle_touches_world_bounds = true;
                        break;
                    }
                }

                polygon_x.clear();
                polygon_y.clear();

                if (all_corners_inside)
                {
                    for (int c = 0; c < raw_corners_count; c++)
                    {
                        Float2 corner = obstacles[i].obstacleCorners[c];
                        int64_t ix = ClampInt64(RoundDoubleToInt64(((double)corner.x - origin_x) * coordinate_scale), 0, bounds_width_fixed);
                        int64_t iy = ClampInt64(RoundDoubleToInt64(((double)corner.y - origin_y) * coordinate_scale), 0, bounds_height_fixed);
                        int existing_poly_count = polygon_x.size();
                        if (existing_poly_count == 0 ||
                            ix != polygon_x[existing_poly_count - 1] ||
                            iy != polygon_y[existing_poly_count - 1])
                        {
                            polygon_x.push_back(ix);
                            polygon_y.push_back(iy);
                        }
                    }
                }
                else
                {
                    clip_input_x.clear();
                    clip_input_y.clear();
                    for (int c = 0; c < raw_corners_count; c++)
                    {
                        clip_input_x.push_back((double)obstacles[i].obstacleCorners[c].x);
                        clip_input_y.push_back((double)obstacles[i].obstacleCorners[c].y);
                    }

                    ClipPolygonAgainstHalfplane(0, (double)world_bounds.minX, clip_input_x, clip_input_y, clip_output_x, clip_output_y);
                    ClipPolygonAgainstHalfplane(1, (double)world_bounds.maxX, clip_output_x, clip_output_y, clip_input_x, clip_input_y);
                    ClipPolygonAgainstHalfplane(2, (double)world_bounds.minY, clip_input_x, clip_input_y, clip_output_x, clip_output_y);
                    ClipPolygonAgainstHalfplane(3, (double)world_bounds.maxY, clip_output_x, clip_output_y, clip_input_x, clip_input_y);

                    int clipped_count = clip_input_x.size();
                    if (clipped_count >= 3)
                    {
                        for (int c = 0; c < clipped_count; c++)
                        {
                            int64_t ix = ClampInt64(RoundDoubleToInt64((clip_input_x[c] - origin_x) * coordinate_scale), 0, bounds_width_fixed);
                            int64_t iy = ClampInt64(RoundDoubleToInt64((clip_input_y[c] - origin_y) * coordinate_scale), 0, bounds_height_fixed);
                            int existing_poly_count = polygon_x.size();
                            if (existing_poly_count == 0 ||
                                ix != polygon_x[existing_poly_count - 1] ||
                                iy != polygon_y[existing_poly_count - 1])
                            {
                                polygon_x.push_back(ix);
                                polygon_y.push_back(iy);
                            }
                        }
                    }
                }

                int poly_count = polygon_x.size();
                if (poly_count >= 2 &&
                    polygon_x[0] == polygon_x[poly_count - 1] &&
                    polygon_y[0] == polygon_y[poly_count - 1])
                {
                    polygon_x.pop_back();
                    polygon_y.pop_back();
                    poly_count--;
                }

                if (poly_count >= 3)
                {
                    int64_t area2 = 0;
                    int prev = poly_count - 1;
                    for (int c = 0; c < poly_count; c++)
                    {
                        area2 += polygon_x[prev] * polygon_y[c] - polygon_x[c] * polygon_y[prev];
                        prev = c;

                        int64_t vx = polygon_x[c];
                        int64_t vy = polygon_y[c];
                        if (vx <= 1 || vx >= bounds_width_fixed - 1 || vy <= 1 || vy >= bounds_height_fixed - 1)
                        {
                            any_obstacle_touches_world_bounds = true;
                        }
                        if (vy > 0 && vy < min_dist_bottom)
                        {
                            min_dist_bottom = vy;
                        }
                        if (vy < bounds_height_fixed && (bounds_height_fixed - vy) < min_dist_top)
                        {
                            min_dist_top = bounds_height_fixed - vy;
                        }
                        if (vx > 0 && vx < min_dist_left)
                        {
                            min_dist_left = vx;
                        }
                        if (vx < bounds_width_fixed && (bounds_width_fixed - vx) < min_dist_right)
                        {
                            min_dist_right = bounds_width_fixed - vx;
                        }
                    }

                    if (area2 != 0)
                    {
                        if (area2 < 0)
                        {
                            int half = poly_count / 2;
                            for (int c = 0; c < half; c++)
                            {
                                int opposite_index = poly_count - 1 - c;
                                int64_t swap_x = polygon_x[c];
                                int64_t swap_y = polygon_y[c];
                                polygon_x[c] = polygon_x[opposite_index];
                                polygon_y[c] = polygon_y[opposite_index];
                                polygon_x[opposite_index] = swap_x;
                                polygon_y[opposite_index] = swap_y;
                            }
                        }

                        int unwalkable_delta = obstacles[i].isWalkable ? 0 : 1;
                        int walkable_delta = obstacles[i].isWalkable ? 1 : 0;

                        int prev_corner = poly_count - 1;
                        for (int c = 0; c < poly_count; c++)
                        {
                            PushWorkingSegment(
                                polygon_x[prev_corner],
                                polygon_y[prev_corner],
                                polygon_x[c],
                                polygon_y[c],
                                unwalkable_delta,
                                walkable_delta,
                                0,
                                1);
                            prev_corner = c;
                        }
                    }
                }
            }
        }

        int64_t boundary_start_x[4] = { 0, bounds_width_fixed, bounds_width_fixed, 0 };
        int64_t boundary_start_y[4] = { 0, 0, bounds_height_fixed, bounds_height_fixed };
        int64_t boundary_end_x[4] = { bounds_width_fixed, bounds_width_fixed, 0, 0 };
        int64_t boundary_end_y[4] = { 0, bounds_height_fixed, bounds_height_fixed, 0 };
        int64_t boundary_span[4] = { bounds_width_fixed, bounds_height_fixed, bounds_width_fixed, bounds_height_fixed };
        int64_t boundary_min_dist[4] = { min_dist_bottom, min_dist_right, min_dist_top, min_dist_left };
        int boundary_subdivides[4] = { 0, 0, 0, 0 };

        for (int b = 0; b < 4; b++)
        {
            int subdivide_count = 0;
            if (obstacles_count > 0 && boundary_min_dist[b] > 0 && boundary_min_dist[b] < boundary_span[b])
            {
                subdivide_count = (int)(boundary_span[b] / (2 * boundary_min_dist[b]));
                if (subdivide_count > 5)
                {
                    subdivide_count = 5;
                }
            }
            boundary_subdivides[b] = subdivide_count;

            if (any_obstacle_touches_world_bounds)
            {
                int64_t previous_x = boundary_start_x[b];
                int64_t previous_y = boundary_start_y[b];
                for (int s = 0; s < subdivide_count; s++)
                {
                    int64_t sub_x = boundary_start_x[b] + ((boundary_end_x[b] - boundary_start_x[b]) * (int64_t)(s + 1)) / (int64_t)(subdivide_count + 1);
                    int64_t sub_y = boundary_start_y[b] + ((boundary_end_y[b] - boundary_start_y[b]) * (int64_t)(s + 1)) / (int64_t)(subdivide_count + 1);
                    PushWorkingSegment(previous_x, previous_y, sub_x, sub_y, 0, 0, 1, 1);
                    previous_x = sub_x;
                    previous_y = sub_y;
                }
                PushWorkingSegment(previous_x, previous_y, boundary_end_x[b], boundary_end_y[b], 0, 0, 1, 1);
            }
        }

        vertex_x.clear();
        vertex_y.clear();
        canonical_edge_u.clear();
        canonical_edge_v.clear();
        canonical_edge_unwalkable_delta.clear();
        canonical_edge_walkable_delta.clear();
        canonical_edge_is_world_bound.clear();
        canonical_edge_is_dirty.clear();

        const int max_snap_passes = 4;
        const int max_cells_per_segment = 36;

        for (int pass = 0; pass < max_snap_passes; pass++)
        {
            int segments_count = segment_ax.size();
            if (segments_count == 0)
            {
                break;
            }

            bool filter_by_dirty = pass > 0;
            int dirty_segments_count = 0;
            int64_t dirty_min_x = bounds_width_fixed;
            int64_t dirty_max_x = 0;
            int64_t dirty_min_y = bounds_height_fixed;
            int64_t dirty_max_y = 0;

            if (filter_by_dirty)
            {
                for (int i = 0; i < segments_count; i++)
                {
                    if (segment_is_dirty[i] != 0)
                    {
                        dirty_segments_count++;
                        int64_t s_min_x = MinInt64(segment_ax[i], segment_bx[i]);
                        int64_t s_max_x = MaxInt64(segment_ax[i], segment_bx[i]);
                        int64_t s_min_y = MinInt64(segment_ay[i], segment_by[i]);
                        int64_t s_max_y = MaxInt64(segment_ay[i], segment_by[i]);
                        if (s_min_x < dirty_min_x)
                        {
                            dirty_min_x = s_min_x;
                        }
                        if (s_max_x > dirty_max_x)
                        {
                            dirty_max_x = s_max_x;
                        }
                        if (s_min_y < dirty_min_y)
                        {
                            dirty_min_y = s_min_y;
                        }
                        if (s_max_y > dirty_max_y)
                        {
                            dirty_max_y = s_max_y;
                        }
                    }
                }
                if (dirty_segments_count == 0)
                {
                    break;
                }
                dirty_min_x -= 1;
                dirty_max_x += 1;
                dirty_min_y -= 1;
                dirty_max_y += 1;
            }

            split_point_x.clear();
            split_point_y.clear();
            split_point_next.clear();
            segment_split_heads.resize(segments_count);
            segment_split_counts.resize(segments_count);
            segment_cell_offsets.resize(segments_count);
            segment_cell_counts.resize(segments_count);
            segment_is_long.resize(segments_count);
            segment_visited_stamps.resize(segments_count);
            segment_min_x.resize(segments_count);
            segment_max_x.resize(segments_count);
            segment_min_y.resize(segments_count);
            segment_max_y.resize(segments_count);

            for (int i = 0; i < segments_count; i++)
            {
                segment_split_heads[i] = -1;
                segment_split_counts[i] = 0;
                segment_cell_offsets[i] = 0;
                segment_cell_counts[i] = 0;
                segment_is_long[i] = 0;
                segment_visited_stamps[i] = 0;
            }

            int64_t length_sum = 0;
            int non_bound_segments = 0;
            for (int i = 0; i < segments_count; i++)
            {
                if (segment_is_world_bound[i] == 0)
                {
                    int64_t span = MaxInt64(AbsInt64(segment_bx[i] - segment_ax[i]), AbsInt64(segment_by[i] - segment_ay[i]));
                    length_sum += span;
                    non_bound_segments++;
                }
            }

            int64_t max_world_dim = MaxInt64(bounds_width_fixed, bounds_height_fixed);
            int64_t min_cell_size = MaxInt64(16, max_world_dim / 256);
            int64_t max_cell_size = MaxInt64(64, max_world_dim / 8);
            int64_t average_span = non_bound_segments > 0 ? (length_sum / non_bound_segments) : min_cell_size;
            int64_t cell_size = ClampInt64((average_span * 3) / 2, min_cell_size, max_cell_size);
            if (cell_size < 16)
            {
                cell_size = 16;
            }

            grid_entry_cell_x.clear();
            grid_entry_cell_y.clear();
            grid_entry_segment.clear();
            long_segments.clear();

            for (int i = 0; i < segments_count; i++)
            {
                int64_t min_x = MinInt64(segment_ax[i], segment_bx[i]);
                int64_t max_x = MaxInt64(segment_ax[i], segment_bx[i]);
                int64_t min_y = MinInt64(segment_ay[i], segment_by[i]);
                int64_t max_y = MaxInt64(segment_ay[i], segment_by[i]);

                segment_min_x[i] = min_x;
                segment_max_x[i] = max_x;
                segment_min_y[i] = min_y;
                segment_max_y[i] = max_y;

                bool include_segment = true;
                if (filter_by_dirty && segment_is_dirty[i] == 0)
                {
                    if (max_x < dirty_min_x || min_x > dirty_max_x || max_y < dirty_min_y || min_y > dirty_max_y)
                    {
                        include_segment = false;
                    }
                }

                if (include_segment)
                {
                    int cx0 = (int)(ClampInt64(min_x - 1, 0, bounds_width_fixed) / cell_size);
                    int cx1 = (int)(ClampInt64(max_x + 1, 0, bounds_width_fixed) / cell_size);
                    int cy0 = (int)(ClampInt64(min_y - 1, 0, bounds_height_fixed) / cell_size);
                    int cy1 = (int)(ClampInt64(max_y + 1, 0, bounds_height_fixed) / cell_size);

                    int64_t span_cells_x = (int64_t)(cx1 - cx0 + 1);
                    int64_t span_cells_y = (int64_t)(cy1 - cy0 + 1);
                    if (span_cells_x * span_cells_y <= max_cells_per_segment)
                    {
                        segment_cell_offsets[i] = grid_entry_segment.size();
                        segment_cell_counts[i] = (int)(span_cells_x * span_cells_y);
                        for (int cx = cx0; cx <= cx1; cx++)
                        {
                            for (int cy = cy0; cy <= cy1; cy++)
                            {
                                grid_entry_cell_x.push_back(cx);
                                grid_entry_cell_y.push_back(cy);
                                grid_entry_segment.push_back(i);
                            }
                        }
                    }
                    else
                    {
                        segment_is_long[i] = 1;
                        long_segments.push_back(i);
                    }
                }
            }

            int entries_count = grid_entry_segment.size();
            if (entries_count > 0)
            {
                const int max_grid_buckets = 1 << 22;
                int target_minimum_buckets = entries_count > (max_grid_buckets / 2) ? max_grid_buckets : entries_count * 2;
                int target_buckets = 64;
                int power_steps = 0;
                while (target_buckets < target_minimum_buckets && target_buckets < max_grid_buckets && power_steps < 32)
                {
                    target_buckets = target_buckets * 2;
                    power_steps++;
                }

                grid_active_buckets = target_buckets;
                grid_bucket_mask = target_buckets - 1;

                if ((int)grid_bucket_starts.size() < target_buckets + 1)
                {
                    grid_bucket_starts.resize(target_buckets + 1);
                }
                if ((int)grid_bucket_cursors.size() < target_buckets)
                {
                    grid_bucket_cursors.resize(target_buckets);
                }
                for (int b = 0; b < target_buckets; b++)
                {
                    grid_bucket_cursors[b] = 0;
                }

                grid_entry_buckets.resize(entries_count);
                grid_sorted_segment.resize(entries_count);
                grid_sorted_cell_x.resize(entries_count);
                grid_sorted_cell_y.resize(entries_count);

                for (int e = 0; e < entries_count; e++)
                {
                    int bucket = HashGridCell(grid_entry_cell_x[e], grid_entry_cell_y[e], grid_bucket_mask);
                    grid_entry_buckets[e] = bucket;
                    grid_bucket_cursors[bucket]++;
                }

                int running = 0;
                for (int b = 0; b < target_buckets; b++)
                {
                    grid_bucket_starts[b] = running;
                    int count = grid_bucket_cursors[b];
                    grid_bucket_cursors[b] = running;
                    running += count;
                }
                grid_bucket_starts[target_buckets] = running;

                for (int e = 0; e < entries_count; e++)
                {
                    int bucket = grid_entry_buckets[e];
                    int slot = grid_bucket_cursors[bucket];
                    grid_bucket_cursors[bucket] = slot + 1;
                    grid_sorted_segment[slot] = grid_entry_segment[e];
                    grid_sorted_cell_x[slot] = grid_entry_cell_x[e];
                    grid_sorted_cell_y[slot] = grid_entry_cell_y[e];
                }

                if (!filter_by_dirty)
                {
                    for (int i = 0; i < segments_count; i++)
                    {
                        if (segment_is_long[i] == 0)
                        {
                            int stamp = i + 1;
                            int offset = segment_cell_offsets[i];
                            int cell_count = segment_cell_counts[i];
                            for (int c = 0; c < cell_count; c++)
                            {
                                int entry_index = offset + c;
                                int cell_x = grid_entry_cell_x[entry_index];
                                int cell_y = grid_entry_cell_y[entry_index];
                                int bucket = grid_entry_buckets[entry_index];

                                int slot_start = grid_bucket_starts[bucket];
                                int slot_end = grid_bucket_starts[bucket + 1];
                                for (int slot = slot_start; slot < slot_end; slot++)
                                {
                                    int j = grid_sorted_segment[slot];
                                    if (j > i &&
                                        grid_sorted_cell_x[slot] == cell_x &&
                                        grid_sorted_cell_y[slot] == cell_y &&
                                        segment_visited_stamps[j] != stamp)
                                    {
                                        segment_visited_stamps[j] = stamp;
                                        TestSegmentPair(i, j);
                                    }
                                }
                            }
                        }
                    }
                }
                else
                {
                    for (int i = 0; i < segments_count; i++)
                    {
                        if (segment_is_dirty[i] != 0 && segment_is_long[i] == 0)
                        {
                            int stamp = i + 1;
                            int offset = segment_cell_offsets[i];
                            int cell_count = segment_cell_counts[i];
                            for (int c = 0; c < cell_count; c++)
                            {
                                int entry_index = offset + c;
                                int cell_x = grid_entry_cell_x[entry_index];
                                int cell_y = grid_entry_cell_y[entry_index];
                                int bucket = grid_entry_buckets[entry_index];

                                int slot_start = grid_bucket_starts[bucket];
                                int slot_end = grid_bucket_starts[bucket + 1];
                                for (int slot = slot_start; slot < slot_end; slot++)
                                {
                                    int j = grid_sorted_segment[slot];
                                    if ((segment_is_dirty[j] == 0 || j > i) &&
                                        grid_sorted_cell_x[slot] == cell_x &&
                                        grid_sorted_cell_y[slot] == cell_y &&
                                        segment_visited_stamps[j] != stamp)
                                    {
                                        segment_visited_stamps[j] = stamp;
                                        TestSegmentPair(i, j);
                                    }
                                }
                            }
                        }
                    }
                }
            }

            int long_segments_count = long_segments.size();
            if (!filter_by_dirty)
            {
                for (int l = 0; l < long_segments_count; l++)
                {
                    int long_segment = long_segments[l];
                    for (int j = 0; j < segments_count; j++)
                    {
                        if (j != long_segment)
                        {
                            bool already_tested_pair = segment_is_long[j] != 0 && j < long_segment;
                            if (!already_tested_pair)
                            {
                                TestSegmentPair(long_segment, j);
                            }
                        }
                    }
                }
            }
            else
            {
                for (int l = 0; l < long_segments_count; l++)
                {
                    int long_segment = long_segments[l];
                    if (segment_is_dirty[long_segment] != 0)
                    {
                        for (int j = 0; j < segments_count; j++)
                        {
                            if (j != long_segment)
                            {
                                bool already_tested_pair = segment_is_long[j] != 0 && segment_is_dirty[j] != 0 && j < long_segment;
                                if (!already_tested_pair)
                                {
                                    TestSegmentPair(long_segment, j);
                                }
                            }
                        }
                    }
                    else
                    {
                        for (int j = 0; j < segments_count; j++)
                        {
                            if (segment_is_dirty[j] != 0 && segment_is_long[j] == 0)
                            {
                                TestSegmentPair(long_segment, j);
                            }
                        }
                    }
                }
            }

            int total_splits = split_point_x.size();
            if (filter_by_dirty && total_splits == 0)
            {
                break;
            }

            int maximum_vertices = segments_count * 2 + total_splits + 8;
            int vertex_table_size = 64;
            const int max_hash_table_size = 1 << 23;
            int target_vertex_table = maximum_vertices > (max_hash_table_size / 2) ? max_hash_table_size : maximum_vertices * 2;
            int vertex_power_steps = 0;
            while (vertex_table_size < target_vertex_table && vertex_table_size < max_hash_table_size && vertex_power_steps < 32)
            {
                vertex_table_size = vertex_table_size * 2;
                vertex_power_steps++;
            }

            vertex_x.clear();
            vertex_y.clear();
            vertex_hash_table.resize(vertex_table_size);
            for (int h = 0; h < vertex_table_size; h++)
            {
                vertex_hash_table[h] = -1;
            }

            int maximum_edges = segments_count + total_splits + 8;
            int edge_table_size = 64;
            int target_edge_table = maximum_edges > (max_hash_table_size / 2) ? max_hash_table_size : maximum_edges * 2;
            int edge_power_steps = 0;
            while (edge_table_size < target_edge_table && edge_table_size < max_hash_table_size && edge_power_steps < 32)
            {
                edge_table_size = edge_table_size * 2;
                edge_power_steps++;
            }

            canonical_edge_u.clear();
            canonical_edge_v.clear();
            canonical_edge_unwalkable_delta.clear();
            canonical_edge_walkable_delta.clear();
            canonical_edge_is_world_bound.clear();
            canonical_edge_is_dirty.clear();
            edge_hash_table.resize(edge_table_size);
            for (int h = 0; h < edge_table_size; h++)
            {
                edge_hash_table[h] = -1;
            }

            for (int i = 0; i < segments_count; i++)
            {
                int64_t ax = segment_ax[i];
                int64_t ay = segment_ay[i];
                int64_t bx = segment_bx[i];
                int64_t by = segment_by[i];
                int unwalkable_delta = segment_unwalkable_delta[i];
                int walkable_delta = segment_walkable_delta[i];
                unsigned char is_world_bound = segment_is_world_bound[i];

                int splits_count = segment_split_counts[i];
                if (splits_count == 0)
                {
                    int p = FindOrInsertVertex(ax, ay);
                    int q = FindOrInsertVertex(bx, by);
                    InsertCanonicalDirectedEdge(p, q, unwalkable_delta, walkable_delta, is_world_bound, 0);
                }
                else
                {
                    temporary_split_x.resize(splits_count);
                    temporary_split_y.resize(splits_count);
                    temporary_split_projection.resize(splits_count);
                    temporary_split_order.resize(splits_count);

                    int64_t dax = bx - ax;
                    int64_t day = by - ay;
                    int node = segment_split_heads[i];
                    int collected = 0;
                    int max_collect_steps = splits_count + 4;
                    int collect_steps = 0;
                    while (node != -1 && collected < splits_count && collect_steps < max_collect_steps)
                    {
                        collect_steps++;
                        int64_t sx = split_point_x[node];
                        int64_t sy = split_point_y[node];
                        temporary_split_x[collected] = sx;
                        temporary_split_y[collected] = sy;
                        temporary_split_projection[collected] = dax * (sx - ax) + day * (sy - ay);
                        temporary_split_order[collected] = collected;
                        collected++;
                        node = split_point_next[node];
                    }

                    for (int a = 1; a < collected; a++)
                    {
                        int key_index = temporary_split_order[a];
                        int64_t key_proj = temporary_split_projection[key_index];
                        int b = a - 1;
                        int shift_steps = 0;
                        while (b >= 0 && temporary_split_projection[temporary_split_order[b]] > key_proj && shift_steps < collected)
                        {
                            temporary_split_order[b + 1] = temporary_split_order[b];
                            b--;
                            shift_steps++;
                        }
                        temporary_split_order[b + 1] = key_index;
                    }

                    int previous_vertex = FindOrInsertVertex(ax, ay);
                    int end_vertex = FindOrInsertVertex(bx, by);
                    for (int s = 0; s < collected; s++)
                    {
                        int order_index = temporary_split_order[s];
                        int split_vertex = FindOrInsertVertex(temporary_split_x[order_index], temporary_split_y[order_index]);
                        if (split_vertex != previous_vertex && split_vertex != end_vertex)
                        {
                            InsertCanonicalDirectedEdge(previous_vertex, split_vertex, unwalkable_delta, walkable_delta, is_world_bound, 1);
                            previous_vertex = split_vertex;
                        }
                    }
                    InsertCanonicalDirectedEdge(previous_vertex, end_vertex, unwalkable_delta, walkable_delta, is_world_bound, 1);
                }
            }

            if (total_splits == 0)
            {
                break;
            }

            if (pass + 1 < max_snap_passes)
            {
                segment_ax.clear();
                segment_ay.clear();
                segment_bx.clear();
                segment_by.clear();
                segment_unwalkable_delta.clear();
                segment_walkable_delta.clear();
                segment_is_world_bound.clear();
                segment_is_dirty.clear();

                int canonical_edges_count = canonical_edge_u.size();
                for (int e = 0; e < canonical_edges_count; e++)
                {
                    if (canonical_edge_unwalkable_delta[e] != 0 ||
                        canonical_edge_walkable_delta[e] != 0 ||
                        canonical_edge_is_world_bound[e] != 0)
                    {
                        int u = canonical_edge_u[e];
                        int v = canonical_edge_v[e];
                        PushWorkingSegment(
                            vertex_x[u],
                            vertex_y[u],
                            vertex_x[v],
                            vertex_y[v],
                            canonical_edge_unwalkable_delta[e],
                            canonical_edge_walkable_delta[e],
                            canonical_edge_is_world_bound[e],
                            canonical_edge_is_dirty[e]);
                    }
                }
            }
        }

        int raw_vertices_count = vertex_x.size();
        int canonical_edges_count = canonical_edge_u.size();

        compacted_vertex_map.resize(raw_vertices_count);
        for (int v = 0; v < raw_vertices_count; v++)
        {
            compacted_vertex_map[v] = -1;
        }

        compacted_vertex_x.clear();
        compacted_vertex_y.clear();
        out_constraint_edges.clear();

        if (!any_obstacle_touches_world_bounds)
        {
            for (int b = 0; b < 4; b++)
            {
                compacted_vertex_x.push_back(boundary_start_x[b]);
                compacted_vertex_y.push_back(boundary_start_y[b]);

                int subdivide_count = boundary_subdivides[b];
                for (int s = 0; s < subdivide_count; s++)
                {
                    int64_t sub_x = boundary_start_x[b] + ((boundary_end_x[b] - boundary_start_x[b]) * (int64_t)(s + 1)) / (int64_t)(subdivide_count + 1);
                    int64_t sub_y = boundary_start_y[b] + ((boundary_end_y[b] - boundary_start_y[b]) * (int64_t)(s + 1)) / (int64_t)(subdivide_count + 1);
                    compacted_vertex_x.push_back(sub_x);
                    compacted_vertex_y.push_back(sub_y);
                }
            }

            out_world_bound_corners_count = compacted_vertex_x.size();
            for (int b_v = 0; b_v < out_world_bound_corners_count; b_v++)
            {
                int next_v = b_v + 1;
                if (next_v == out_world_bound_corners_count)
                {
                    next_v = 0;
                }
                out_constraint_edges.push_back(ConstraintEdge{
                    .p = b_v,
                    .q = next_v});
            }
        }
        else
        {
            vertex_on_obstacle.resize(raw_vertices_count);
            for (int v = 0; v < raw_vertices_count; v++)
            {
                vertex_on_obstacle[v] = 0;
            }

            for (int e = 0; e < canonical_edges_count; e++)
            {
                if (canonical_edge_unwalkable_delta[e] != 0 || canonical_edge_walkable_delta[e] != 0)
                {
                    vertex_on_obstacle[canonical_edge_u[e]] = 1;
                    vertex_on_obstacle[canonical_edge_v[e]] = 1;
                }
            }

            for (int e = 0; e < canonical_edges_count; e++)
            {
                if (canonical_edge_is_world_bound[e] != 0)
                {
                    int old_u = canonical_edge_u[e];
                    if (vertex_on_obstacle[old_u] == 0 && compacted_vertex_map[old_u] == -1)
                    {
                        compacted_vertex_map[old_u] = compacted_vertex_x.size();
                        compacted_vertex_x.push_back(vertex_x[old_u]);
                        compacted_vertex_y.push_back(vertex_y[old_u]);
                    }

                    int old_v = canonical_edge_v[e];
                    if (vertex_on_obstacle[old_v] == 0 && compacted_vertex_map[old_v] == -1)
                    {
                        compacted_vertex_map[old_v] = compacted_vertex_x.size();
                        compacted_vertex_x.push_back(vertex_x[old_v]);
                        compacted_vertex_y.push_back(vertex_y[old_v]);
                    }
                }
            }
            out_world_bound_corners_count = compacted_vertex_x.size();
        }

        int kept_edges_write = 0;
        int non_zero_delta_edges = 0;
        for (int e = 0; e < canonical_edges_count; e++)
        {
            bool has_delta = canonical_edge_unwalkable_delta[e] != 0 || canonical_edge_walkable_delta[e] != 0;
            if (has_delta || (any_obstacle_touches_world_bounds && canonical_edge_is_world_bound[e] != 0))
            {
                int old_u = canonical_edge_u[e];
                int old_v = canonical_edge_v[e];

                int new_u = compacted_vertex_map[old_u];
                if (new_u == -1)
                {
                    new_u = compacted_vertex_x.size();
                    compacted_vertex_map[old_u] = new_u;
                    compacted_vertex_x.push_back(vertex_x[old_u]);
                    compacted_vertex_y.push_back(vertex_y[old_u]);
                }

                int new_v = compacted_vertex_map[old_v];
                if (new_v == -1)
                {
                    new_v = compacted_vertex_x.size();
                    compacted_vertex_map[old_v] = new_v;
                    compacted_vertex_x.push_back(vertex_x[old_v]);
                    compacted_vertex_y.push_back(vertex_y[old_v]);
                }

                if (new_u > new_v)
                {
                    int swap_index = new_u;
                    new_u = new_v;
                    new_v = swap_index;
                    canonical_edge_unwalkable_delta[e] = -canonical_edge_unwalkable_delta[e];
                    canonical_edge_walkable_delta[e] = -canonical_edge_walkable_delta[e];
                }

                canonical_edge_u[kept_edges_write] = new_u;
                canonical_edge_v[kept_edges_write] = new_v;
                canonical_edge_unwalkable_delta[kept_edges_write] = canonical_edge_unwalkable_delta[e];
                canonical_edge_walkable_delta[kept_edges_write] = canonical_edge_walkable_delta[e];
                canonical_edge_is_world_bound[kept_edges_write] = canonical_edge_is_world_bound[e];
                kept_edges_write++;

                if (has_delta)
                {
                    non_zero_delta_edges++;
                }

                out_constraint_edges.push_back(ConstraintEdge{
                    .p = new_u,
                    .q = new_v});
            }
        }

        canonical_edge_u.resize(kept_edges_write);
        canonical_edge_v.resize(kept_edges_write);
        canonical_edge_unwalkable_delta.resize(kept_edges_write);
        canonical_edge_walkable_delta.resize(kept_edges_write);
        canonical_edge_is_world_bound.resize(kept_edges_write);

        int final_vertices_count = compacted_vertex_x.size();
        out_points.resize(final_vertices_count);
        for (int v = 0; v < final_vertices_count; v++)
        {
            float px = (float)(origin_x + (double)compacted_vertex_x[v] * inverse_coordinate_scale);
            float py = (float)(origin_y + (double)compacted_vertex_y[v] * inverse_coordinate_scale);
            out_points[v] = Float2(px, py);
        }

        if (non_zero_delta_edges == 0)
        {
            edge_hash_table.clear();
            return;
        }

        const int max_edge_table_size = 1 << 23;
        int final_edge_table_size = 64;
        int target_final_edge_table = non_zero_delta_edges > (max_edge_table_size / 2) ? max_edge_table_size : (non_zero_delta_edges + 8) * 2;
        int final_edge_power_steps = 0;
        while (final_edge_table_size < target_final_edge_table && final_edge_table_size < max_edge_table_size && final_edge_power_steps < 32)
        {
            final_edge_table_size = final_edge_table_size * 2;
            final_edge_power_steps++;
        }

        edge_hash_table.resize(final_edge_table_size);
        for (int h = 0; h < final_edge_table_size; h++)
        {
            edge_hash_table[h] = -1;
        }
        int final_edge_mask = final_edge_table_size - 1;
        for (int e = 0; e < kept_edges_write; e++)
        {
            if (canonical_edge_unwalkable_delta[e] != 0 || canonical_edge_walkable_delta[e] != 0)
            {
                int slot = (int)(HashEdgeKey(canonical_edge_u[e], canonical_edge_v[e]) & (uint64_t)final_edge_mask);
                int probe_steps = 0;
                while (probe_steps < final_edge_table_size)
                {
                    if (edge_hash_table[slot] == -1)
                    {
                        edge_hash_table[slot] = e;
                        break;
                    }
                    slot = (slot + 1) & final_edge_mask;
                    probe_steps++;
                }
            }
        }
    }

    int FixedPointGridNavMeshBuilder::ResolveWalkabilityAndComponents(
        Delaunator &delaunator,
        BoolSet &constrained_edges,
        vector<Float2> &all_points,
        vector<int> &out_triangles_walkability,
        vector<bool> &out_edges_walkability,
        vector<int> &out_triangle_walkable_region_ids)
    {
        int triangles_count = delaunator.trianglesLen / 3;
        out_triangles_walkability.resize(triangles_count);
        out_triangle_walkable_region_ids.resize(triangles_count);
        out_edges_walkability.resize(delaunator.trianglesLen);

        for (int e = 0; e < delaunator.trianglesLen; e++)
        {
            out_edges_walkability[e] = true;
        }

        if (triangles_count == 0)
        {
            return 0;
        }

        if (edge_hash_table.size() == 0)
        {
            for (int t = 0; t < triangles_count; t++)
            {
                out_triangles_walkability[t] = -1;
                out_triangle_walkable_region_ids[t] = 0;
            }
            return 0;
        }

        int largest_area_triangle = 0;
        double largest_abs_area2 = -1.0;
        for (int t = 0; t < triangles_count; t++)
        {
            int e0 = 3 * t;
            Float2 p0 = all_points[delaunator.triangles[e0]];
            Float2 p1 = all_points[delaunator.triangles[e0 + 1]];
            Float2 p2 = all_points[delaunator.triangles[e0 + 2]];
            double area2 = ((double)p1.x - (double)p0.x) * ((double)p2.y - (double)p0.y) -
                           ((double)p1.y - (double)p0.y) * ((double)p2.x - (double)p0.x);
            double abs_area2 = MathUtils::abs(area2);
            if (abs_area2 > largest_abs_area2)
            {
                largest_abs_area2 = abs_area2;
                largest_area_triangle = t;
            }
            if (abs_area2 > 1e-6)
            {
                break;
            }
        }

        int best_e0 = 3 * largest_area_triangle;
        Float2 bp0 = all_points[delaunator.triangles[best_e0]];
        Float2 bp1 = all_points[delaunator.triangles[best_e0 + 1]];
        Float2 bp2 = all_points[delaunator.triangles[best_e0 + 2]];
        double best_area2 = ((double)bp1.x - (double)bp0.x) * ((double)bp2.y - (double)bp0.y) -
                            ((double)bp1.y - (double)bp0.y) * ((double)bp2.x - (double)bp0.x);
        int triangle_orientation_sign = best_area2 < 0.0 ? 1 : -1;

        triangle_unwalkable_winding.resize(triangles_count);
        triangle_walkable_winding.resize(triangles_count);
        for (int t = 0; t < triangles_count; t++)
        {
            out_triangles_walkability[t] = -2;
            out_triangle_walkable_region_ids[t] = -1;
        }

        int constrained_edges_size = constrained_edges.bs.size();
        bfs_queue.clear();
        for (int e = 0; e < delaunator.trianglesLen; e++)
        {
            if (delaunator.halfedges[e] == -1)
            {
                int triangle = Delaunator::TriangleOfEdge(e);
                if (out_triangles_walkability[triangle] == -2)
                {
                    int delta_unwalkable = 0;
                    int delta_walkable = 0;
                    if (e < constrained_edges_size && constrained_edges.Has(e))
                    {
                        int next_e = Delaunator::NextHalfedge(e);
                        int p = delaunator.triangles[e];
                        int q = delaunator.triangles[next_e];
                        LookupCanonicalEdgeDelta(p, q, delta_unwalkable, delta_walkable);
                    }

                    int initial_unwalkable = -triangle_orientation_sign * delta_unwalkable;
                    int initial_walkable = -triangle_orientation_sign * delta_walkable;
                    triangle_unwalkable_winding[triangle] = initial_unwalkable;
                    triangle_walkable_winding[triangle] = initial_walkable;
                    out_triangles_walkability[triangle] = (initial_unwalkable <= 0 || initial_walkable > 0) ? -1 : -3;
                    bfs_queue.push_back(triangle);
                }
            }
        }

        int queue_head = 0;
        int bfs_steps = 0;
        int max_bfs_steps = triangles_count * 2 + 64;
        while (queue_head < (int)bfs_queue.size())
        {
            if (bfs_steps >= max_bfs_steps)
            {
                Debug::log("FixedPointGridNavMeshBuilder winding BFS step limit reached");
                break;
            }
            bfs_steps++;

            int current_triangle = bfs_queue[queue_head];
            queue_head++;
            int current_unwalkable = triangle_unwalkable_winding[current_triangle];
            int current_walkable = triangle_walkable_winding[current_triangle];

            for (int k = 0; k < 3; k++)
            {
                int e = 3 * current_triangle + k;
                int opposite = delaunator.halfedges[e];
                if (opposite >= 0)
                {
                    int adjacent_triangle = Delaunator::TriangleOfEdge(opposite);
                    if (out_triangles_walkability[adjacent_triangle] == -2)
                    {
                        int delta_unwalkable = 0;
                        int delta_walkable = 0;
                        if (e < constrained_edges_size && constrained_edges.Has(e))
                        {
                            int next_e = Delaunator::NextHalfedge(e);
                            int p = delaunator.triangles[e];
                            int q = delaunator.triangles[next_e];
                            LookupCanonicalEdgeDelta(p, q, delta_unwalkable, delta_walkable);
                        }

                        int adjacent_unwalkable = current_unwalkable + triangle_orientation_sign * delta_unwalkable;
                        int adjacent_walkable = current_walkable + triangle_orientation_sign * delta_walkable;
                        triangle_unwalkable_winding[adjacent_triangle] = adjacent_unwalkable;
                        triangle_walkable_winding[adjacent_triangle] = adjacent_walkable;
                        out_triangles_walkability[adjacent_triangle] = (adjacent_unwalkable <= 0 || adjacent_walkable > 0) ? -1 : -3;
                        bfs_queue.push_back(adjacent_triangle);
                    }
                }
            }
        }

        int unwalkable_components_count = 0;
        int walkable_regions_count = 0;
        for (int t = 0; t < triangles_count; t++)
        {
            int status = out_triangles_walkability[t];
            if (status == -2)
            {
                out_triangles_walkability[t] = -1;
                status = -1;
            }

            if (status == -3)
            {
                int component_id = unwalkable_components_count;
                unwalkable_components_count++;
                out_triangles_walkability[t] = component_id;

                bfs_queue.clear();
                bfs_queue.push_back(t);
                int component_head = 0;
                int component_steps = 0;
                while (component_head < (int)bfs_queue.size())
                {
                    if (component_steps >= max_bfs_steps)
                    {
                        Debug::log("FixedPointGridNavMeshBuilder unwalkable component BFS limit reached");
                        break;
                    }
                    component_steps++;

                    int current_triangle = bfs_queue[component_head];
                    component_head++;

                    for (int k = 0; k < 3; k++)
                    {
                        int e = 3 * current_triangle + k;
                        int opposite = delaunator.halfedges[e];
                        if (opposite >= 0)
                        {
                            int adjacent_triangle = Delaunator::TriangleOfEdge(opposite);
                            int adj_status = out_triangles_walkability[adjacent_triangle];
                            if (adj_status != -1 && adj_status != -2)
                            {
                                out_edges_walkability[e] = false;
                                out_edges_walkability[opposite] = false;
                                if (adj_status == -3)
                                {
                                    out_triangles_walkability[adjacent_triangle] = component_id;
                                    bfs_queue.push_back(adjacent_triangle);
                                }
                            }
                        }
                        else
                        {
                            out_edges_walkability[e] = false;
                        }
                    }
                }
            }
            else if (status == -1 && out_triangle_walkable_region_ids[t] == -1)
            {
                int region_id = walkable_regions_count;
                walkable_regions_count++;
                out_triangle_walkable_region_ids[t] = region_id;

                bfs_queue.clear();
                bfs_queue.push_back(t);
                int region_head = 0;
                int region_steps = 0;
                while (region_head < (int)bfs_queue.size())
                {
                    if (region_steps >= max_bfs_steps)
                    {
                        Debug::log("FixedPointGridNavMeshBuilder walkable region BFS limit reached");
                        break;
                    }
                    region_steps++;

                    int current_triangle = bfs_queue[region_head];
                    region_head++;

                    for (int k = 0; k < 3; k++)
                    {
                        int e = 3 * current_triangle + k;
                        int opposite = delaunator.halfedges[e];
                        if (opposite >= 0)
                        {
                            int adjacent_triangle = Delaunator::TriangleOfEdge(opposite);
                            if (out_triangles_walkability[adjacent_triangle] == -1 &&
                                out_triangle_walkable_region_ids[adjacent_triangle] == -1)
                            {
                                out_triangle_walkable_region_ids[adjacent_triangle] = region_id;
                                bfs_queue.push_back(adjacent_triangle);
                            }
                        }
                    }
                }
            }
        }

        return unwalkable_components_count;
    }
}
