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
        has_static_cache = false;
        cached_static_obstacles_count = 0;
        cached_static_obstacles_version = -1;
        cached_static_bounds = Aabb{
            .minX = 0.0f,
            .maxX = 0.0f,
            .minY = 0.0f,
            .maxY = 0.0f};
        cached_static_min_dist_bottom = 1;
        cached_static_min_dist_right = 1;
        cached_static_min_dist_top = 1;
        cached_static_min_dist_left = 1;
        cached_static_touches_world_bounds = false;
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

    int FixedPointGridNavMeshBuilder::ClampInt(int value, int min_value, int max_value)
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

    double FixedPointGridNavMeshBuilder::ClampDouble(double value, double min_value, double max_value)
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

    bool FixedPointGridNavMeshBuilder::IsPolygonStrictlyConvex(
        const vector<int64_t> &xs,
        const vector<int64_t> &ys,
        int start,
        int count,
        int64_t area2,
        int64_t poly_width,
        int64_t poly_height)
    {
        if (count < 3)
        {
            return false;
        }
        if (area2 <= 4 * MaxInt64(poly_width, poly_height))
        {
            return false;
        }

        int local_minima_count = 0;
        for (int c = 0; c < count; c++)
        {
            int prev_idx = c == 0 ? (count - 1) : (c - 1);
            int next_idx = (c + 1 == count) ? 0 : (c + 1);

            int64_t px = xs[start + prev_idx];
            int64_t py = ys[start + prev_idx];
            int64_t cx = xs[start + c];
            int64_t cy = ys[start + c];
            int64_t nx = xs[start + next_idx];
            int64_t ny = ys[start + next_idx];

            if (OrientCrossProduct(px, py, cx, cy, nx, ny) <= 0)
            {
                return false;
            }

            bool less_than_prev = (cy < py) || (cy == py && cx < px);
            bool less_than_next = (cy < ny) || (cy == ny && cx < nx);
            if (less_than_prev && less_than_next)
            {
                local_minima_count++;
            }
        }

        return local_minima_count == 1;
    }

    bool FixedPointGridNavMeshBuilder::SegmentsCanInteractSamePolygon(
        int64_t ax,
        int64_t ay,
        int64_t bx,
        int64_t by,
        int64_t cx,
        int64_t cy,
        int64_t dx,
        int64_t dy)
    {
        int64_t min_ax = MinInt64(ax, bx);
        int64_t max_ax = MaxInt64(ax, bx);
        int64_t min_cx = MinInt64(cx, dx);
        int64_t max_cx = MaxInt64(cx, dx);
        if (max_ax + 1 < min_cx || min_ax - 1 > max_cx)
        {
            return false;
        }

        int64_t min_ay = MinInt64(ay, by);
        int64_t max_ay = MaxInt64(ay, by);
        int64_t min_cy = MinInt64(cy, dy);
        int64_t max_cy = MaxInt64(cy, dy);
        if (max_ay + 1 < min_cy || min_ay - 1 > max_cy)
        {
            return false;
        }

        int64_t dax = bx - ax;
        int64_t day = by - ay;
        int64_t dcx = dx - cx;
        int64_t dcy = dy - cy;

        bool share_ac = (ax == cx && ay == cy);
        bool share_ad = (ax == dx && ay == dy);
        bool share_bc = (bx == cx && by == cy);
        bool share_bd = (bx == dx && by == dy);

        int64_t max_axis_a = MaxInt64(AbsInt64(dax), AbsInt64(day));
        int64_t max_axis_c = MaxInt64(AbsInt64(dcx), AbsInt64(dcy));
        int64_t len_sq_a = dax * dax + day * day;
        int64_t len_sq_c = dcx * dcx + dcy * dcy;

        if (share_ac || share_ad || share_bc || share_bd)
        {
            int64_t cross_dir = AbsInt64(dax * dcy - day * dcx);
            int64_t max_axis_both = MaxInt64(max_axis_a, max_axis_c);
            if (2 * cross_dir <= max_axis_both)
            {
                if (!share_ac && !share_bc && cx >= min_ax - 1 && cx <= max_ax + 1 && cy >= min_ay - 1 && cy <= max_ay + 1)
                {
                    int64_t c_val = dax * (cy - ay) - day * (cx - ax);
                    if (2 * AbsInt64(c_val) <= max_axis_a)
                    {
                        int64_t dot = dax * (cx - ax) + day * (cy - ay);
                        if (dot > 0 && dot < len_sq_a)
                        {
                            return true;
                        }
                    }
                }
                if (!share_ad && !share_bd && dx >= min_ax - 1 && dx <= max_ax + 1 && dy >= min_ay - 1 && dy <= max_ay + 1)
                {
                    int64_t c_val = dax * (dy - ay) - day * (dx - ax);
                    if (2 * AbsInt64(c_val) <= max_axis_a)
                    {
                        int64_t dot = dax * (dx - ax) + day * (dy - ay);
                        if (dot > 0 && dot < len_sq_a)
                        {
                            return true;
                        }
                    }
                }
                if (!share_ac && !share_ad && ax >= min_cx - 1 && ax <= max_cx + 1 && ay >= min_cy - 1 && ay <= max_cy + 1)
                {
                    int64_t c_val = dcx * (ay - cy) - dcy * (ax - cx);
                    if (2 * AbsInt64(c_val) <= max_axis_c)
                    {
                        int64_t dot = dcx * (ax - cx) + dcy * (ay - cy);
                        if (dot > 0 && dot < len_sq_c)
                        {
                            return true;
                        }
                    }
                }
                if (!share_bc && !share_bd && bx >= min_cx - 1 && bx <= max_cx + 1 && by >= min_cy - 1 && by <= max_cy + 1)
                {
                    int64_t c_val = dcx * (by - cy) - dcy * (bx - cx);
                    if (2 * AbsInt64(c_val) <= max_axis_c)
                    {
                        int64_t dot = dcx * (bx - cx) + dcy * (by - cy);
                        if (dot > 0 && dot < len_sq_c)
                        {
                            return true;
                        }
                    }
                }
            }
            return false;
        }

        if (cx >= min_ax - 1 && cx <= max_ax + 1 && cy >= min_ay - 1 && cy <= max_ay + 1)
        {
            int64_t c_val = dax * (cy - ay) - day * (cx - ax);
            if (2 * AbsInt64(c_val) <= max_axis_a)
            {
                int64_t dot = dax * (cx - ax) + day * (cy - ay);
                if (dot > 0 && dot < len_sq_a)
                {
                    return true;
                }
            }
        }
        if (dx >= min_ax - 1 && dx <= max_ax + 1 && dy >= min_ay - 1 && dy <= max_ay + 1)
        {
            int64_t c_val = dax * (dy - ay) - day * (dx - ax);
            if (2 * AbsInt64(c_val) <= max_axis_a)
            {
                int64_t dot = dax * (dx - ax) + day * (dy - ay);
                if (dot > 0 && dot < len_sq_a)
                {
                    return true;
                }
            }
        }
        if (ax >= min_cx - 1 && ax <= max_cx + 1 && ay >= min_cy - 1 && ay <= max_cy + 1)
        {
            int64_t c_val = dcx * (ay - cy) - dcy * (ax - cx);
            if (2 * AbsInt64(c_val) <= max_axis_c)
            {
                int64_t dot = dcx * (ax - cx) + dcy * (ay - cy);
                if (dot > 0 && dot < len_sq_c)
                {
                    return true;
                }
            }
        }
        if (bx >= min_cx - 1 && bx <= max_cx + 1 && by >= min_cy - 1 && by <= max_cy + 1)
        {
            int64_t c_val = dcx * (by - cy) - dcy * (bx - cx);
            if (2 * AbsInt64(c_val) <= max_axis_c)
            {
                int64_t dot = dcx * (bx - cx) + dcy * (by - cy);
                if (dot > 0 && dot < len_sq_c)
                {
                    return true;
                }
            }
        }

        int64_t orientation_1 = OrientCrossProduct(ax, ay, bx, by, cx, cy);
        int64_t orientation_2 = OrientCrossProduct(ax, ay, bx, by, dx, dy);
        int64_t orientation_3 = OrientCrossProduct(cx, cy, dx, dy, ax, ay);
        int64_t orientation_4 = OrientCrossProduct(cx, cy, dx, dy, bx, by);

        bool straddles_ab = (orientation_1 > 0 && orientation_2 < 0) || (orientation_1 < 0 && orientation_2 > 0);
        bool straddles_cd = (orientation_3 > 0 && orientation_4 < 0) || (orientation_3 < 0 && orientation_4 > 0);
        return straddles_ab && straddles_cd;
    }

    int FixedPointGridNavMeshBuilder::ComputeGridShift(
        int64_t target_cell_size,
        int64_t width_fixed,
        int64_t height_fixed,
        int max_total_cells)
    {
        int shift = 4;
        for (int step = 0; step < 46; step++)
        {
            int64_t cell_size = ((int64_t)1) << shift;
            int64_t cols = (width_fixed >> shift) + 1;
            int64_t rows = (height_fixed >> shift) + 1;
            int64_t total_cells = cols * rows;
            if (cell_size >= target_cell_size && total_cells <= (int64_t)max_total_cells)
            {
                return shift;
            }
            shift++;
        }
        return shift;
    }

    bool FixedPointGridNavMeshBuilder::CheckPolygonSelfSimple(
        const vector<int64_t> &xs,
        const vector<int64_t> &ys,
        int start,
        int count,
        int64_t poly_min_x,
        int64_t poly_max_x,
        int64_t poly_min_y,
        int64_t poly_max_y)
    {
        if (count < 3)
        {
            return false;
        }

        int64_t span_sum = 0;
        for (int e = 0; e < count; e++)
        {
            int next_e = (e + 1 == count) ? 0 : (e + 1);
            int64_t ex = xs[start + e];
            int64_t ey = ys[start + e];
            int64_t nx = xs[start + next_e];
            int64_t ny = ys[start + next_e];
            span_sum += MaxInt64(AbsInt64(nx - ex), AbsInt64(ny - ey));
        }

        int64_t poly_width = MaxInt64(1, poly_max_x - poly_min_x);
        int64_t poly_height = MaxInt64(1, poly_max_y - poly_min_y);
        int64_t avg_span = MaxInt64(16, (span_sum / count) * 2);
        int cell_shift = ComputeGridShift(avg_span, poly_width + 2, poly_height + 2, 4096);
        int cols = (int)((poly_width + 2) >> cell_shift) + 1;
        int rows = (int)((poly_height + 2) >> cell_shift) + 1;
        int total_cells = cols * rows;

        vector<int> cell_counts;
        vector<int> cell_starts;
        vector<int> cell_cursors;
        cell_counts.resize(total_cells);
        cell_starts.resize(total_cells + 1);
        cell_cursors.resize(total_cells);
        for (int c = 0; c < total_cells; c++)
        {
            cell_counts[c] = 0;
        }

        const int max_cells_per_edge = 64;
        vector<int> edge_cell_offsets;
        vector<int> edge_cell_counts;
        vector<unsigned char> edge_is_long;
        vector<int> edge_entry_cells;
        vector<int> edge_entry_edges;
        vector<int> local_long_edges;
        edge_cell_offsets.resize(count);
        edge_cell_counts.resize(count);
        edge_is_long.resize(count);

        for (int e = 0; e < count; e++)
        {
            int next_e = (e + 1 == count) ? 0 : (e + 1);
            int64_t ax = xs[start + e] - poly_min_x + 1;
            int64_t ay = ys[start + e] - poly_min_y + 1;
            int64_t bx = xs[start + next_e] - poly_min_x + 1;
            int64_t by = ys[start + next_e] - poly_min_y + 1;

            int cx0 = (int)(ClampInt64(MinInt64(ax, bx) - 1, 0, poly_width + 2) >> cell_shift);
            int cx1 = (int)(ClampInt64(MaxInt64(ax, bx) + 1, 0, poly_width + 2) >> cell_shift);
            int cy0 = (int)(ClampInt64(MinInt64(ay, by) - 1, 0, poly_height + 2) >> cell_shift);
            int cy1 = (int)(ClampInt64(MaxInt64(ay, by) + 1, 0, poly_height + 2) >> cell_shift);

            int64_t span_cells = (int64_t)(cx1 - cx0 + 1) * (int64_t)(cy1 - cy0 + 1);
            if (span_cells <= max_cells_per_edge)
            {
                edge_is_long[e] = 0;
                edge_cell_offsets[e] = edge_entry_edges.size();
                edge_cell_counts[e] = (int)span_cells;
                for (int cx = cx0; cx <= cx1; cx++)
                {
                    int col_base = cx * rows;
                    for (int cy = cy0; cy <= cy1; cy++)
                    {
                        int cell = col_base + cy;
                        edge_entry_cells.push_back(cell);
                        edge_entry_edges.push_back(e);
                        cell_counts[cell]++;
                    }
                }
            }
            else
            {
                edge_is_long[e] = 1;
                edge_cell_offsets[e] = 0;
                edge_cell_counts[e] = 0;
                local_long_edges.push_back(e);
            }
        }

        int running = 0;
        for (int c = 0; c < total_cells; c++)
        {
            cell_starts[c] = running;
            cell_cursors[c] = running;
            running += cell_counts[c];
        }
        cell_starts[total_cells] = running;

        int entries_count = edge_entry_edges.size();
        vector<int> sorted_edges;
        sorted_edges.resize(entries_count);
        for (int k = 0; k < entries_count; k++)
        {
            int cell = edge_entry_cells[k];
            int slot = cell_cursors[cell];
            cell_cursors[cell] = slot + 1;
            sorted_edges[slot] = edge_entry_edges[k];
        }

        vector<int> stamps;
        stamps.resize(count);
        for (int e = 0; e < count; e++)
        {
            stamps[e] = 0;
        }

        for (int e = 0; e < count; e++)
        {
            if (edge_is_long[e] == 0)
            {
                int next_e = (e + 1 == count) ? 0 : (e + 1);
                int64_t ax = xs[start + e];
                int64_t ay = ys[start + e];
                int64_t bx = xs[start + next_e];
                int64_t by = ys[start + next_e];

                int stamp = e + 1;
                int offset = edge_cell_offsets[e];
                int c_count = edge_cell_counts[e];
                for (int k = 0; k < c_count; k++)
                {
                    int cell = edge_entry_cells[offset + k];
                    int s_start = cell_starts[cell];
                    int s_end = cell_starts[cell + 1];
                    for (int slot = s_start; slot < s_end; slot++)
                    {
                        int other = sorted_edges[slot];
                        if (other > e && stamps[other] != stamp)
                        {
                            stamps[other] = stamp;
                            int next_o = (other + 1 == count) ? 0 : (other + 1);
                            if (SegmentsCanInteractSamePolygon(
                                    ax,
                                    ay,
                                    bx,
                                    by,
                                    xs[start + other],
                                    ys[start + other],
                                    xs[start + next_o],
                                    ys[start + next_o]))
                            {
                                return false;
                            }
                        }
                    }
                }
            }
        }

        int long_count = local_long_edges.size();
        for (int l = 0; l < long_count; l++)
        {
            int e = local_long_edges[l];
            int next_e = (e + 1 == count) ? 0 : (e + 1);
            int64_t ax = xs[start + e];
            int64_t ay = ys[start + e];
            int64_t bx = xs[start + next_e];
            int64_t by = ys[start + next_e];

            for (int other = 0; other < count; other++)
            {
                if (other != e)
                {
                    bool already = edge_is_long[other] != 0 && other < e;
                    if (!already)
                    {
                        int next_o = (other + 1 == count) ? 0 : (other + 1);
                        if (SegmentsCanInteractSamePolygon(
                                ax,
                                ay,
                                bx,
                                by,
                                xs[start + other],
                                ys[start + other],
                                xs[start + next_o],
                                ys[start + next_o]))
                        {
                            return false;
                        }
                    }
                }
            }
        }

        return true;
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

    void FixedPointGridNavMeshBuilder::InvalidateStaticObstacleCache()
    {
        has_static_cache = false;
    }

    bool FixedPointGridNavMeshBuilder::CollectSegmentGridCellsFlat(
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
        vector<int> &out_cells)
    {
        int initial_size = out_cells.size();

        int cx0 = (int)(ClampInt64(min_x - 1, 0, bounds_width_fixed) >> cell_shift);
        int cx1 = (int)(ClampInt64(max_x + 1, 0, bounds_width_fixed) >> cell_shift);
        int cy0 = (int)(ClampInt64(min_y - 1, 0, bounds_height_fixed) >> cell_shift);
        int cy1 = (int)(ClampInt64(max_y + 1, 0, bounds_height_fixed) >> cell_shift);

        int64_t span_cells_x = (int64_t)(cx1 - cx0 + 1);
        int64_t span_cells_y = (int64_t)(cy1 - cy0 + 1);
        if (cx0 == cx1 || cy0 == cy1 || span_cells_x * span_cells_y <= 16)
        {
            if (span_cells_x * span_cells_y > (int64_t)max_cells)
            {
                return false;
            }
            for (int cx = cx0; cx <= cx1; cx++)
            {
                int col_base = cx * grid_rows;
                for (int cy = cy0; cy <= cy1; cy++)
                {
                    out_cells.push_back(col_base + cy);
                }
            }
            return true;
        }

        double inv_cell_size_d = 1.0 / (double)(((int64_t)1) << cell_shift);
        double cell_size_d = (double)(((int64_t)1) << cell_shift);
        double bounds_w_d = (double)bounds_width_fixed;
        double bounds_h_d = (double)bounds_height_fixed;
        int pushed = 0;

        if (span_cells_x <= span_cells_y)
        {
            double dax_d = (double)(bx - ax);
            double day_d = (double)(by - ay);
            if (MathUtils::abs(dax_d) < 1e-12)
            {
                if (span_cells_x * span_cells_y > (int64_t)max_cells)
                {
                    return false;
                }
                for (int cx = cx0; cx <= cx1; cx++)
                {
                    int col_base = cx * grid_rows;
                    for (int cy = cy0; cy <= cy1; cy++)
                    {
                        out_cells.push_back(col_base + cy);
                    }
                }
                return true;
            }

            double inv_dax = 1.0 / dax_d;
            double ax_d = (double)ax;
            double ay_d = (double)ay;

            for (int cx = cx0; cx <= cx1; cx++)
            {
                double slab_x0 = (double)cx * cell_size_d - 2.0;
                double slab_x1 = (double)(cx + 1) * cell_size_d + 2.0;
                double t0 = (slab_x0 - ax_d) * inv_dax;
                double t1 = (slab_x1 - ax_d) * inv_dax;
                double t_lo = ClampDouble(MathUtils::min(t0, t1), 0.0, 1.0);
                double t_hi = ClampDouble(MathUtils::max(t0, t1), 0.0, 1.0);

                if (t_lo <= t_hi)
                {
                    double y_a = ay_d + t_lo * day_d;
                    double y_b = ay_d + t_hi * day_d;
                    double slab_min_y = ClampDouble(MathUtils::min(y_a, y_b) - 2.0, 0.0, bounds_h_d);
                    double slab_max_y = ClampDouble(MathUtils::max(y_a, y_b) + 2.0, 0.0, bounds_h_d);
                    int row_y0 = ClampInt((int)(slab_min_y * inv_cell_size_d), cy0, cy1);
                    int row_y1 = ClampInt((int)(slab_max_y * inv_cell_size_d), cy0, cy1);

                    int col_base = cx * grid_rows;
                    for (int cy = row_y0; cy <= row_y1; cy++)
                    {
                        if (pushed >= max_cells)
                        {
                            out_cells.resize(initial_size);
                            return false;
                        }
                        out_cells.push_back(col_base + cy);
                        pushed++;
                    }
                }
            }
            return true;
        }

        double dax_d = (double)(bx - ax);
        double day_d = (double)(by - ay);
        if (MathUtils::abs(day_d) < 1e-12)
        {
            if (span_cells_x * span_cells_y > (int64_t)max_cells)
            {
                return false;
            }
            for (int cx = cx0; cx <= cx1; cx++)
            {
                int col_base = cx * grid_rows;
                for (int cy = cy0; cy <= cy1; cy++)
                {
                    out_cells.push_back(col_base + cy);
                }
            }
            return true;
        }

        double inv_day = 1.0 / day_d;
        double ax_d = (double)ax;
        double ay_d = (double)ay;

        for (int cy = cy0; cy <= cy1; cy++)
        {
            double slab_y0 = (double)cy * cell_size_d - 2.0;
            double slab_y1 = (double)(cy + 1) * cell_size_d + 2.0;
            double t0 = (slab_y0 - ay_d) * inv_day;
            double t1 = (slab_y1 - ay_d) * inv_day;
            double t_lo = ClampDouble(MathUtils::min(t0, t1), 0.0, 1.0);
            double t_hi = ClampDouble(MathUtils::max(t0, t1), 0.0, 1.0);

            if (t_lo <= t_hi)
            {
                double x_a = ax_d + t_lo * dax_d;
                double x_b = ax_d + t_hi * dax_d;
                double slab_min_x = ClampDouble(MathUtils::min(x_a, x_b) - 2.0, 0.0, bounds_w_d);
                double slab_max_x = ClampDouble(MathUtils::max(x_a, x_b) + 2.0, 0.0, bounds_w_d);
                int col_x0 = ClampInt((int)(slab_min_x * inv_cell_size_d), cx0, cx1);
                int col_x1 = ClampInt((int)(slab_max_x * inv_cell_size_d), cx0, cx1);

                for (int cx = col_x0; cx <= col_x1; cx++)
                {
                    if (pushed >= max_cells)
                    {
                        out_cells.resize(initial_size);
                        return false;
                    }
                    out_cells.push_back(cx * grid_rows + cy);
                    pushed++;
                }
            }
        }
        return true;
    }

    void FixedPointGridNavMeshBuilder::PrepareObstaclePolygon(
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
        vector<int> &dest_chunk_counts)
    {
        int poly_start = dest_poly_x.size();
        int chunk_start = dest_chunk_min_x.size();
        int poly_count_result = 0;
        int chunk_count_result = 0;
        int64_t ob_min_x = bounds_width_fixed;
        int64_t ob_max_x = 0;
        int64_t ob_min_y = bounds_height_fixed;
        int64_t ob_max_y = 0;
        unsigned char is_convex = 0;
        unsigned char is_self_simple = 0;
        unsigned char touches_bounds = 0;

        int raw_corners_count = obstacle.obstacleCorners.size();
        if (raw_corners_count >= 3)
        {
            bool all_corners_inside = true;
            for (int c = 0; c < raw_corners_count; c++)
            {
                Float2 corner = obstacle.obstacleCorners[c];
                if (corner.x < world_bounds.minX ||
                    corner.x > world_bounds.maxX ||
                    corner.y < world_bounds.minY ||
                    corner.y > world_bounds.maxY)
                {
                    all_corners_inside = false;
                    touches_bounds = 1;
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
                    Float2 corner = obstacle.obstacleCorners[c];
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
                    clip_input_x.push_back((double)obstacle.obstacleCorners[c].x);
                    clip_input_y.push_back((double)obstacle.obstacleCorners[c].y);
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
                    if (vx < ob_min_x)
                    {
                        ob_min_x = vx;
                    }
                    if (vx > ob_max_x)
                    {
                        ob_max_x = vx;
                    }
                    if (vy < ob_min_y)
                    {
                        ob_min_y = vy;
                    }
                    if (vy > ob_max_y)
                    {
                        ob_max_y = vy;
                    }
                    if (vx <= 1 || vx >= bounds_width_fixed - 1 || vy <= 1 || vy >= bounds_height_fixed - 1)
                    {
                        touches_bounds = 1;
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
                        area2 = -area2;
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

                    for (int c = 0; c < poly_count; c++)
                    {
                        dest_poly_x.push_back(polygon_x[c]);
                        dest_poly_y.push_back(polygon_y[c]);
                    }
                    poly_count_result = poly_count;

                    if (IsPolygonStrictlyConvex(dest_poly_x, dest_poly_y, poly_start, poly_count, area2, ob_max_x - ob_min_x, ob_max_y - ob_min_y))
                    {
                        is_convex = 1;
                        is_self_simple = 1;
                    }
                    else if (compute_self_simple && CheckPolygonSelfSimple(dest_poly_x, dest_poly_y, poly_start, poly_count, ob_min_x, ob_max_x, ob_min_y, ob_max_y))
                    {
                        is_self_simple = 1;
                    }

                    const int edges_per_chunk = 16;
                    if (poly_count <= edges_per_chunk)
                    {
                        dest_chunk_min_x.push_back(ob_min_x);
                        dest_chunk_min_y.push_back(ob_min_y);
                        dest_chunk_max_x.push_back(ob_max_x);
                        dest_chunk_max_y.push_back(ob_max_y);
                        chunk_count_result = 1;
                    }
                    else
                    {
                        for (int c_start = 0; c_start < poly_count; c_start += edges_per_chunk)
                        {
                            int c_end = c_start + edges_per_chunk;
                            if (c_end > poly_count)
                            {
                                c_end = poly_count;
                            }
                            int64_t c_min_x = bounds_width_fixed;
                            int64_t c_max_x = 0;
                            int64_t c_min_y = bounds_height_fixed;
                            int64_t c_max_y = 0;
                            for (int c = c_start; c < c_end; c++)
                            {
                                int prev_c = c == 0 ? (poly_count - 1) : (c - 1);
                                int64_t ax = polygon_x[prev_c];
                                int64_t ay = polygon_y[prev_c];
                                int64_t bx = polygon_x[c];
                                int64_t by = polygon_y[c];
                                int64_t seg_min_x = MinInt64(ax, bx);
                                int64_t seg_max_x = MaxInt64(ax, bx);
                                int64_t seg_min_y = MinInt64(ay, by);
                                int64_t seg_max_y = MaxInt64(ay, by);
                                if (seg_min_x < c_min_x)
                                {
                                    c_min_x = seg_min_x;
                                }
                                if (seg_max_x > c_max_x)
                                {
                                    c_max_x = seg_max_x;
                                }
                                if (seg_min_y < c_min_y)
                                {
                                    c_min_y = seg_min_y;
                                }
                                if (seg_max_y > c_max_y)
                                {
                                    c_max_y = seg_max_y;
                                }
                            }
                            dest_chunk_min_x.push_back(c_min_x);
                            dest_chunk_min_y.push_back(c_min_y);
                            dest_chunk_max_x.push_back(c_max_x);
                            dest_chunk_max_y.push_back(c_max_y);
                            chunk_count_result++;
                        }
                    }
                }
            }
        }

        dest_poly_starts.push_back(poly_start);
        dest_poly_counts.push_back(poly_count_result);
        dest_min_x.push_back(ob_min_x);
        dest_min_y.push_back(ob_min_y);
        dest_max_x.push_back(ob_max_x);
        dest_max_y.push_back(ob_max_y);
        dest_is_convex.push_back(is_convex);
        dest_is_self_simple.push_back(is_self_simple);
        dest_touches_bounds.push_back(touches_bounds);
        dest_chunk_starts.push_back(chunk_start);
        dest_chunk_counts.push_back(chunk_count_result);
    }

    void FixedPointGridNavMeshBuilder::MarkBroadphaseChunksOverlapping(int chunk_a, int chunk_b)
    {
        const int64_t broadphase_margin = 8;
        if (chunk_max_x[chunk_a] + broadphase_margin >= chunk_min_x[chunk_b] &&
            chunk_min_x[chunk_a] - broadphase_margin <= chunk_max_x[chunk_b] &&
            chunk_max_y[chunk_a] + broadphase_margin >= chunk_min_y[chunk_b] &&
            chunk_min_y[chunk_a] - broadphase_margin <= chunk_max_y[chunk_b])
        {
            int obs_a = chunk_obs_id[chunk_a];
            int obs_b = chunk_obs_id[chunk_b];
            if (obs_a != obs_b)
            {
                obs_is_isolated[obs_a] = 0;
                obs_is_isolated[obs_b] = 0;
            }
            chunk_overlap_a.push_back(chunk_a);
            chunk_overlap_b.push_back(chunk_b);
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
        unsigned char is_dirty,
        int obstacle_id,
        int dynamic_obstacle_index,
        int dynamic_direction,
        int chunk_id)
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
        segment_obstacle_id.push_back(obstacle_id);
        segment_dynamic_obstacle_index.push_back(dynamic_obstacle_index);
        segment_dynamic_direction.push_back(dynamic_direction);
        segment_chunk_id.push_back(chunk_id);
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

        bool share_ac = (ax == cx && ay == cy);
        bool share_ad = (ax == dx && ay == dy);
        bool share_bc = (bx == cx && by == cy);
        bool share_bd = (bx == dx && by == dy);

        if (share_ac || share_ad || share_bc || share_bd)
        {
            int64_t cross_dir = AbsInt64(dax * dcy - day * dcx);
            int64_t max_axis_a = MaxInt64(AbsInt64(dax), AbsInt64(day));
            int64_t max_axis_c = MaxInt64(AbsInt64(dcx), AbsInt64(dcy));
            int64_t max_axis_both = MaxInt64(max_axis_a, max_axis_c);
            if (2 * cross_dir <= max_axis_both)
            {
                if (!share_ac && !share_bc)
                {
                    CheckPointSnappedToSegment(i, cx, cy, ax, ay, bx, by, min_ax, max_ax, min_ay, max_ay, dax, day);
                }
                if (!share_ad && !share_bd)
                {
                    CheckPointSnappedToSegment(i, dx, dy, ax, ay, bx, by, min_ax, max_ax, min_ay, max_ay, dax, day);
                }
                if (!share_ac && !share_ad)
                {
                    CheckPointSnappedToSegment(j, ax, ay, cx, cy, dx, dy, min_cx, max_cx, min_cy, max_cy, dcx, dcy);
                }
                if (!share_bc && !share_bd)
                {
                    CheckPointSnappedToSegment(j, bx, by, cx, cy, dx, dy, min_cx, max_cx, min_cy, max_cy, dcx, dcy);
                }
            }
            return;
        }

        CheckPointSnappedToSegment(i, cx, cy, ax, ay, bx, by, min_ax, max_ax, min_ay, max_ay, dax, day);
        CheckPointSnappedToSegment(i, dx, dy, ax, ay, bx, by, min_ax, max_ax, min_ay, max_ay, dax, day);
        CheckPointSnappedToSegment(j, ax, ay, cx, cy, dx, dy, min_cx, max_cx, min_cy, max_cy, dcx, dcy);
        CheckPointSnappedToSegment(j, bx, by, cx, cy, dx, dy, min_cx, max_cx, min_cy, max_cy, dcx, dcy);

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

    bool FixedPointGridNavMeshBuilder::HasPointSnappedToSegment(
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
            return false;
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
                    return true;
                }
            }
        }

        return false;
    }

    bool FixedPointGridNavMeshBuilder::HasCanonicalEdgePairSplit(int e1, int e2)
    {
        int64_t min_ax = segment_min_x[e1];
        int64_t max_ax = segment_max_x[e1];
        int64_t min_cx = segment_min_x[e2];
        int64_t max_cx = segment_max_x[e2];
        if (max_ax + 1 < min_cx || min_ax - 1 > max_cx)
        {
            return false;
        }

        int64_t min_ay = segment_min_y[e1];
        int64_t max_ay = segment_max_y[e1];
        int64_t min_cy = segment_min_y[e2];
        int64_t max_cy = segment_max_y[e2];
        if (max_ay + 1 < min_cy || min_ay - 1 > max_cy)
        {
            return false;
        }

        int u1 = canonical_edge_u[e1];
        int v1 = canonical_edge_v[e1];
        int u2 = canonical_edge_u[e2];
        int v2 = canonical_edge_v[e2];

        int64_t ax = vertex_x[u1];
        int64_t ay = vertex_y[u1];
        int64_t bx = vertex_x[v1];
        int64_t by = vertex_y[v1];

        int64_t cx = vertex_x[u2];
        int64_t cy = vertex_y[u2];
        int64_t dx = vertex_x[v2];
        int64_t dy = vertex_y[v2];

        int64_t dax = bx - ax;
        int64_t day = by - ay;
        int64_t dcx = dx - cx;
        int64_t dcy = dy - cy;

        bool share_ac = u1 == u2;
        bool share_ad = u1 == v2;
        bool share_bc = v1 == u2;
        bool share_bd = v1 == v2;

        if (share_ac || share_ad || share_bc || share_bd)
        {
            int64_t cross_dir = AbsInt64(dax * dcy - day * dcx);
            int64_t max_axis_a = MaxInt64(AbsInt64(dax), AbsInt64(day));
            int64_t max_axis_c = MaxInt64(AbsInt64(dcx), AbsInt64(dcy));
            int64_t max_axis_both = MaxInt64(max_axis_a, max_axis_c);
            if (2 * cross_dir <= max_axis_both)
            {
                if (!share_ac && !share_bc)
                {
                    if (HasPointSnappedToSegment(cx, cy, ax, ay, bx, by, min_ax, max_ax, min_ay, max_ay, dax, day))
                    {
                        return true;
                    }
                }
                if (!share_ad && !share_bd)
                {
                    if (HasPointSnappedToSegment(dx, dy, ax, ay, bx, by, min_ax, max_ax, min_ay, max_ay, dax, day))
                    {
                        return true;
                    }
                }
                if (!share_ac && !share_ad)
                {
                    if (HasPointSnappedToSegment(ax, ay, cx, cy, dx, dy, min_cx, max_cx, min_cy, max_cy, dcx, dcy))
                    {
                        return true;
                    }
                }
                if (!share_bc && !share_bd)
                {
                    if (HasPointSnappedToSegment(bx, by, cx, cy, dx, dy, min_cx, max_cx, min_cy, max_cy, dcx, dcy))
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        if (HasPointSnappedToSegment(cx, cy, ax, ay, bx, by, min_ax, max_ax, min_ay, max_ay, dax, day))
        {
            return true;
        }
        if (HasPointSnappedToSegment(dx, dy, ax, ay, bx, by, min_ax, max_ax, min_ay, max_ay, dax, day))
        {
            return true;
        }
        if (HasPointSnappedToSegment(ax, ay, cx, cy, dx, dy, min_cx, max_cx, min_cy, max_cy, dcx, dcy))
        {
            return true;
        }
        if (HasPointSnappedToSegment(bx, by, cx, cy, dx, dy, min_cx, max_cx, min_cy, max_cy, dcx, dcy))
        {
            return true;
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
                return true;
            }
        }

        return false;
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
        unsigned char is_dirty,
        int dynamic_obstacle_index,
        int dynamic_direction,
        int chunk_id)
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
        unsigned char has_dynamic = dynamic_obstacle_index >= 0 ? 1 : 0;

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
                canonical_edge_base_unwalkable_delta.push_back(signed_unwalkable);
                canonical_edge_base_walkable_delta.push_back(signed_walkable);
                canonical_edge_is_world_bound.push_back(is_world_bound);
                canonical_edge_is_dirty.push_back(is_dirty);
                canonical_edge_is_dynamic_constraint.push_back(has_dynamic);
                canonical_edge_chunk_id.push_back(chunk_id);
                edge_hash_table[slot] = new_edge;

                if (dynamic_obstacle_index >= 0)
                {
                    dynamic_edge_contrib_edge.push_back(new_edge);
                    dynamic_edge_contrib_obstacle.push_back(dynamic_obstacle_index);
                    dynamic_edge_contrib_sign.push_back(sign * dynamic_direction);
                }
                return;
            }
            if (canonical_edge_u[existing] == u && canonical_edge_v[existing] == v)
            {
                canonical_edge_unwalkable_delta[existing] += signed_unwalkable;
                canonical_edge_walkable_delta[existing] += signed_walkable;
                canonical_edge_base_unwalkable_delta[existing] += signed_unwalkable;
                canonical_edge_base_walkable_delta[existing] += signed_walkable;
                if (is_world_bound != 0)
                {
                    canonical_edge_is_world_bound[existing] = 1;
                }
                if (is_dirty != 0)
                {
                    canonical_edge_is_dirty[existing] = 1;
                }
                if (dynamic_obstacle_index >= 0)
                {
                    canonical_edge_is_dynamic_constraint[existing] = 1;
                    dynamic_edge_contrib_edge.push_back(existing);
                    dynamic_edge_contrib_obstacle.push_back(dynamic_obstacle_index);
                    dynamic_edge_contrib_sign.push_back(sign * dynamic_direction);
                }
                return;
            }
            slot = (slot + 1) & table_mask;
            probe_steps++;
        }

        Debug::log("FixedPointGridNavMeshBuilder edge hash table probe limit reached");
    }

    void FixedPointGridNavMeshBuilder::ApplyDynamicObstacleStates(vector<Obstacle> &obstacles)
    {
        int contrib_count = dynamic_edge_contrib_edge.size();
        if (contrib_count == 0)
        {
            return;
        }

        for (int k = 0; k < contrib_count; k++)
        {
            int edge_index = dynamic_edge_contrib_edge[k];
            canonical_edge_unwalkable_delta[edge_index] = canonical_edge_base_unwalkable_delta[edge_index];
            canonical_edge_walkable_delta[edge_index] = canonical_edge_base_walkable_delta[edge_index];
        }

        int obstacles_count = obstacles.size();
        for (int k = 0; k < contrib_count; k++)
        {
            int obs_index = dynamic_edge_contrib_obstacle[k];
            if (obs_index >= 0 && obs_index < obstacles_count)
            {
                if (obstacles[obs_index].is_walkability_enabled)
                {
                    int edge_index = dynamic_edge_contrib_edge[k];
                    int sign = dynamic_edge_contrib_sign[k];
                    if (obstacles[obs_index].isWalkable)
                    {
                        canonical_edge_walkable_delta[edge_index] += sign;
                    }
                    else
                    {
                        canonical_edge_unwalkable_delta[edge_index] += sign;
                    }
                }
            }
        }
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
        int static_obstacles_count,
        int static_obstacles_version,
        vector<Float2> &out_points,
        vector<ConstraintEdge> &out_constraint_edges,
        int &out_world_bound_corners_count)
    {
        double local_origin_x = (double)world_bounds.minX;
        double local_origin_y = (double)world_bounds.minY;
        double span_x = (double)world_bounds.maxX - local_origin_x;
        double span_y = (double)world_bounds.maxY - local_origin_y;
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
        double local_scale = scale_from_span < scale_from_float_ulp ? scale_from_span : scale_from_float_ulp;
        if (local_scale < 1.0)
        {
            local_scale = 1.0;
        }

        int64_t local_width_fixed = MaxInt64(1, RoundDoubleToInt64(span_x * local_scale));
        int64_t local_height_fixed = MaxInt64(1, RoundDoubleToInt64(span_y * local_scale));

        BuildArrangementWithScale(
            obstacles,
            world_bounds,
            local_origin_x,
            local_origin_y,
            local_scale,
            local_width_fixed,
            local_height_fixed,
            true,
            static_obstacles_count,
            static_obstacles_version,
            out_points,
            out_constraint_edges,
            out_world_bound_corners_count);
    }

    void FixedPointGridNavMeshBuilder::BuildArrangementWithScale(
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
        int &out_world_bound_corners_count)
    {
        origin_x = p_origin_x;
        origin_y = p_origin_y;
        coordinate_scale = p_coordinate_scale < 1.0 ? 1.0 : p_coordinate_scale;
        inverse_coordinate_scale = 1.0 / coordinate_scale;
        bounds_width_fixed = MaxInt64(1, p_bounds_width_fixed);
        bounds_height_fixed = MaxInt64(1, p_bounds_height_fixed);

        obs_poly_x.clear();
        obs_poly_y.clear();
        obs_poly_starts.clear();
        obs_poly_counts.clear();
        obs_min_x.clear();
        obs_max_x.clear();
        obs_min_y.clear();
        obs_max_y.clear();
        obs_is_convex.clear();
        obs_is_self_simple.clear();
        obs_touches_bounds.clear();
        obs_is_isolated.clear();

        chunk_obs_id.clear();
        chunk_min_x.clear();
        chunk_max_x.clear();
        chunk_min_y.clear();
        chunk_max_y.clear();
        obs_chunk_starts.clear();
        obs_chunk_counts.clear();

        int64_t min_dist_bottom = bounds_height_fixed;
        int64_t min_dist_right = bounds_width_fixed;
        int64_t min_dist_top = bounds_height_fixed;
        int64_t min_dist_left = bounds_width_fixed;
        bool any_obstacle_touches_world_bounds = false;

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
            bool bounds_match =
                cached_static_bounds.minX == world_bounds.minX &&
                cached_static_bounds.maxX == world_bounds.maxX &&
                cached_static_bounds.minY == world_bounds.minY &&
                cached_static_bounds.maxY == world_bounds.maxY;

            if (!has_static_cache ||
                cached_static_obstacles_count != clamped_static_count ||
                cached_static_obstacles_version != static_obstacles_version ||
                !bounds_match)
            {
                cached_static_poly_x.clear();
                cached_static_poly_y.clear();
                cached_static_poly_starts.clear();
                cached_static_poly_counts.clear();
                cached_static_min_x.clear();
                cached_static_min_y.clear();
                cached_static_max_x.clear();
                cached_static_max_y.clear();
                cached_static_is_convex.clear();
                cached_static_is_self_simple.clear();
                cached_static_touches_bounds.clear();
                cached_static_chunk_min_x.clear();
                cached_static_chunk_min_y.clear();
                cached_static_chunk_max_x.clear();
                cached_static_chunk_max_y.clear();
                cached_static_chunk_starts.clear();
                cached_static_chunk_counts.clear();
                cached_static_min_dist_bottom = bounds_height_fixed;
                cached_static_min_dist_right = bounds_width_fixed;
                cached_static_min_dist_top = bounds_height_fixed;
                cached_static_min_dist_left = bounds_width_fixed;
                cached_static_touches_world_bounds = false;

                for (int i = 0; i < clamped_static_count; i++)
                {
                    PrepareObstaclePolygon(
                        obstacles[i],
                        world_bounds,
                        true,
                        cached_static_min_dist_bottom,
                        cached_static_min_dist_right,
                        cached_static_min_dist_top,
                        cached_static_min_dist_left,
                        cached_static_touches_world_bounds,
                        cached_static_poly_x,
                        cached_static_poly_y,
                        cached_static_poly_starts,
                        cached_static_poly_counts,
                        cached_static_min_x,
                        cached_static_min_y,
                        cached_static_max_x,
                        cached_static_max_y,
                        cached_static_is_convex,
                        cached_static_is_self_simple,
                        cached_static_touches_bounds,
                        cached_static_chunk_min_x,
                        cached_static_chunk_min_y,
                        cached_static_chunk_max_x,
                        cached_static_chunk_max_y,
                        cached_static_chunk_starts,
                        cached_static_chunk_counts);
                }

                has_static_cache = true;
                cached_static_obstacles_count = clamped_static_count;
                cached_static_obstacles_version = static_obstacles_version;
                cached_static_bounds = world_bounds;
            }

            obs_poly_x = cached_static_poly_x;
            obs_poly_y = cached_static_poly_y;
            obs_poly_starts = cached_static_poly_starts;
            obs_poly_counts = cached_static_poly_counts;
            obs_min_x = cached_static_min_x;
            obs_min_y = cached_static_min_y;
            obs_max_x = cached_static_max_x;
            obs_max_y = cached_static_max_y;
            obs_is_convex = cached_static_is_convex;
            obs_is_self_simple = cached_static_is_self_simple;
            obs_touches_bounds = cached_static_touches_bounds;

            chunk_min_x = cached_static_chunk_min_x;
            chunk_min_y = cached_static_chunk_min_y;
            chunk_max_x = cached_static_chunk_max_x;
            chunk_max_y = cached_static_chunk_max_y;
            obs_chunk_starts = cached_static_chunk_starts;
            obs_chunk_counts = cached_static_chunk_counts;

            chunk_obs_id.reserve(chunk_min_x.size() + (obstacles_count - clamped_static_count));
            for (int i = 0; i < clamped_static_count; i++)
            {
                int c_count = cached_static_chunk_counts[i];
                for (int c = 0; c < c_count; c++)
                {
                    chunk_obs_id.push_back(i);
                }
            }

            min_dist_bottom = cached_static_min_dist_bottom;
            min_dist_right = cached_static_min_dist_right;
            min_dist_top = cached_static_min_dist_top;
            min_dist_left = cached_static_min_dist_left;
            any_obstacle_touches_world_bounds = cached_static_touches_world_bounds;
        }

        for (int i = clamped_static_count; i < obstacles_count; i++)
        {
            int chunk_before = chunk_min_x.size();
            PrepareObstaclePolygon(
                obstacles[i],
                world_bounds,
                false,
                min_dist_bottom,
                min_dist_right,
                min_dist_top,
                min_dist_left,
                any_obstacle_touches_world_bounds,
                obs_poly_x,
                obs_poly_y,
                obs_poly_starts,
                obs_poly_counts,
                obs_min_x,
                obs_min_y,
                obs_max_x,
                obs_max_y,
                obs_is_convex,
                obs_is_self_simple,
                obs_touches_bounds,
                chunk_min_x,
                chunk_min_y,
                chunk_max_x,
                chunk_max_y,
                obs_chunk_starts,
                obs_chunk_counts);
            int chunk_after = chunk_min_x.size();
            for (int c = chunk_before; c < chunk_after; c++)
            {
                chunk_obs_id.push_back(i);
            }
        }

        obs_is_isolated.resize(obstacles_count);
        int candidate_isolated_count = 0;
        if (obstacles_count >= 16)
        {
            for (int i = 0; i < obstacles_count; i++)
            {
                bool can_isolate =
                    obs_poly_counts[i] >= 3 &&
                    (obs_is_convex[i] != 0 || obs_is_self_simple[i] != 0) &&
                    obs_touches_bounds[i] == 0 &&
                    !obstacles[i].isWalkable &&
                    !obstacles[i].is_dynamic_walkability &&
                    obstacles[i].is_walkability_enabled;
                obs_is_isolated[i] = can_isolate ? 1 : 0;
                if (can_isolate)
                {
                    candidate_isolated_count++;
                }
            }
        }
        else
        {
            for (int i = 0; i < obstacles_count; i++)
            {
                obs_is_isolated[i] = 0;
            }
        }

        chunk_overlap_a.clear();
        chunk_overlap_b.clear();
        bool broadphase_ran = false;
        int chunks_count = chunk_obs_id.size();
        if (obstacles_count >= 16 && chunks_count > 1)
        {
            broadphase_ran = true;
            int64_t chunk_span_sum = 0;
            for (int c = 0; c < chunks_count; c++)
            {
                int64_t chunk_span = MaxInt64(chunk_max_x[c] - chunk_min_x[c], chunk_max_y[c] - chunk_min_y[c]);
                chunk_span_sum += chunk_span;
            }

            const int64_t broadphase_margin = 8;
            int64_t max_world_dim = MaxInt64(bounds_width_fixed, bounds_height_fixed);
            int64_t min_chunk_cell = MaxInt64(64, max_world_dim / 128);
            int64_t max_chunk_cell = MaxInt64(128, max_world_dim / 8);
            int64_t avg_chunk_span = chunk_span_sum / chunks_count;
            int64_t target_chunk_cell = ClampInt64(avg_chunk_span * 2, min_chunk_cell, max_chunk_cell);
            const int max_flat_grid_cells = 16384;
            int chunk_shift = ComputeGridShift(target_chunk_cell, bounds_width_fixed, bounds_height_fixed, max_flat_grid_cells);
            int chunk_grid_cols = (int)(bounds_width_fixed >> chunk_shift) + 1;
            int chunk_grid_rows = (int)(bounds_height_fixed >> chunk_shift) + 1;
            int chunk_total_cells = chunk_grid_cols * chunk_grid_rows;

            const int max_cells_per_chunk = 64;
            chunk_is_long.resize(chunks_count);
            chunk_cell_offsets.resize(chunks_count);
            chunk_cell_counts.resize(chunks_count);
            chunk_visited_stamps.resize(chunks_count);
            long_chunks.clear();
            grid_entry_cells.clear();
            grid_entry_segment.clear();

            if ((int)grid_bucket_starts.size() < chunk_total_cells + 1)
            {
                grid_bucket_starts.resize(chunk_total_cells + 1);
            }
            if ((int)grid_bucket_cursors.size() < chunk_total_cells)
            {
                grid_bucket_cursors.resize(chunk_total_cells);
            }
            for (int b = 0; b < chunk_total_cells; b++)
            {
                grid_bucket_cursors[b] = 0;
            }

            for (int c = 0; c < chunks_count; c++)
            {
                chunk_is_long[c] = 0;
                chunk_cell_offsets[c] = 0;
                chunk_cell_counts[c] = 0;
                chunk_visited_stamps[c] = 0;

                int cx0 = (int)(ClampInt64(chunk_min_x[c] - broadphase_margin, 0, bounds_width_fixed) >> chunk_shift);
                int cx1 = (int)(ClampInt64(chunk_max_x[c] + broadphase_margin, 0, bounds_width_fixed) >> chunk_shift);
                int cy0 = (int)(ClampInt64(chunk_min_y[c] - broadphase_margin, 0, bounds_height_fixed) >> chunk_shift);
                int cy1 = (int)(ClampInt64(chunk_max_y[c] + broadphase_margin, 0, bounds_height_fixed) >> chunk_shift);

                int64_t span_cx = (int64_t)(cx1 - cx0 + 1);
                int64_t span_cy = (int64_t)(cy1 - cy0 + 1);
                if (span_cx * span_cy <= max_cells_per_chunk)
                {
                    chunk_cell_offsets[c] = grid_entry_segment.size();
                    chunk_cell_counts[c] = (int)(span_cx * span_cy);
                    for (int cx = cx0; cx <= cx1; cx++)
                    {
                        int col_base = cx * chunk_grid_rows;
                        for (int cy = cy0; cy <= cy1; cy++)
                        {
                            int cell = col_base + cy;
                            grid_entry_cells.push_back(cell);
                            grid_entry_segment.push_back(c);
                            grid_bucket_cursors[cell]++;
                        }
                    }
                }
                else
                {
                    chunk_is_long[c] = 1;
                    long_chunks.push_back(c);
                }
            }

            int chunk_entries_count = grid_entry_segment.size();
            if (chunk_entries_count > 0)
            {
                int running = 0;
                for (int b = 0; b < chunk_total_cells; b++)
                {
                    grid_bucket_starts[b] = running;
                    int count = grid_bucket_cursors[b];
                    grid_bucket_cursors[b] = running;
                    running += count;
                }
                grid_bucket_starts[chunk_total_cells] = running;

                grid_sorted_segment.resize(chunk_entries_count);
                for (int e = 0; e < chunk_entries_count; e++)
                {
                    int cell = grid_entry_cells[e];
                    int slot = grid_bucket_cursors[cell];
                    grid_bucket_cursors[cell] = slot + 1;
                    grid_sorted_segment[slot] = grid_entry_segment[e];
                }

                for (int c = 0; c < chunks_count; c++)
                {
                    if (chunk_is_long[c] == 0)
                    {
                        int stamp = c + 1;
                        int offset = chunk_cell_offsets[c];
                        int cell_count = chunk_cell_counts[c];
                        for (int k = 0; k < cell_count; k++)
                        {
                            int cell = grid_entry_cells[offset + k];
                            int slot_start = grid_bucket_starts[cell];
                            int slot_end = grid_bucket_starts[cell + 1];
                            for (int slot = slot_start; slot < slot_end; slot++)
                            {
                                int other = grid_sorted_segment[slot];
                                if (other > c && chunk_visited_stamps[other] != stamp)
                                {
                                    chunk_visited_stamps[other] = stamp;
                                    MarkBroadphaseChunksOverlapping(c, other);
                                }
                            }
                        }
                    }
                }
            }

            int long_chunks_count = long_chunks.size();
            for (int l = 0; l < long_chunks_count; l++)
            {
                int long_chunk = long_chunks[l];
                for (int other = 0; other < chunks_count; other++)
                {
                    if (other != long_chunk)
                    {
                        bool already_tested = chunk_is_long[other] != 0 && other < long_chunk;
                        if (!already_tested)
                        {
                            MarkBroadphaseChunksOverlapping(long_chunk, other);
                        }
                    }
                }
            }

            if (any_obstacle_touches_world_bounds)
            {
                int world_bound_chunk_id = chunks_count;
                for (int c = 0; c < chunks_count; c++)
                {
                    if (chunk_min_x[c] <= broadphase_margin ||
                        chunk_max_x[c] >= bounds_width_fixed - broadphase_margin ||
                        chunk_min_y[c] <= broadphase_margin ||
                        chunk_max_y[c] >= bounds_height_fixed - broadphase_margin)
                    {
                        chunk_overlap_a.push_back(c);
                        chunk_overlap_b.push_back(world_bound_chunk_id);
                    }
                }
            }
        }

        segment_ax.clear();
        segment_ay.clear();
        segment_bx.clear();
        segment_by.clear();
        segment_unwalkable_delta.clear();
        segment_walkable_delta.clear();
        segment_is_world_bound.clear();
        segment_is_dirty.clear();
        segment_obstacle_id.clear();
        segment_dynamic_obstacle_index.clear();
        segment_dynamic_direction.clear();
        segment_chunk_id.clear();

        int total_active_chunks = chunks_count + (any_obstacle_touches_world_bounds ? 1 : 0);
        chunk_seg_starts.resize(total_active_chunks);
        chunk_seg_ends.resize(total_active_chunks);
        for (int c = 0; c < total_active_chunks; c++)
        {
            chunk_seg_starts[c] = 0;
            chunk_seg_ends[c] = 0;
        }

        for (int i = 0; i < obstacles_count; i++)
        {
            int poly_count = obs_poly_counts[i];
            bool include_obstacle = obstacles[i].is_walkability_enabled || obstacles[i].is_dynamic_walkability;
            if (poly_count >= 3 && obs_is_isolated[i] == 0 && include_obstacle)
            {
                int poly_start = obs_poly_starts[i];
                int segment_obs_id = (obs_is_convex[i] != 0 || obs_is_self_simple[i] != 0) ? i : -1;

                int unwalkable_delta = 0;
                int walkable_delta = 0;
                int dynamic_obs_idx = -1;
                int dynamic_dir = 0;

                if (obstacles[i].is_dynamic_walkability)
                {
                    dynamic_obs_idx = i;
                    dynamic_dir = 1;
                }
                else
                {
                    unwalkable_delta = obstacles[i].isWalkable ? 0 : 1;
                    walkable_delta = obstacles[i].isWalkable ? 1 : 0;
                }

                int obs_c_start = obs_chunk_starts[i];
                int obs_c_count = obs_chunk_counts[i];
                int prev_seg_chunk = -1;
                int prev_corner = poly_count - 1;
                for (int c = 0; c < poly_count; c++)
                {
                    int seg_chunk = (obs_c_count <= 1) ? obs_c_start : (obs_c_start + (c / 16));
                    if (seg_chunk != prev_seg_chunk)
                    {
                        chunk_seg_starts[seg_chunk] = segment_ax.size();
                        chunk_seg_ends[seg_chunk] = segment_ax.size();
                        prev_seg_chunk = seg_chunk;
                    }
                    PushWorkingSegment(
                        obs_poly_x[poly_start + prev_corner],
                        obs_poly_y[poly_start + prev_corner],
                        obs_poly_x[poly_start + c],
                        obs_poly_y[poly_start + c],
                        unwalkable_delta,
                        walkable_delta,
                        0,
                        1,
                        segment_obs_id,
                        dynamic_obs_idx,
                        dynamic_dir,
                        seg_chunk);
                    chunk_seg_ends[seg_chunk] = segment_ax.size();
                    prev_corner = c;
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

        int world_bound_chunk_id = chunks_count;
        if (any_obstacle_touches_world_bounds)
        {
            chunk_seg_starts[world_bound_chunk_id] = segment_ax.size();
            chunk_seg_ends[world_bound_chunk_id] = segment_ax.size();
        }

        for (int b = 0; b < 4; b++)
        {
            int subdivide_count = 0;
            if (subdivide_world_bounds && obstacles_count > 0 && boundary_min_dist[b] > 0 && boundary_min_dist[b] < boundary_span[b])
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
                    PushWorkingSegment(previous_x, previous_y, sub_x, sub_y, 0, 0, 1, 1, -1, -1, 0, world_bound_chunk_id);
                    previous_x = sub_x;
                    previous_y = sub_y;
                }
                PushWorkingSegment(previous_x, previous_y, boundary_end_x[b], boundary_end_y[b], 0, 0, 1, 1, -1, -1, 0, world_bound_chunk_id);
                chunk_seg_ends[world_bound_chunk_id] = segment_ax.size();
            }
        }

        vertex_x.clear();
        vertex_y.clear();
        canonical_edge_u.clear();
        canonical_edge_v.clear();
        canonical_edge_unwalkable_delta.clear();
        canonical_edge_walkable_delta.clear();
        canonical_edge_base_unwalkable_delta.clear();
        canonical_edge_base_walkable_delta.clear();
        canonical_edge_is_world_bound.clear();
        canonical_edge_is_dirty.clear();
        canonical_edge_is_dynamic_constraint.clear();
        canonical_edge_chunk_id.clear();
        dynamic_edge_contrib_edge.clear();
        dynamic_edge_contrib_obstacle.clear();
        dynamic_edge_contrib_sign.clear();

        int overlap_pairs_count = chunk_overlap_a.size();
        int initial_segments_count = segment_ax.size();
        bool use_chunk_pair_mode = broadphase_ran && initial_segments_count > 0 && overlap_pairs_count <= initial_segments_count * 4;

        const int max_snap_passes = 4;
        const int max_cells_per_segment = 64;

        for (int pass = 0; pass < max_snap_passes; pass++)
        {
            int segments_count = segment_ax.size();
            if (segments_count == 0)
            {
                break;
            }

            bool filter_by_dirty = pass > 0;
            dirty_segments_list.clear();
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
                        dirty_segments_list.push_back(i);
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
                if (dirty_segments_list.size() == 0)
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
            segment_min_x.resize(segments_count);
            segment_max_x.resize(segments_count);
            segment_min_y.resize(segments_count);
            segment_max_y.resize(segments_count);

            for (int i = 0; i < segments_count; i++)
            {
                segment_split_heads[i] = -1;
                segment_split_counts[i] = 0;
                segment_min_x[i] = MinInt64(segment_ax[i], segment_bx[i]);
                segment_max_x[i] = MaxInt64(segment_ax[i], segment_bx[i]);
                segment_min_y[i] = MinInt64(segment_ay[i], segment_by[i]);
                segment_max_y[i] = MaxInt64(segment_ay[i], segment_by[i]);
            }

            if (pass == 0 && use_chunk_pair_mode)
            {
                for (int c = 0; c < chunks_count; c++)
                {
                    int s_start = chunk_seg_starts[c];
                    int s_end = chunk_seg_ends[c];
                    if (s_end - s_start > 1)
                    {
                        int obs_c = chunk_obs_id[c];
                        if (obs_is_convex[obs_c] == 0 && obs_is_self_simple[obs_c] == 0)
                        {
                            for (int i = s_start; i < s_end; i++)
                            {
                                for (int j = i + 1; j < s_end; j++)
                                {
                                    TestSegmentPair(i, j);
                                }
                            }
                        }
                    }
                }

                for (int p = 0; p < overlap_pairs_count; p++)
                {
                    int ca = chunk_overlap_a[p];
                    int cb = chunk_overlap_b[p];
                    int a_start = chunk_seg_starts[ca];
                    int a_end = chunk_seg_ends[ca];
                    int b_start = chunk_seg_starts[cb];
                    int b_end = chunk_seg_ends[cb];
                    if (a_start < a_end && b_start < b_end)
                    {
                        bool skip_same_simple = false;
                        if (ca < chunks_count && cb < chunks_count)
                        {
                            int obs_a = chunk_obs_id[ca];
                            if (obs_a == chunk_obs_id[cb] && (obs_is_convex[obs_a] != 0 || obs_is_self_simple[obs_a] != 0))
                            {
                                skip_same_simple = true;
                            }
                        }
                        if (!skip_same_simple)
                        {
                            for (int i = a_start; i < a_end; i++)
                            {
                                for (int j = b_start; j < b_end; j++)
                                {
                                    TestSegmentPair(i, j);
                                }
                            }
                        }
                    }
                }
            }
            else
            {
                segment_cell_offsets.resize(segments_count);
                segment_cell_counts.resize(segments_count);
                segment_is_long.resize(segments_count);
                segment_visited_stamps.resize(segments_count);

                for (int i = 0; i < segments_count; i++)
                {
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
                int64_t target_cell_size = ClampInt64((average_span * 3) / 2, min_cell_size, max_cell_size);
                const int max_flat_grid_cells = 16384;
                int cell_shift = ComputeGridShift(target_cell_size, bounds_width_fixed, bounds_height_fixed, max_flat_grid_cells);
                int grid_cols = (int)(bounds_width_fixed >> cell_shift) + 1;
                int grid_rows = (int)(bounds_height_fixed >> cell_shift) + 1;
                int total_cells = grid_cols * grid_rows;

                grid_entry_cells.clear();
                grid_entry_segment.clear();
                long_segments.clear();

                if ((int)grid_bucket_starts.size() < total_cells + 1)
                {
                    grid_bucket_starts.resize(total_cells + 1);
                }
                if ((int)grid_bucket_cursors.size() < total_cells)
                {
                    grid_bucket_cursors.resize(total_cells);
                }
                for (int b = 0; b < total_cells; b++)
                {
                    grid_bucket_cursors[b] = 0;
                }

                if (!filter_by_dirty)
                {
                    for (int i = 0; i < segments_count; i++)
                    {
                        int cell_start = grid_entry_cells.size();
                        if (CollectSegmentGridCellsFlat(
                                segment_ax[i],
                                segment_ay[i],
                                segment_bx[i],
                                segment_by[i],
                                segment_min_x[i],
                                segment_max_x[i],
                                segment_min_y[i],
                                segment_max_y[i],
                                cell_shift,
                                grid_rows,
                                max_cells_per_segment,
                                grid_entry_cells))
                        {
                            int cell_end = grid_entry_cells.size();
                            int added_cells = cell_end - cell_start;
                            segment_cell_offsets[i] = cell_start;
                            segment_cell_counts[i] = added_cells;
                            for (int c = 0; c < added_cells; c++)
                            {
                                int cell = grid_entry_cells[cell_start + c];
                                grid_entry_segment.push_back(i);
                                grid_bucket_cursors[cell]++;
                            }
                        }
                        else
                        {
                            segment_is_long[i] = 1;
                            long_segments.push_back(i);
                        }
                    }
                }
                else
                {
                    int dirty_count = dirty_segments_list.size();
                    for (int d = 0; d < dirty_count; d++)
                    {
                        int i = dirty_segments_list[d];
                        int cell_start = grid_entry_cells.size();
                        if (CollectSegmentGridCellsFlat(
                                segment_ax[i],
                                segment_ay[i],
                                segment_bx[i],
                                segment_by[i],
                                segment_min_x[i],
                                segment_max_x[i],
                                segment_min_y[i],
                                segment_max_y[i],
                                cell_shift,
                                grid_rows,
                                max_cells_per_segment,
                                grid_entry_cells))
                        {
                            int cell_end = grid_entry_cells.size();
                            int added_cells = cell_end - cell_start;
                            segment_cell_offsets[i] = cell_start;
                            segment_cell_counts[i] = added_cells;
                            for (int c = 0; c < added_cells; c++)
                            {
                                int cell = grid_entry_cells[cell_start + c];
                                grid_entry_segment.push_back(i);
                                grid_bucket_cursors[cell]++;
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
                    int running = 0;
                    for (int b = 0; b < total_cells; b++)
                    {
                        grid_bucket_starts[b] = running;
                        int count = grid_bucket_cursors[b];
                        grid_bucket_cursors[b] = running;
                        running += count;
                    }
                    grid_bucket_starts[total_cells] = running;

                    grid_sorted_segment.resize(entries_count);
                    for (int e = 0; e < entries_count; e++)
                    {
                        int cell = grid_entry_cells[e];
                        int slot = grid_bucket_cursors[cell];
                        grid_bucket_cursors[cell] = slot + 1;
                        grid_sorted_segment[slot] = grid_entry_segment[e];
                    }

                    if (!filter_by_dirty)
                    {
                        for (int i = 0; i < segments_count; i++)
                        {
                            if (segment_is_long[i] == 0)
                            {
                                int obs_i = segment_obstacle_id[i];
                                int stamp = i + 1;
                                int offset = segment_cell_offsets[i];
                                int cell_count = segment_cell_counts[i];
                                for (int c = 0; c < cell_count; c++)
                                {
                                    int cell = grid_entry_cells[offset + c];
                                    int slot_start = grid_bucket_starts[cell];
                                    int slot_end = grid_bucket_starts[cell + 1];
                                    for (int slot = slot_start; slot < slot_end; slot++)
                                    {
                                        int j = grid_sorted_segment[slot];
                                        if (j > i &&
                                            (obs_i < 0 || obs_i != segment_obstacle_id[j]) &&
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
                        int dirty_count = dirty_segments_list.size();
                        for (int d = 0; d < dirty_count; d++)
                        {
                            int i = dirty_segments_list[d];
                            if (segment_is_long[i] == 0)
                            {
                                int stamp = i + 1;
                                int offset = segment_cell_offsets[i];
                                int cell_count = segment_cell_counts[i];
                                for (int c = 0; c < cell_count; c++)
                                {
                                    int cell = grid_entry_cells[offset + c];
                                    int slot_start = grid_bucket_starts[cell];
                                    int slot_end = grid_bucket_starts[cell + 1];
                                    for (int slot = slot_start; slot < slot_end; slot++)
                                    {
                                        int j = grid_sorted_segment[slot];
                                        if (j > i && segment_visited_stamps[j] != stamp)
                                        {
                                            segment_visited_stamps[j] = stamp;
                                            TestSegmentPair(i, j);
                                        }
                                    }
                                }
                            }
                        }

                        for (int j = 0; j < segments_count; j++)
                        {
                            if (segment_is_dirty[j] == 0)
                            {
                                if (segment_max_x[j] >= dirty_min_x &&
                                    segment_min_x[j] <= dirty_max_x &&
                                    segment_max_y[j] >= dirty_min_y &&
                                    segment_min_y[j] <= dirty_max_y)
                                {
                                    int cx0 = (int)(ClampInt64(segment_min_x[j] - 1, 0, bounds_width_fixed) >> cell_shift);
                                    int cx1 = (int)(ClampInt64(segment_max_x[j] + 1, 0, bounds_width_fixed) >> cell_shift);
                                    int cy0 = (int)(ClampInt64(segment_min_y[j] - 1, 0, bounds_height_fixed) >> cell_shift);
                                    int cy1 = (int)(ClampInt64(segment_max_y[j] + 1, 0, bounds_height_fixed) >> cell_shift);

                                    if (cx0 == cx1 && cy0 == cy1)
                                    {
                                        int cell = cx0 * grid_rows + cy0;
                                        int slot_start = grid_bucket_starts[cell];
                                        int slot_end = grid_bucket_starts[cell + 1];
                                        if (slot_start < slot_end)
                                        {
                                            int stamp = j + 1;
                                            for (int slot = slot_start; slot < slot_end; slot++)
                                            {
                                                int i = grid_sorted_segment[slot];
                                                if (segment_visited_stamps[i] != stamp)
                                                {
                                                    segment_visited_stamps[i] = stamp;
                                                    TestSegmentPair(j, i);
                                                }
                                            }
                                        }
                                    }
                                    else
                                    {
                                        int64_t span_cx = (int64_t)(cx1 - cx0 + 1);
                                        int64_t span_cy = (int64_t)(cy1 - cy0 + 1);
                                        if (cx0 == cx1 || cy0 == cy1 || span_cx * span_cy <= 16)
                                        {
                                            if (span_cx * span_cy <= max_cells_per_segment)
                                            {
                                                int stamp = j + 1;
                                                for (int cx = cx0; cx <= cx1; cx++)
                                                {
                                                    int col_base = cx * grid_rows;
                                                    for (int cy = cy0; cy <= cy1; cy++)
                                                    {
                                                        int cell = col_base + cy;
                                                        int slot_start = grid_bucket_starts[cell];
                                                        int slot_end = grid_bucket_starts[cell + 1];
                                                        for (int slot = slot_start; slot < slot_end; slot++)
                                                        {
                                                            int i = grid_sorted_segment[slot];
                                                            if (segment_visited_stamps[i] != stamp)
                                                            {
                                                                segment_visited_stamps[i] = stamp;
                                                                TestSegmentPair(j, i);
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                            else
                                            {
                                                for (int d = 0; d < dirty_count; d++)
                                                {
                                                    int i = dirty_segments_list[d];
                                                    if (segment_is_long[i] == 0)
                                                    {
                                                        TestSegmentPair(j, i);
                                                    }
                                                }
                                            }
                                        }
                                        else
                                        {
                                            probe_cells.clear();
                                            if (CollectSegmentGridCellsFlat(
                                                    segment_ax[j],
                                                    segment_ay[j],
                                                    segment_bx[j],
                                                    segment_by[j],
                                                    segment_min_x[j],
                                                    segment_max_x[j],
                                                    segment_min_y[j],
                                                    segment_max_y[j],
                                                    cell_shift,
                                                    grid_rows,
                                                    max_cells_per_segment,
                                                    probe_cells))
                                            {
                                                int stamp = j + 1;
                                                int probe_cells_count = probe_cells.size();
                                                for (int c = 0; c < probe_cells_count; c++)
                                                {
                                                    int cell = probe_cells[c];
                                                    int slot_start = grid_bucket_starts[cell];
                                                    int slot_end = grid_bucket_starts[cell + 1];
                                                    for (int slot = slot_start; slot < slot_end; slot++)
                                                    {
                                                        int i = grid_sorted_segment[slot];
                                                        if (segment_visited_stamps[i] != stamp)
                                                        {
                                                            segment_visited_stamps[i] = stamp;
                                                            TestSegmentPair(j, i);
                                                        }
                                                    }
                                                }
                                            }
                                            else
                                            {
                                                for (int d = 0; d < dirty_count; d++)
                                                {
                                                    int i = dirty_segments_list[d];
                                                    if (segment_is_long[i] == 0)
                                                    {
                                                        TestSegmentPair(j, i);
                                                    }
                                                }
                                            }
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
                        int obs_long = segment_obstacle_id[long_segment];
                        for (int j = 0; j < segments_count; j++)
                        {
                            if (j != long_segment && (obs_long < 0 || obs_long != segment_obstacle_id[j]))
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
                        for (int j = 0; j < segments_count; j++)
                        {
                            if (j != long_segment)
                            {
                                bool already_tested_pair = segment_is_dirty[j] != 0 && segment_is_long[j] != 0 && j < long_segment;
                                if (!already_tested_pair)
                                {
                                    TestSegmentPair(long_segment, j);
                                }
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

            int maximum_vertices = (segments_count * 3) / 2 + total_splits + 8;
            int vertex_table_size = 64;
            const int max_hash_table_size = 1 << 23;
            int target_vertex_table = maximum_vertices > (max_hash_table_size / 2) ? max_hash_table_size : maximum_vertices * 2;
            int vertex_power_steps = 0;
            while (vertex_table_size < target_vertex_table && vertex_table_size < max_hash_table_size && vertex_power_steps < 32)
            {
                vertex_table_size = vertex_table_size * 2;
                vertex_power_steps++;
            }
            if (vertex_power_steps >= 32)
            {
                Debug::log("FixedPointGridNavMeshBuilder vertex hash table step limit reached");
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
            if (edge_power_steps >= 32)
            {
                Debug::log("FixedPointGridNavMeshBuilder edge hash table step limit reached");
            }

            canonical_edge_u.clear();
            canonical_edge_v.clear();
            canonical_edge_unwalkable_delta.clear();
            canonical_edge_walkable_delta.clear();
            canonical_edge_base_unwalkable_delta.clear();
            canonical_edge_base_walkable_delta.clear();
            canonical_edge_is_world_bound.clear();
            canonical_edge_is_dirty.clear();
            canonical_edge_is_dynamic_constraint.clear();
            canonical_edge_chunk_id.clear();
            dynamic_edge_contrib_edge.clear();
            dynamic_edge_contrib_obstacle.clear();
            dynamic_edge_contrib_sign.clear();
            edge_hash_table.resize(edge_table_size);
            for (int h = 0; h < edge_table_size; h++)
            {
                edge_hash_table[h] = -1;
            }

            bool has_last_vertex = false;
            int64_t last_vx = 0;
            int64_t last_vy = 0;
            int last_v_index = -1;

            for (int i = 0; i < segments_count; i++)
            {
                int64_t ax = segment_ax[i];
                int64_t ay = segment_ay[i];
                int64_t bx = segment_bx[i];
                int64_t by = segment_by[i];
                int unwalkable_delta = segment_unwalkable_delta[i];
                int walkable_delta = segment_walkable_delta[i];
                unsigned char is_world_bound = segment_is_world_bound[i];
                int dynamic_obs_idx = segment_dynamic_obstacle_index[i];
                int dynamic_dir = segment_dynamic_direction[i];
                int seg_chunk = segment_chunk_id[i];

                int start_v = -1;
                if (has_last_vertex && ax == last_vx && ay == last_vy)
                {
                    start_v = last_v_index;
                }
                else
                {
                    start_v = FindOrInsertVertex(ax, ay);
                }

                int end_v = -1;
                if (bx == ax && by == ay)
                {
                    end_v = start_v;
                }
                else
                {
                    end_v = FindOrInsertVertex(bx, by);
                }

                has_last_vertex = true;
                last_vx = bx;
                last_vy = by;
                last_v_index = end_v;

                int splits_count = segment_split_counts[i];
                if (splits_count == 0)
                {
                    InsertCanonicalDirectedEdge(start_v, end_v, unwalkable_delta, walkable_delta, is_world_bound, 0, dynamic_obs_idx, dynamic_dir, seg_chunk);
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
                    if (node != -1)
                    {
                        Debug::log("FixedPointGridNavMeshBuilder split collect step limit reached");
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

                    int previous_vertex = start_v;
                    for (int s = 0; s < collected; s++)
                    {
                        int order_index = temporary_split_order[s];
                        int split_vertex = FindOrInsertVertex(temporary_split_x[order_index], temporary_split_y[order_index]);
                        if (split_vertex != previous_vertex && split_vertex != end_v)
                        {
                            InsertCanonicalDirectedEdge(previous_vertex, split_vertex, unwalkable_delta, walkable_delta, is_world_bound, 1, dynamic_obs_idx, dynamic_dir, seg_chunk);
                            previous_vertex = split_vertex;
                        }
                    }
                    InsertCanonicalDirectedEdge(previous_vertex, end_v, unwalkable_delta, walkable_delta, is_world_bound, 1, dynamic_obs_idx, dynamic_dir, seg_chunk);
                }
            }

            if (total_splits == 0)
            {
                break;
            }

            if (pass == 0 && use_chunk_pair_mode)
            {
                int canonical_edges_count = canonical_edge_u.size();
                chunk_edge_counts.resize(total_active_chunks);
                chunk_has_dirty_edge.resize(total_active_chunks);
                for (int c = 0; c < total_active_chunks; c++)
                {
                    chunk_edge_counts[c] = 0;
                    chunk_has_dirty_edge[c] = 0;
                }

                segment_min_x.resize(canonical_edges_count);
                segment_max_x.resize(canonical_edges_count);
                segment_min_y.resize(canonical_edges_count);
                segment_max_y.resize(canonical_edges_count);

                for (int e = 0; e < canonical_edges_count; e++)
                {
                    bool is_active_edge =
                        canonical_edge_base_unwalkable_delta[e] != 0 ||
                        canonical_edge_base_walkable_delta[e] != 0 ||
                        canonical_edge_is_world_bound[e] != 0 ||
                        canonical_edge_is_dynamic_constraint[e] != 0;
                    if (is_active_edge)
                    {
                        int c = canonical_edge_chunk_id[e];
                        if (c >= 0 && c < total_active_chunks)
                        {
                            chunk_edge_counts[c]++;
                            if (canonical_edge_is_dirty[e] != 0)
                            {
                                chunk_has_dirty_edge[c] = 1;
                            }
                            int u = canonical_edge_u[e];
                            int v = canonical_edge_v[e];
                            int64_t ux = vertex_x[u];
                            int64_t uy = vertex_y[u];
                            int64_t vx = vertex_x[v];
                            int64_t vy = vertex_y[v];
                            segment_min_x[e] = MinInt64(ux, vx);
                            segment_max_x[e] = MaxInt64(ux, vx);
                            segment_min_y[e] = MinInt64(uy, vy);
                            segment_max_y[e] = MaxInt64(uy, vy);
                        }
                    }
                }

                chunk_edge_starts.resize(total_active_chunks + 1);
                int edge_running = 0;
                for (int c = 0; c < total_active_chunks; c++)
                {
                    chunk_edge_starts[c] = edge_running;
                    int cnt = chunk_edge_counts[c];
                    chunk_edge_counts[c] = edge_running;
                    edge_running += cnt;
                }
                chunk_edge_starts[total_active_chunks] = edge_running;

                chunk_sorted_edges.resize(edge_running);
                for (int e = 0; e < canonical_edges_count; e++)
                {
                    bool is_active_edge =
                        canonical_edge_base_unwalkable_delta[e] != 0 ||
                        canonical_edge_base_walkable_delta[e] != 0 ||
                        canonical_edge_is_world_bound[e] != 0 ||
                        canonical_edge_is_dynamic_constraint[e] != 0;
                    if (is_active_edge)
                    {
                        int c = canonical_edge_chunk_id[e];
                        if (c >= 0 && c < total_active_chunks)
                        {
                            int slot = chunk_edge_counts[c];
                            chunk_edge_counts[c] = slot + 1;
                            chunk_sorted_edges[slot] = e;
                        }
                    }
                }

                bool any_pass1_split = false;
                for (int c = 0; c < total_active_chunks; c++)
                {
                    if (any_pass1_split)
                    {
                        break;
                    }
                    if (chunk_has_dirty_edge[c] != 0)
                    {
                        int e_start = chunk_edge_starts[c];
                        int e_end = chunk_edge_starts[c + 1];
                        for (int a_idx = e_start; a_idx < e_end; a_idx++)
                        {
                            if (any_pass1_split)
                            {
                                break;
                            }
                            int e1 = chunk_sorted_edges[a_idx];
                            unsigned char d1 = canonical_edge_is_dirty[e1];
                            for (int b_idx = a_idx + 1; b_idx < e_end; b_idx++)
                            {
                                int e2 = chunk_sorted_edges[b_idx];
                                if (d1 != 0 || canonical_edge_is_dirty[e2] != 0)
                                {
                                    if (HasCanonicalEdgePairSplit(e1, e2))
                                    {
                                        any_pass1_split = true;
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }

                for (int p = 0; p < overlap_pairs_count; p++)
                {
                    if (any_pass1_split)
                    {
                        break;
                    }
                    int ca = chunk_overlap_a[p];
                    int cb = chunk_overlap_b[p];
                    if (chunk_has_dirty_edge[ca] != 0 || chunk_has_dirty_edge[cb] != 0)
                    {
                        int a_start = chunk_edge_starts[ca];
                        int a_end = chunk_edge_starts[ca + 1];
                        int b_start = chunk_edge_starts[cb];
                        int b_end = chunk_edge_starts[cb + 1];
                        for (int a_idx = a_start; a_idx < a_end; a_idx++)
                        {
                            if (any_pass1_split)
                            {
                                break;
                            }
                            int e1 = chunk_sorted_edges[a_idx];
                            unsigned char d1 = canonical_edge_is_dirty[e1];
                            for (int b_idx = b_start; b_idx < b_end; b_idx++)
                            {
                                int e2 = chunk_sorted_edges[b_idx];
                                if (d1 != 0 || canonical_edge_is_dirty[e2] != 0)
                                {
                                    if (HasCanonicalEdgePairSplit(e1, e2))
                                    {
                                        any_pass1_split = true;
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }

                if (!any_pass1_split)
                {
                    break;
                }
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
                segment_obstacle_id.clear();
                segment_dynamic_obstacle_index.clear();
                segment_dynamic_direction.clear();
                segment_chunk_id.clear();

                int canonical_edges_count = canonical_edge_u.size();
                for (int e = 0; e < canonical_edges_count; e++)
                {
                    if (canonical_edge_base_unwalkable_delta[e] != 0 ||
                        canonical_edge_base_walkable_delta[e] != 0 ||
                        canonical_edge_is_world_bound[e] != 0)
                    {
                        int u = canonical_edge_u[e];
                        int v = canonical_edge_v[e];
                        PushWorkingSegment(
                            vertex_x[u],
                            vertex_y[u],
                            vertex_x[v],
                            vertex_y[v],
                            canonical_edge_base_unwalkable_delta[e],
                            canonical_edge_base_walkable_delta[e],
                            canonical_edge_is_world_bound[e],
                            canonical_edge_is_dirty[e],
                            -1,
                            -1,
                            0,
                            canonical_edge_chunk_id[e]);
                    }
                }

                int contrib_count = dynamic_edge_contrib_edge.size();
                for (int k = 0; k < contrib_count; k++)
                {
                    int e = dynamic_edge_contrib_edge[k];
                    int u = canonical_edge_u[e];
                    int v = canonical_edge_v[e];
                    PushWorkingSegment(
                        vertex_x[u],
                        vertex_y[u],
                        vertex_x[v],
                        vertex_y[v],
                        0,
                        0,
                        0,
                        canonical_edge_is_dirty[e],
                        -1,
                        dynamic_edge_contrib_obstacle[k],
                        dynamic_edge_contrib_sign[k],
                        canonical_edge_chunk_id[e]);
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

        compacted_edge_map.resize(canonical_edges_count);
        compacted_edge_swapped.resize(canonical_edges_count);
        for (int e = 0; e < canonical_edges_count; e++)
        {
            compacted_edge_map[e] = -1;
            compacted_edge_swapped[e] = 0;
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
                if (canonical_edge_base_unwalkable_delta[e] != 0 ||
                    canonical_edge_base_walkable_delta[e] != 0 ||
                    canonical_edge_is_dynamic_constraint[e] != 0)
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
        for (int e = 0; e < canonical_edges_count; e++)
        {
            bool has_base_delta = canonical_edge_base_unwalkable_delta[e] != 0 || canonical_edge_base_walkable_delta[e] != 0;
            bool is_dynamic = canonical_edge_is_dynamic_constraint[e] != 0;
            if (has_base_delta || is_dynamic || (any_obstacle_touches_world_bounds && canonical_edge_is_world_bound[e] != 0))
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
                    canonical_edge_base_unwalkable_delta[e] = -canonical_edge_base_unwalkable_delta[e];
                    canonical_edge_base_walkable_delta[e] = -canonical_edge_base_walkable_delta[e];
                    canonical_edge_unwalkable_delta[e] = -canonical_edge_unwalkable_delta[e];
                    canonical_edge_walkable_delta[e] = -canonical_edge_walkable_delta[e];
                    compacted_edge_swapped[e] = 1;
                }

                compacted_edge_map[e] = kept_edges_write;
                canonical_edge_u[kept_edges_write] = new_u;
                canonical_edge_v[kept_edges_write] = new_v;
                canonical_edge_base_unwalkable_delta[kept_edges_write] = canonical_edge_base_unwalkable_delta[e];
                canonical_edge_base_walkable_delta[kept_edges_write] = canonical_edge_base_walkable_delta[e];
                canonical_edge_unwalkable_delta[kept_edges_write] = canonical_edge_base_unwalkable_delta[e];
                canonical_edge_walkable_delta[kept_edges_write] = canonical_edge_base_walkable_delta[e];
                canonical_edge_is_world_bound[kept_edges_write] = canonical_edge_is_world_bound[e];
                canonical_edge_is_dynamic_constraint[kept_edges_write] = canonical_edge_is_dynamic_constraint[e];
                kept_edges_write++;

                out_constraint_edges.push_back(ConstraintEdge{
                    .p = new_u,
                    .q = new_v});
            }
        }

        int contrib_count = dynamic_edge_contrib_edge.size();
        for (int k = 0; k < contrib_count; k++)
        {
            int old_e = dynamic_edge_contrib_edge[k];
            dynamic_edge_contrib_edge[k] = compacted_edge_map[old_e];
            if (compacted_edge_swapped[old_e] != 0)
            {
                dynamic_edge_contrib_sign[k] = -dynamic_edge_contrib_sign[k];
            }
        }

        canonical_edge_u.resize(kept_edges_write);
        canonical_edge_v.resize(kept_edges_write);
        canonical_edge_unwalkable_delta.resize(kept_edges_write);
        canonical_edge_walkable_delta.resize(kept_edges_write);
        canonical_edge_base_unwalkable_delta.resize(kept_edges_write);
        canonical_edge_base_walkable_delta.resize(kept_edges_write);
        canonical_edge_is_world_bound.resize(kept_edges_write);
        canonical_edge_is_dynamic_constraint.resize(kept_edges_write);

        for (int i = 0; i < obstacles_count; i++)
        {
            if (obs_is_isolated[i] != 0)
            {
                int poly_start = obs_poly_starts[i];
                int poly_count = obs_poly_counts[i];
                int base_vertex = compacted_vertex_x.size();

                for (int c = 0; c < poly_count; c++)
                {
                    compacted_vertex_x.push_back(obs_poly_x[poly_start + c]);
                    compacted_vertex_y.push_back(obs_poly_y[poly_start + c]);
                }

                int prev_corner = poly_count - 1;
                for (int c = 0; c < poly_count; c++)
                {
                    int p = base_vertex + prev_corner;
                    int q = base_vertex + c;
                    int u = p;
                    int v = q;
                    int delta = 1;
                    if (p > q)
                    {
                        u = q;
                        v = p;
                        delta = -1;
                    }

                    canonical_edge_u.push_back(u);
                    canonical_edge_v.push_back(v);
                    canonical_edge_unwalkable_delta.push_back(delta);
                    canonical_edge_walkable_delta.push_back(0);
                    canonical_edge_base_unwalkable_delta.push_back(delta);
                    canonical_edge_base_walkable_delta.push_back(0);
                    canonical_edge_is_world_bound.push_back(0);
                    canonical_edge_is_dynamic_constraint.push_back(0);

                    out_constraint_edges.push_back(ConstraintEdge{
                        .p = u,
                        .q = v});

                    prev_corner = c;
                }
            }
        }

        ApplyDynamicObstacleStates(obstacles);

        int final_vertices_count = compacted_vertex_x.size();
        out_points.resize(final_vertices_count);
        for (int v = 0; v < final_vertices_count; v++)
        {
            float px = (float)(origin_x + (double)compacted_vertex_x[v] * inverse_coordinate_scale);
            float py = (float)(origin_y + (double)compacted_vertex_y[v] * inverse_coordinate_scale);
            out_points[v] = Float2(px, py);
        }

        int final_edges_count = canonical_edge_u.size();
        int non_zero_or_dynamic_edges = 0;
        for (int e = 0; e < final_edges_count; e++)
        {
            if (canonical_edge_unwalkable_delta[e] != 0 ||
                canonical_edge_walkable_delta[e] != 0 ||
                canonical_edge_is_dynamic_constraint[e] != 0)
            {
                non_zero_or_dynamic_edges++;
            }
        }

        if (non_zero_or_dynamic_edges == 0)
        {
            edge_hash_table.clear();
            return;
        }

        const int max_edge_table_size = 1 << 23;
        int final_edge_table_size = 64;
        int target_final_edge_table = non_zero_or_dynamic_edges > (max_edge_table_size / 2) ? max_edge_table_size : (non_zero_or_dynamic_edges + 8) * 2;
        int final_edge_power_steps = 0;
        while (final_edge_table_size < target_final_edge_table && final_edge_table_size < max_edge_table_size && final_edge_power_steps < 32)
        {
            final_edge_table_size = final_edge_table_size * 2;
            final_edge_power_steps++;
        }
        if (final_edge_power_steps >= 32)
        {
            Debug::log("FixedPointGridNavMeshBuilder final edge hash table step limit reached");
        }

        edge_hash_table.resize(final_edge_table_size);
        for (int h = 0; h < final_edge_table_size; h++)
        {
            edge_hash_table[h] = -1;
        }
        int final_edge_mask = final_edge_table_size - 1;
        for (int e = 0; e < final_edges_count; e++)
        {
            if (canonical_edge_unwalkable_delta[e] != 0 ||
                canonical_edge_walkable_delta[e] != 0 ||
                canonical_edge_is_dynamic_constraint[e] != 0)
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
                if (probe_steps >= final_edge_table_size)
                {
                    Debug::log("FixedPointGridNavMeshBuilder final edge hash table probe limit reached");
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
