#include "maze_generator.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/random.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    void MazeGenerator::generate_randomized_dfs(
        int cols,
        int rows,
        uint64_t seed,
        int start_col,
        int start_row,
        MazeGrid &out_grid)
    {
        out_grid.initialize(cols, rows);
        if (cols <= 0 || rows <= 0)
        {
            return;
        }

        int cell_count = cols * rows;
        vector<unsigned char> visited;
        visited.resize(cell_count);
        for (int i = 0; i < cell_count; i++)
        {
            visited[i] = 0;
        }

        Random maze_random;
        maze_random.set_seed(seed);

        int clamped_start_col = MathUtils::clamp(start_col, 0, cols - 1);
        int clamped_start_row = MathUtils::clamp(start_row, 0, rows - 1);

        vector<int> stack_col;
        vector<int> stack_row;
        visited[clamped_start_row * cols + clamped_start_col] = 1;
        stack_col.push_back(clamped_start_col);
        stack_row.push_back(clamped_start_row);

        int dfs_steps = 0;
        int max_dfs_steps = cell_count * 4 + 64;
        while (stack_col.size() > 0 && dfs_steps < max_dfs_steps)
        {
            dfs_steps++;
            int top_index = (int)stack_col.size() - 1;
            int c = stack_col[top_index];
            int r = stack_row[top_index];

            int neighbor_col[4];
            int neighbor_row[4];
            int neighbor_dir[4];
            int neighbor_count = 0;

            if (c > 0 && visited[r * cols + (c - 1)] == 0)
            {
                neighbor_col[neighbor_count] = c - 1;
                neighbor_row[neighbor_count] = r;
                neighbor_dir[neighbor_count] = 0;
                neighbor_count++;
            }
            if (c + 1 < cols && visited[r * cols + (c + 1)] == 0)
            {
                neighbor_col[neighbor_count] = c + 1;
                neighbor_row[neighbor_count] = r;
                neighbor_dir[neighbor_count] = 1;
                neighbor_count++;
            }
            if (r > 0 && visited[(r - 1) * cols + c] == 0)
            {
                neighbor_col[neighbor_count] = c;
                neighbor_row[neighbor_count] = r - 1;
                neighbor_dir[neighbor_count] = 2;
                neighbor_count++;
            }
            if (r + 1 < rows && visited[(r + 1) * cols + c] == 0)
            {
                neighbor_col[neighbor_count] = c;
                neighbor_row[neighbor_count] = r + 1;
                neighbor_dir[neighbor_count] = 3;
                neighbor_count++;
            }

            if (neighbor_count > 0)
            {
                int pick = maze_random.next_int(0, neighbor_count - 1);
                int next_col = neighbor_col[pick];
                int next_row = neighbor_row[pick];
                int dir = neighbor_dir[pick];

                if (dir == 0)
                {
                    out_grid.set_vertical_wall(c, r, false);
                }
                else if (dir == 1)
                {
                    out_grid.set_vertical_wall(c + 1, r, false);
                }
                else if (dir == 2)
                {
                    out_grid.set_horizontal_wall(c, r, false);
                }
                else
                {
                    out_grid.set_horizontal_wall(c, r + 1, false);
                }

                visited[next_row * cols + next_col] = 1;
                stack_col.push_back(next_col);
                stack_row.push_back(next_row);
            }
            else
            {
                stack_col.pop_back();
                stack_row.pop_back();
            }
        }

        if (dfs_steps >= max_dfs_steps)
        {
            Debug::log("MazeGenerator::generate_randomized_dfs DFS step limit reached");
        }
    }

    void MazeGenerator::open_perimeter_exit(
        MazeGrid &grid,
        int side,
        int index)
    {
        if (side == SIDE_LEFT)
        {
            grid.set_vertical_wall(0, index, false);
        }
        else if (side == SIDE_RIGHT)
        {
            grid.set_vertical_wall(grid.cols, index, false);
        }
        else if (side == SIDE_BOTTOM)
        {
            grid.set_horizontal_wall(index, 0, false);
        }
        else if (side == SIDE_TOP)
        {
            grid.set_horizontal_wall(index, grid.rows, false);
        }
    }

    void MazeGenerator::build_merged_wall_rectangles(
        const MazeGrid &grid,
        const Float2 &origin,
        float cell_pitch,
        float wall_thickness,
        vector<MazeWallRectangle> &out_rectangles)
    {
        out_rectangles.clear();
        int cols = grid.cols;
        int rows = grid.rows;
        if (cols <= 0 || rows <= 0)
        {
            return;
        }

        float half_thickness = 0.5f * wall_thickness;

        // Merge contiguous horizontal wall runs
        int max_h_steps = cols * 2 + 16;
        for (int r = 0; r <= rows; r++)
        {
            int c = 0;
            int h_steps = 0;
            while (c < cols && h_steps < max_h_steps)
            {
                h_steps++;
                if (!grid.has_horizontal_wall(c, r))
                {
                    c++;
                }
                else
                {
                    int run_start = c;
                    int run_steps = 0;
                    while (c < cols && grid.has_horizontal_wall(c, r) && run_steps < max_h_steps)
                    {
                        c++;
                        run_steps++;
                    }
                    if (run_steps >= max_h_steps)
                    {
                        Debug::log("MazeGenerator::build_merged_wall_rectangles horizontal wall run step limit reached");
                    }
                    int run_end = c;
                    float x0 = origin.x + (float)run_start * cell_pitch - half_thickness;
                    float x1 = origin.x + (float)run_end * cell_pitch + half_thickness;
                    float y = origin.y + (float)r * cell_pitch;
                    out_rectangles.push_back(MazeWallRectangle{
                        .center = Float2(0.5f * (x0 + x1), y),
                        .size = Float2(x1 - x0, wall_thickness)});
                }
            }
            if (h_steps >= max_h_steps)
            {
                Debug::log("MazeGenerator::build_merged_wall_rectangles horizontal wall scan step limit reached");
            }
        }

        // Merge contiguous vertical wall runs, trimming ends that meet a horizontal wall to avoid Z-fighting
        int max_v_steps = rows * 2 + 16;
        for (int c = 0; c <= cols; c++)
        {
            int r = 0;
            int v_steps = 0;
            while (r < rows && v_steps < max_v_steps)
            {
                v_steps++;
                if (!grid.has_vertical_wall(c, r))
                {
                    r++;
                }
                else
                {
                    int run_start = r;
                    int run_steps = 0;
                    while (r < rows && grid.has_vertical_wall(c, r) && run_steps < max_v_steps)
                    {
                        r++;
                        run_steps++;
                    }
                    if (run_steps >= max_v_steps)
                    {
                        Debug::log("MazeGenerator::build_merged_wall_rectangles vertical wall run step limit reached");
                    }
                    int run_end = r;

                    bool start_has_horizontal =
                        grid.has_horizontal_wall(c - 1, run_start) ||
                        grid.has_horizontal_wall(c, run_start);
                    bool end_has_horizontal =
                        grid.has_horizontal_wall(c - 1, run_end) ||
                        grid.has_horizontal_wall(c, run_end);

                    float y0 = origin.y + (float)run_start * cell_pitch +
                               (start_has_horizontal ? half_thickness : -half_thickness);
                    float y1 = origin.y + (float)run_end * cell_pitch -
                               (end_has_horizontal ? half_thickness : -half_thickness);

                    if (y1 > y0 + 0.05f)
                    {
                        float x = origin.x + (float)c * cell_pitch;
                        out_rectangles.push_back(MazeWallRectangle{
                            .center = Float2(x, 0.5f * (y0 + y1)),
                            .size = Float2(wall_thickness, y1 - y0)});
                    }
                }
            }
            if (v_steps >= max_v_steps)
            {
                Debug::log("MazeGenerator::build_merged_wall_rectangles vertical wall scan step limit reached");
            }
        }
    }
}
