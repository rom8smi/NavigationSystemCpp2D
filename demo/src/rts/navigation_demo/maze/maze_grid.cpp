#include "maze_grid.hpp"

namespace rts
{
    MazeGrid::MazeGrid()
    {
        cols = 0;
        rows = 0;
    }

    void MazeGrid::initialize(int p_cols, int p_rows)
    {
        cols = p_cols > 0 ? p_cols : 0;
        rows = p_rows > 0 ? p_rows : 0;

        int vertical_count = (cols + 1) * rows;
        vertical_walls.resize(vertical_count);
        for (int i = 0; i < vertical_count; i++)
        {
            vertical_walls[i] = 1;
        }

        int horizontal_count = cols * (rows + 1);
        horizontal_walls.resize(horizontal_count);
        for (int i = 0; i < horizontal_count; i++)
        {
            horizontal_walls[i] = 1;
        }
    }

    bool MazeGrid::has_vertical_wall(int col, int row) const
    {
        if (col < 0 || col > cols || row < 0 || row >= rows)
        {
            return false;
        }
        return vertical_walls[row * (cols + 1) + col] != 0;
    }

    bool MazeGrid::has_horizontal_wall(int col, int row) const
    {
        if (col < 0 || col >= cols || row < 0 || row > rows)
        {
            return false;
        }
        return horizontal_walls[row * cols + col] != 0;
    }

    void MazeGrid::set_vertical_wall(int col, int row, bool enabled)
    {
        if (col >= 0 && col <= cols && row >= 0 && row < rows)
        {
            vertical_walls[row * (cols + 1) + col] = enabled ? 1 : 0;
        }
    }

    void MazeGrid::set_horizontal_wall(int col, int row, bool enabled)
    {
        if (col >= 0 && col < cols && row >= 0 && row <= rows)
        {
            horizontal_walls[row * cols + col] = enabled ? 1 : 0;
        }
    }
}
