#ifndef MAZE_GRID_HPP
#define MAZE_GRID_HPP

#include <vector>

using namespace std;

namespace rts
{
    struct MazeGrid
    {
        int cols;
        int rows;
        vector<unsigned char> vertical_walls;
        vector<unsigned char> horizontal_walls;

        MazeGrid();
        void initialize(int p_cols, int p_rows);
        bool has_vertical_wall(int col, int row) const;
        bool has_horizontal_wall(int col, int row) const;
        void set_vertical_wall(int col, int row, bool enabled);
        void set_horizontal_wall(int col, int row, bool enabled);
    };
}

#endif
