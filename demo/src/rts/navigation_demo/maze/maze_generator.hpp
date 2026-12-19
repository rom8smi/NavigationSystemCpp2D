#ifndef MAZE_GENERATOR_HPP
#define MAZE_GENERATOR_HPP

#include "maze_grid.hpp"
#include "maze_wall_rectangle.hpp"
#include <cstdint>
#include <vector>

using namespace std;

namespace rts
{
    struct MazeGenerator
    {
        static constexpr int SIDE_LEFT = 0;
        static constexpr int SIDE_RIGHT = 1;
        static constexpr int SIDE_BOTTOM = 2;
        static constexpr int SIDE_TOP = 3;

        static void generate_randomized_dfs(
            int cols,
            int rows,
            uint64_t seed,
            int start_col,
            int start_row,
            MazeGrid &out_grid);
        static void open_perimeter_exit(
            MazeGrid &grid,
            int side,
            int index);
        static void build_merged_wall_rectangles(
            const MazeGrid &grid,
            const Float2 &origin,
            float cell_pitch,
            float wall_thickness,
            vector<MazeWallRectangle> &out_rectangles);
    };
}

#endif
