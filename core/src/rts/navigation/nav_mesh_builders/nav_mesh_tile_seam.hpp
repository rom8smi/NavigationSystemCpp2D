#ifndef RTS_NAV_MESH_TILE_SEAM_HPP
#define RTS_NAV_MESH_TILE_SEAM_HPP

#include <vector>

using namespace std;

namespace rts
{
    struct NavMeshTileSeam
    {
        int tile_a;
        int tile_b;
        bool is_vertical;
        vector<int> he_a;
        vector<int> he_b;

        NavMeshTileSeam();
    };
}

#endif
