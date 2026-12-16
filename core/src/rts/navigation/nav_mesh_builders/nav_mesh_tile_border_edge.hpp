#ifndef RTS_NAV_MESH_TILE_BORDER_EDGE_HPP
#define RTS_NAV_MESH_TILE_BORDER_EDGE_HPP

#include <cstdint>

namespace rts
{
    struct NavMeshTileBorderEdge
    {
        int halfedge;
        int64_t low_coord;
        int64_t high_coord;
        unsigned char start_is_low;
    };
}

#endif
