#ifndef RTS_NAV_MESH_BUILDER_MODE_HPP
#define RTS_NAV_MESH_BUILDER_MODE_HPP

namespace rts
{
    struct NavMeshBuilderMode
    {
        static constexpr int LEGACY = 0;
        static constexpr int FIXED_POINT_GRID = 1;
        static constexpr int TILED_FIXED_POINT = 2;
        static constexpr int COUNT = 3;
    };
}

#endif
