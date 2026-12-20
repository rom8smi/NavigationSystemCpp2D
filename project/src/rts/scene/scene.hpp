#ifndef SCENE_HPP
#define SCENE_HPP

#include "rts/math/float3.hpp"
#include <vector>

namespace rts
{
    struct Scene
    {
        Float3 camera_position;
        Float3 camera_rotation;
        bool perspective_camera;
        float camera_size;
        float camera_fov;
        bool show_terrain;
        bool run_navigation_tests;
    };
}

#endif
