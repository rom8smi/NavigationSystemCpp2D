#ifndef RANDOM_DYNAMIC_OBSTACLE_HPP
#define RANDOM_DYNAMIC_OBSTACLE_HPP

#include "rts/math/float2.hpp"
#include "rts/math/float3.hpp"

using namespace std;

namespace rts
{
    struct RandomDynamicObstacle
    {
        float remaining_time;
        Float2 center;
        Float3 size;
        float rotation;
    };
}

#endif
