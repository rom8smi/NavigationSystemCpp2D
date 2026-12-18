#ifndef DYNAMIC_GATE_STATE_HPP
#define DYNAMIC_GATE_STATE_HPP

#include "rts/math/float2.hpp"
#include "rts/math/float3.hpp"

namespace rts
{
    struct DynamicGateState
    {
        int obstacle_index;
        int visible_mesh_index;
        Float2 center;
        Float3 size;
        float toggle_interval;
        float time_passed;
        bool is_open;
    };
}

#endif
