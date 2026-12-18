#ifndef DYNAMIC_GATE_SPAWNER_HPP
#define DYNAMIC_GATE_SPAWNER_HPP

#include "rts/math/float2.hpp"
#include "rts/math/float3.hpp"

namespace rts
{
    struct DynamicGateSpawner
    {
        Float2 center;
        Float3 size;
        float toggle_interval;
        float phase_offset;
        bool starts_open;
    };
}

#endif
