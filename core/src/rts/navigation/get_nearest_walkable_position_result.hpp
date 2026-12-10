#ifndef RTS_GET_NEAREST_WALKABLE_POSITION_RESULT_HPP
#define RTS_GET_NEAREST_WALKABLE_POSITION_RESULT_HPP

#include "rts/math/float2.hpp"

namespace rts
{
    struct GetNearestWalkablePositionResult
    {
        bool wasMoved;
        Float2 position;
    };
}

#endif
