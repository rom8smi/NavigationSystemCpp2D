#ifndef RTS_AABB_HPP
#define RTS_AABB_HPP

#include "rts/math/float2.hpp"

namespace rts
{
    struct Aabb
    {
        float minX;
        float maxX;
        float minY;
        float maxY;

        bool IsInside(const Float2 &point) const;
        bool IsInsideOrOnTheBoundary(Float2 &point);
        static bool AreBoundsOverlapping(Aabb &boundsA, Aabb &boundsB);
        string GetString();
    };
}

#endif
