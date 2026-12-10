#ifndef RTS_PATH_HPP
#define RTS_PATH_HPP

#include "rts/math/float2.hpp"
#include <vector>

using namespace std;

namespace rts
{
    struct Path
    {
        vector<Float2> waypoints;
        bool success;
        int lowestHCostNode;
    };
}

#endif
