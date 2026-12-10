#ifndef RTS_DELAUNATOR_TRIANGLE_HPP
#define RTS_DELAUNATOR_TRIANGLE_HPP

#include <vector>

using namespace std;

namespace rts
{
	struct DelaunatorTriangle
	{
        int index;
        vector<int> points;
    };
}

#endif
