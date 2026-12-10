#ifndef DELAUNATOR_TRIANGLE_HPP
#define DELAUNATOR_TRIANGLE_HPP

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
