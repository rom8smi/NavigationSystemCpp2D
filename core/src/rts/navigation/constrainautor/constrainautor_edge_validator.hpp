#ifndef RTS_CONSTRAINAUTOR_EDGE_VALIDATOR_HPP
#define RTS_CONSTRAINAUTOR_EDGE_VALIDATOR_HPP

#include <vector>
#include "rts/navigation/delaunator/delaunator.hpp"
#include "rts/navigation/constrainautor/constraint_edge.hpp"

using namespace std;

namespace rts
{
    struct ConstrainautorEdgeValidator
    {
        static int edges_constrained_test(const string &key, Delaunator &delaunator, vector<ConstraintEdge> &constraint_edges);
    };
}

#endif
