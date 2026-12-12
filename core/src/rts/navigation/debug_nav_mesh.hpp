#ifndef RTS_DEBUG_NAV_MESH_HPP
#define RTS_DEBUG_NAV_MESH_HPP

#include "nav_mesh.hpp"
#include "rts/file/file.hpp"

namespace rts
{
    struct DebugNavMesh
    {
        bool run_edges_constrained_test;
        int failed_edges_constrained_tests_count;

        void ready(bool p_run_tests);
        void Create(
            NavMesh &nav_mesh,
            vector<Obstacle> &obstacles,
            Aabb &bounds,
            const string &reason);
    };
}

#endif
