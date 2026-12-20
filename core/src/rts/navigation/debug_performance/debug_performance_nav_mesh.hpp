#ifndef RTS_DEBUG_PERFORMANCE_NAV_MESH_HPP
#define RTS_DEBUG_PERFORMANCE_NAV_MESH_HPP

#include "rts/navigation/nav_mesh.hpp"
#include "rts/file/file.hpp"

namespace rts
{
    struct DebugPerformanceNavMesh
    {
        void start();
        void WriteTimings(const NavMeshProfileTimings &timings);
        void Create(
            NavMesh &nav_mesh,
            vector<Obstacle> &obstacles,
            Aabb &bounds,
            const string &reason);
        void UpdateWalkabilityOnly(
            NavMesh &nav_mesh,
            vector<Obstacle> &obstacles,
            const string &reason);
    };
}

#endif
