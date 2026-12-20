#ifndef RTS_NAV_MESH_FLOW_FIELD_HPP
#define RTS_NAV_MESH_FLOW_FIELD_HPP

#include "rts/math/float2.hpp"
#include <vector>

using namespace std;

namespace rts
{
    struct NavMeshFlowField
    {
        int goal_triangle;
        Float2 goal_position;
        bool is_built_for_current_nav_mesh;
        int last_used_step;
        int last_rebuilt_step;
        int next_allowed_refresh_step;
        int active_agents_count;
        int field_stamp;
        bool is_complete;
        float last_build_congestion_sum;
        vector<int> triangle_stamp;
        vector<float> triangle_built_congestion;
        vector<float> triangle_cost;
        vector<int> triangle_next_halfedge;
        vector<int> triangle_next_triangle;
        vector<Float2> triangle_portal_point;

        NavMeshFlowField();
        void Clear();
        void ShiftOrigin(Float2 delta);
        bool IsTriangleCovered(int tri) const;
    };
}

#endif
