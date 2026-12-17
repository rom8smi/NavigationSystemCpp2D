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
        bool goal_is_clamped;
        int nav_mesh_build_version;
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

        bool has_dir_grid;
        vector<float> dir_grid_x;
        vector<float> dir_grid_y;

        NavMeshFlowField();
        void Clear();
        bool IsTriangleCovered(int tri) const;
    };
}

#endif
