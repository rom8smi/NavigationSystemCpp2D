#include "nav_mesh_flow_field.hpp"

namespace rts
{
    NavMeshFlowField::NavMeshFlowField()
    {
        goal_triangle = -1;
        goal_position = Float2(0.0f, 0.0f);
        goal_is_clamped = false;
        nav_mesh_build_version = -1;
        last_used_step = 0;
        last_rebuilt_step = -1;
        next_allowed_refresh_step = 0;
        active_agents_count = 0;
        field_stamp = 0;
        is_complete = false;
        last_build_congestion_sum = 0.0f;
        has_dir_grid = false;
    }

    void NavMeshFlowField::Clear()
    {
        goal_triangle = -1;
        goal_position = Float2(0.0f, 0.0f);
        goal_is_clamped = false;
        nav_mesh_build_version = -1;
        last_used_step = 0;
        last_rebuilt_step = -1;
        next_allowed_refresh_step = 0;
        active_agents_count = 0;
        field_stamp = 0;
        is_complete = false;
        last_build_congestion_sum = 0.0f;
        has_dir_grid = false;
        int stamps_count = triangle_stamp.size();
        for (int i = 0; i < stamps_count; i++)
        {
            triangle_stamp[i] = 0;
        }
    }

    bool NavMeshFlowField::IsTriangleCovered(int tri) const
    {
        int stamps_count = triangle_stamp.size();
        return tri >= 0 && tri < stamps_count && field_stamp > 0 && triangle_stamp[tri] == field_stamp;
    }
}
