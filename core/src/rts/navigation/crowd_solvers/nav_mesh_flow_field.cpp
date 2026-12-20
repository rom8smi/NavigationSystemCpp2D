#include "nav_mesh_flow_field.hpp"

namespace rts
{
    NavMeshFlowField::NavMeshFlowField()
    {
        goal_triangle = -1;
        goal_position = Float2(0.0f, 0.0f);
        is_built_for_current_nav_mesh = false;
        last_used_step = 0;
        last_rebuilt_step = -1;
        next_allowed_refresh_step = 0;
        active_agents_count = 0;
        field_stamp = 0;
        is_complete = false;
        last_build_congestion_sum = 0.0f;
    }

    void NavMeshFlowField::Clear()
    {
        goal_triangle = -1;
        goal_position = Float2(0.0f, 0.0f);
        is_built_for_current_nav_mesh = false;
        last_used_step = 0;
        last_rebuilt_step = -1;
        next_allowed_refresh_step = 0;
        active_agents_count = 0;
        field_stamp = 0;
        is_complete = false;
        last_build_congestion_sum = 0.0f;
        int stamps_count = triangle_stamp.size();
        for (int i = 0; i < stamps_count; i++)
        {
            triangle_stamp[i] = 0;
        }
    }

    void NavMeshFlowField::ShiftOrigin(Float2 delta)
    {
        goal_position += delta;
        int portals_count = triangle_portal_point.size();
        for (int i = 0; i < portals_count; i++)
        {
            triangle_portal_point[i] += delta;
        }
    }

    bool NavMeshFlowField::IsTriangleCovered(int tri) const
    {
        int stamps_count = triangle_stamp.size();
        return tri >= 0 && tri < stamps_count && field_stamp > 0 && triangle_stamp[tri] == field_stamp;
    }
}
