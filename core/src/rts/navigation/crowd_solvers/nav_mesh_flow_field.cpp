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
        active_agents_count = 0;
    }

    void NavMeshFlowField::Clear()
    {
        goal_triangle = -1;
        goal_position = Float2(0.0f, 0.0f);
        goal_is_clamped = false;
        nav_mesh_build_version = -1;
        last_used_step = 0;
        last_rebuilt_step = -1;
        active_agents_count = 0;
    }
}
