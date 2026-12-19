#ifndef RTS_HIERARCHICAL_GROUP_PERSISTENCE_HPP
#define RTS_HIERARCHICAL_GROUP_PERSISTENCE_HPP

#include "rts/math/float2.hpp"
#include <vector>

using namespace std;

namespace rts
{
    struct HierarchicalGroupPersistence
    {
        int persistent_id;
        Float2 centroid;
        float effective_radius;
        Float2 desired_heading;
        Float2 destination;
        Float2 resolved_destination;
        bool destination_snapped;
        int agent_count;
        int detour_side;
        int detour_lock_steps;
        bool has_locked_detour;
        Float2 locked_detour_point;
        Float2 active_detour_point;
        float detour_blend;
        int detour_replan_cooldown;
        bool is_yielding;
        int yield_steps;
        int yield_cooldown_steps;
        Float2 yield_hold_target;
        bool has_valid_path;
        vector<Float2> static_waypoints;
        int current_static_waypoint;
        bool matched;
    };
}

#endif
