#ifndef RTS_HIERARCHICAL_GROUP_NODE_HPP
#define RTS_HIERARCHICAL_GROUP_NODE_HPP

#include "rts/math/float2.hpp"
#include <vector>

using namespace std;

namespace rts
{
    struct HierarchicalGroupNode
    {
        int level;
        int persistent_id;
        int parent_node_index;
        int child_start;
        int child_count;
        int agent_start;
        int agent_count;

        Float2 centroid;
        float effective_radius;
        float bounding_radius;
        Float2 average_velocity;
        Float2 desired_heading;
        Float2 destination;
        Float2 resolved_destination;
        bool destination_snapped;
        int walkable_region_id;

        bool is_active_steering_group;
        bool has_valid_path;
        bool path_failed;
        vector<Float2> static_waypoints;
        int current_static_waypoint;
        vector<Float2> active_waypoints;
        int current_active_waypoint;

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
        Float2 yield_right_dir;
        float yield_pull_offset;
        int last_path_build_step;
        int inherited_from_persistent_id;
        int centroid_triangle;
        int active_wp_triangle;
        int active_next_wp_triangle;
        Float2 last_string_pull_detour;
        int last_string_pull_wp_start;
        bool last_string_pull_had_detour;
    };
}

#endif
