#include "hierarchical_group_crowd_solver.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/spatial_particle_utils.hpp"
#include "rts/math/vector_utils.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    HierarchicalGroupCrowdSolver::HierarchicalGroupCrowdSolver()
    {
        branching_factor = 8;
        max_hierarchy_levels = 6;
        min_group_size = 4;
        rebuild_interval_steps = 30;
        max_group_repaths_per_step = 24;
        detour_lock_duration_steps = 120;
        max_yield_steps = 150;

        current_step = 0;
        last_rebuild_step = -1000;
        next_persistent_id = 1;
        has_synced_nav_mesh = false;
        agents_reindexed = false;
        last_agents_count = 0;
        last_moving_agents_count = 0;
        active_groups_count = 0;
        ungrouped_sync_full_needed = true;
    }

    void HierarchicalGroupCrowdSolver::Reset()
    {
        current_step = 0;
        last_rebuild_step = -1000;
        next_persistent_id = 1;
        has_synced_nav_mesh = false;
        agents_reindexed = false;
        last_agents_count = 0;
        last_moving_agents_count = 0;
        active_groups_count = 0;

        nodes.clear();
        level_starts.clear();
        level_counts.clear();
        active_group_indices.clear();
        sorted_agent_indices.clear();
        agent_to_active_group.clear();
        child_node_indices.clear();
        previous_groups.clear();
        temp_positions.clear();
        temp_headings.clear();
        temp_destinations.clear();
        temp_indices.clear();
        temp_next_sorted_agents.clear();
        temp_stack.clear();
        temp_remaining_lengths.clear();
        temp_moving_indices.clear();
        temp_base_clusters.clear();
        temp_parent_clusters.clear();
        temp_rebase_stack.clear();
        temp_matched_prev.clear();
        temp_best_prev.clear();
        temp_best_dist.clear();
        temp_tail_waypoints.clear();
        temp_opp_min.clear();
        temp_opp_max.clear();
        temp_block_min.clear();
        temp_block_max.clear();
        temp_group_planned_vel.clear();
        temp_group_planned_dir.clear();
        temp_group_planned_speed.clear();
        ungrouped_moving_indices.clear();
        ungrouped_sync_full_needed = true;
        agent_cached_steer_target.clear();
        agent_cached_steer_group.clear();
        agent_cached_steer_wp.clear();
        agent_cached_steer_step.clear();
        agent_cached_los_blocked_count.clear();
        agent_cached_steer_mode.clear();
        agent_individual_until_step.clear();
    }

    bool HierarchicalGroupCrowdSolver::IsMonotonicCompactionMask(const vector<int> &new_indices)
    {
        int count = new_indices.size();
        int expected_next = 0;
        for (int i = 0; i < count; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                if (mapped != expected_next)
                {
                    return false;
                }
                expected_next++;
            }
        }
        return true;
    }

    void HierarchicalGroupCrowdSolver::OnAgentsRemoved()
    {
        if (active_group_indices.size() > 0)
        {
            SnapshotPreviousActiveGroups();
        }
        agents_reindexed = true;
        ungrouped_sync_full_needed = true;
        active_groups_count = 0;
        nodes.clear();
        active_group_indices.clear();
        sorted_agent_indices.clear();
        agent_to_active_group.clear();
        ungrouped_moving_indices.clear();
        agent_cached_steer_target.clear();
        agent_cached_steer_group.clear();
        agent_cached_steer_wp.clear();
        agent_cached_steer_step.clear();
        agent_cached_los_blocked_count.clear();
        agent_cached_steer_mode.clear();
        agent_individual_until_step.clear();
    }

    void HierarchicalGroupCrowdSolver::OnAgentsRemoved(const vector<int> &new_indices)
    {
        if (!IsMonotonicCompactionMask(new_indices))
        {
            OnAgentsRemoved();
            return;
        }

        int old_count = new_indices.size();

        int sorted_count = sorted_agent_indices.size();
        for (int i = 0; i < sorted_count; i++)
        {
            int old_a = sorted_agent_indices[i];
            if (old_a >= 0 && old_a < old_count)
            {
                sorted_agent_indices[i] = new_indices[old_a];
            }
            else
            {
                sorted_agent_indices[i] = -1;
            }
        }

        int ungrouped_count = ungrouped_moving_indices.size();
        int ungrouped_write = 0;
        for (int i = 0; i < ungrouped_count; i++)
        {
            int old_a = ungrouped_moving_indices[i];
            if (old_a >= 0 && old_a < old_count)
            {
                int mapped_a = new_indices[old_a];
                if (mapped_a >= 0)
                {
                    ungrouped_moving_indices[ungrouped_write] = mapped_a;
                    ungrouped_write++;
                }
            }
        }
        ungrouped_moving_indices.resize(ungrouped_write);

        int map_size = agent_to_active_group.size();
        int map_limit = map_size < old_count ? map_size : old_count;
        int map_new_size = 0;
        for (int i = 0; i < map_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                agent_to_active_group[mapped] = agent_to_active_group[i];
                map_new_size = mapped + 1;
            }
        }
        agent_to_active_group.resize(map_new_size);

        int target_size = agent_cached_steer_target.size();
        int target_limit = target_size < old_count ? target_size : old_count;
        int target_new_size = 0;
        for (int i = 0; i < target_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                agent_cached_steer_target[mapped] = agent_cached_steer_target[i];
                target_new_size = mapped + 1;
            }
        }
        agent_cached_steer_target.resize(target_new_size);

        int group_size = agent_cached_steer_group.size();
        int group_limit = group_size < old_count ? group_size : old_count;
        int group_new_size = 0;
        for (int i = 0; i < group_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                agent_cached_steer_group[mapped] = agent_cached_steer_group[i];
                group_new_size = mapped + 1;
            }
        }
        agent_cached_steer_group.resize(group_new_size);

        int wp_size = agent_cached_steer_wp.size();
        int wp_limit = wp_size < old_count ? wp_size : old_count;
        int wp_new_size = 0;
        for (int i = 0; i < wp_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                agent_cached_steer_wp[mapped] = agent_cached_steer_wp[i];
                wp_new_size = mapped + 1;
            }
        }
        agent_cached_steer_wp.resize(wp_new_size);

        int step_size = agent_cached_steer_step.size();
        int step_limit = step_size < old_count ? step_size : old_count;
        int step_new_size = 0;
        for (int i = 0; i < step_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                agent_cached_steer_step[mapped] = agent_cached_steer_step[i];
                step_new_size = mapped + 1;
            }
        }
        agent_cached_steer_step.resize(step_new_size);

        int los_size = agent_cached_los_blocked_count.size();
        int los_limit = los_size < old_count ? los_size : old_count;
        int los_new_size = 0;
        for (int i = 0; i < los_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                agent_cached_los_blocked_count[mapped] = agent_cached_los_blocked_count[i];
                los_new_size = mapped + 1;
            }
        }
        agent_cached_los_blocked_count.resize(los_new_size);

        int mode_size = agent_cached_steer_mode.size();
        int mode_limit = mode_size < old_count ? mode_size : old_count;
        int mode_new_size = 0;
        for (int i = 0; i < mode_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                agent_cached_steer_mode[mapped] = agent_cached_steer_mode[i];
                mode_new_size = mapped + 1;
            }
        }
        agent_cached_steer_mode.resize(mode_new_size);

        int ind_size = agent_individual_until_step.size();
        int ind_limit = ind_size < old_count ? ind_size : old_count;
        int ind_new_size = 0;
        for (int i = 0; i < ind_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                agent_individual_until_step[mapped] = agent_individual_until_step[i];
                ind_new_size = mapped + 1;
            }
        }
        agent_individual_until_step.resize(ind_new_size);

        last_agents_count = (int)agent_to_active_group.size();
    }

    bool HierarchicalGroupCrowdSolver::IsGroupSteeredAgent(int agent_index) const
    {
        if (agent_index < 0 || agent_index >= (int)agent_to_active_group.size())
        {
            return false;
        }
        int group_node = agent_to_active_group[agent_index];
        if (group_node < 0 || group_node >= (int)nodes.size())
        {
            return false;
        }
        return nodes[group_node].is_active_steering_group &&
               (nodes[group_node].has_valid_path || !nodes[group_node].path_failed);
    }

    int HierarchicalGroupCrowdSolver::GetActiveGroupsCount() const
    {
        return active_groups_count;
    }

    Float2 HierarchicalGroupCrowdSolver::SafeNormalize(const Float2 &v)
    {
        float len_sqr = v.length_squared();
        if (len_sqr <= 1e-8f)
        {
            return Float2(0.0f, 0.0f);
        }
        return v * (1.0f / MathUtils::sqrt(len_sqr));
    }

    Float2 HierarchicalGroupCrowdSolver::GetPlannedGroupVelocity(const HierarchicalGroupNode &node)
    {
        float cur_speed_sqr = node.average_velocity.length_squared();
        float speed = (cur_speed_sqr >= 1.0f) ? MathUtils::sqrt(cur_speed_sqr) : 5.0f;

        Float2 plan_dir = node.desired_heading;
        if (node.has_locked_detour)
        {
            Float2 to_detour = SafeNormalize(node.locked_detour_point - node.centroid);
            if (to_detour.length_squared() > 0.25f)
            {
                plan_dir = to_detour;
            }
        }
        else if (node.has_valid_path &&
                 node.current_static_waypoint >= 0 &&
                 node.current_static_waypoint < (int)node.static_waypoints.size())
        {
            Float2 to_wp = SafeNormalize(node.static_waypoints[node.current_static_waypoint] - node.centroid);
            if (to_wp.length_squared() > 0.25f)
            {
                plan_dir = to_wp;
            }
        }

        if (cur_speed_sqr >= 1.0f)
        {
            Float2 cur_dir = node.average_velocity * (1.0f / speed);
            if (node.has_locked_detour)
            {
                return SafeNormalize(cur_dir * 0.25f + plan_dir * 0.75f) * speed;
            }
            return SafeNormalize(cur_dir * 0.5f + plan_dir * 0.5f) * speed;
        }
        return plan_dir * speed;
    }

    Float2 HierarchicalGroupCrowdSolver::ProjectPointOnSegmentClamped(
        const Float2 &origin,
        const Float2 &end,
        const Float2 &point,
        float min_t,
        float max_t)
    {
        Float2 seg = end - origin;
        float seg_len_sqr = seg.length_squared();
        if (seg_len_sqr <= 1e-6f)
        {
            return origin;
        }
        float t = MathUtils::clamp((point - origin).dot(seg) / seg_len_sqr, min_t, max_t);
        return origin + seg * t;
    }

    Float2 HierarchicalGroupCrowdSolver::SmoothPathDirection(
        const Float2 &prev_dir,
        const Float2 &desired_dir,
        int wall_contact_steps)
    {
        if (wall_contact_steps == 0 &&
            desired_dir.length_squared() > 0.5f &&
            prev_dir.length_squared() > 0.5f)
        {
            float align_dot = desired_dir.x * prev_dir.x + desired_dir.y * prev_dir.y;
            if (align_dot > -0.25f)
            {
                return SafeNormalize(prev_dir * 0.78f + desired_dir * 0.22f);
            }
        }
        return desired_dir;
    }

    bool HierarchicalGroupCrowdSolver::CanReachTargetCleanly(
        const Float2 &origin,
        const Float2 &target,
        NavMesh &nav_mesh)
    {
        return CanReachTargetCleanly(origin, target, -1, -1, nav_mesh);
    }

    bool HierarchicalGroupCrowdSolver::CanReachTargetCleanly(
        const Float2 &origin,
        const Float2 &target,
        int start_triangle_hint,
        int target_triangle_hint,
        NavMesh &nav_mesh)
    {
        Float2 to_target = target - origin;
        float len_sqr = to_target.length_squared();
        Float2 pulled = target;
        if (len_sqr > 0.01f)
        {
            float len = MathUtils::sqrt(len_sqr);
            float pull_dist = MathUtils::min(0.05f, len * 0.25f);
            pulled = target - to_target * (pull_dist / len);
        }
        return nav_mesh.CanPointsBeReachedInStraightLine(origin, pulled, start_triangle_hint, target_triangle_hint);
    }

    int HierarchicalGroupCrowdSolver::FindWalkableTriangleWithHint(
        const Float2 &point,
        int hint_triangle,
        NavMesh &nav_mesh)
    {
        int walk_count = nav_mesh.trianglesWalkability.size();
        if (hint_triangle >= 0 && hint_triangle < walk_count && nav_mesh.trianglesWalkability[hint_triangle] == -1)
        {
            int tri_base = 3 * hint_triangle;
            Float2 p0 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[tri_base]];
            Float2 p1 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[tri_base + 1]];
            Float2 p2 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[tri_base + 2]];
            Float2 point_copy = point;
            if (VectorUtils::PointInTriangle(point_copy, p0, p1, p2))
            {
                return hint_triangle;
            }
        }
        return nav_mesh.FindWalkableTriangleForPoint(point);
    }

    Float2 HierarchicalGroupCrowdSolver::SnapPointToWalkableAgentPosition(
        const Float2 &point,
        const vector<Agent> &agents,
        const vector<Float2> &agent_positions,
        const vector<int> &sorted_indices,
        int start,
        int count,
        int hint_triangle,
        NavMesh &nav_mesh,
        int &out_triangle)
    {
        int direct_tri = FindWalkableTriangleWithHint(point, hint_triangle, nav_mesh);
        if (direct_tri != -1)
        {
            out_triangle = direct_tri;
            return point;
        }

        int agents_count = agents.size();
        int positions_count = agent_positions.size();
        int indices_count = sorted_indices.size();
        int walk_count = nav_mesh.trianglesWalkability.size();
        int end = start + count;
        float best_dist_sqr = MathUtils::FLOAT_MAX_VALUE;
        Float2 best_point = point;
        int best_tri = -1;
        bool found = false;

        for (int k = start; k < end; k++)
        {
            if (k >= 0 && k < indices_count)
            {
                int a = sorted_indices[k];
                if (a >= 0 && a < positions_count && a < agents_count)
                {
                    Float2 cand = agent_positions[a];
                    float dist_sqr = (cand - point).length_squared();
                    if (dist_sqr < best_dist_sqr)
                    {
                        int a_tri = agents[a].current_triangle;
                        if (a_tri >= 0 && a_tri < walk_count && nav_mesh.trianglesWalkability[a_tri] == -1)
                        {
                            best_dist_sqr = dist_sqr;
                            best_point = cand;
                            best_tri = a_tri;
                            found = true;
                        }
                        else
                        {
                            int found_tri = nav_mesh.FindWalkableTriangleForPoint(cand);
                            if (found_tri != -1)
                            {
                                best_dist_sqr = dist_sqr;
                                best_point = cand;
                                best_tri = found_tri;
                                found = true;
                            }
                        }
                    }
                }
            }
        }

        if (found)
        {
            out_triangle = best_tri;
            return best_point;
        }
        Float2 moved = nav_mesh.TryMoveToWalkableArea(point).position;
        out_triangle = nav_mesh.FindWalkableTriangleForPoint(moved);
        return moved;
    }

    Float2 HierarchicalGroupCrowdSolver::SnapPointToWalkableAgentDestination(
        const Float2 &point,
        const vector<Agent> &agents,
        const vector<int> &sorted_indices,
        int start,
        int count,
        NavMesh &nav_mesh,
        bool &out_snapped)
    {
        if (nav_mesh.FindWalkableTriangleForPoint(point) != -1)
        {
            out_snapped = false;
            return point;
        }

        out_snapped = true;
        int agents_count = agents.size();
        int indices_count = sorted_indices.size();
        int end = start + count;
        float best_dist_sqr = MathUtils::FLOAT_MAX_VALUE;
        Float2 best_point = point;
        bool found = false;
        int probes_used = 0;

        for (int k = start; k < end; k++)
        {
            if (probes_used >= 4)
            {
                break;
            }
            if (k >= 0 && k < indices_count)
            {
                int a = sorted_indices[k];
                if (a >= 0 && a < agents_count)
                {
                    Float2 cand = agents[a].destination;
                    float dist_sqr = (cand - point).length_squared();
                    if (dist_sqr > 0.25f && dist_sqr < best_dist_sqr)
                    {
                        probes_used++;
                        if (nav_mesh.FindWalkableTriangleForPoint(cand) != -1)
                        {
                            best_dist_sqr = dist_sqr;
                            best_point = cand;
                            found = true;
                        }
                    }
                }
            }
        }

        if (found)
        {
            return best_point;
        }
        return nav_mesh.TryMoveToWalkableArea(point).position;
    }

    int HierarchicalGroupCrowdSolver::GetWalkableRegionForPoint(const Float2 &point, NavMesh &nav_mesh)
    {
        int tri = nav_mesh.FindWalkableTriangleForPoint(point);
        if (tri < 0)
        {
            return -1;
        }
        int regions_count = nav_mesh.triangle_walkable_region_ids.size();
        if (tri < regions_count)
        {
            return nav_mesh.triangle_walkable_region_ids[tri];
        }
        return -1;
    }

    int HierarchicalGroupCrowdSolver::GetWalkableRegionForAgent(const Agent &agent, const Float2 &point, NavMesh &nav_mesh)
    {
        int tri = agent.current_triangle;
        int walk_count = nav_mesh.trianglesWalkability.size();
        int regions_count = nav_mesh.triangle_walkable_region_ids.size();
        if (tri >= 0 && tri < walk_count && nav_mesh.trianglesWalkability[tri] == -1 && tri < regions_count)
        {
            return nav_mesh.triangle_walkable_region_ids[tri];
        }
        return GetWalkableRegionForPoint(point, nav_mesh);
    }

    float HierarchicalGroupCrowdSolver::ComputeEffectiveRadius(
        int agent_count,
        float bounding_radius,
        float agent_radius)
    {
        float density_radius = MathUtils::sqrt((float)MathUtils::max(1, agent_count)) * agent_radius * 1.35f;
        float min_radius = agent_radius * 1.5f;
        float max_radius = bounding_radius + agent_radius;
        return MathUtils::min(max_radius, MathUtils::max(min_radius, density_radius));
    }

    float HierarchicalGroupCrowdSolver::ComputeRemainingPathLength(
        const Float2 &origin,
        const vector<Float2> &waypoints,
        int start_index)
    {
        int count = waypoints.size();
        if (count == 0 || start_index < 0 || start_index >= count)
        {
            return 0.0f;
        }
        float total = (waypoints[start_index] - origin).length();
        for (int i = start_index; i < count - 1; i++)
        {
            total += (waypoints[i + 1] - waypoints[i]).length();
        }
        return total;
    }

    float HierarchicalGroupCrowdSolver::ProbeCorridorClearance(
        const Float2 &origin,
        const Float2 &direction,
        float max_distance,
        NavMesh &nav_mesh)
    {
        Float2 dir = SafeNormalize(direction);
        if (dir.x == 0.0f && dir.y == 0.0f)
        {
            return 0.0f;
        }

        const int steps = 6;
        float last_clear = 0.0f;
        for (int s = 1; s <= steps; s++)
        {
            float dist = max_distance * ((float)s / (float)steps);
            Float2 sample = origin + dir * dist;
            if (nav_mesh.FindWalkableTriangleForPoint(sample) != -1 &&
                CanReachTargetCleanly(origin, sample, nav_mesh))
            {
                last_clear = dist;
            }
            else
            {
                break;
            }
        }
        return last_clear;
    }

    void HierarchicalGroupCrowdSolver::StringPullWaypoints(
        const Float2 &origin,
        vector<Float2> &waypoints,
        NavMesh &nav_mesh)
    {
        int count = waypoints.size();
        if (count <= 1)
        {
            return;
        }

        vector<Float2> pulled;
        pulled.reserve(count);
        Float2 anchor = origin;
        int cur_idx = 0;
        int safety_iters = 0;
        int max_iters = count * 2 + 8;

        while (cur_idx < count && safety_iters < max_iters)
        {
            safety_iters++;
            int furthest = cur_idx;
            for (int j = count - 1; j > cur_idx; j--)
            {
                if (CanReachTargetCleanly(anchor, waypoints[j], nav_mesh))
                {
                    furthest = j;
                    break;
                }
            }
            pulled.push_back(waypoints[furthest]);
            anchor = waypoints[furthest];
            cur_idx = furthest + 1;
        }

        if (safety_iters >= max_iters)
        {
            Debug::log("HierarchicalGroupCrowdSolver::StringPullWaypoints exceeded max iterations.");
        }

        waypoints = pulled;
    }

    bool HierarchicalGroupCrowdSolver::ValidateDetourWaypoint(
        const Float2 &origin,
        const Float2 &candidate,
        const Float2 &next_static_wp,
        NavMesh &nav_mesh)
    {
        return ValidateDetourWaypoint(origin, candidate, next_static_wp, false, next_static_wp, nav_mesh);
    }

    bool HierarchicalGroupCrowdSolver::ValidateDetourWaypoint(
        const Float2 &origin,
        const Float2 &candidate,
        const Float2 &next_static_wp,
        bool has_after_wp,
        const Float2 &after_static_wp,
        NavMesh &nav_mesh)
    {
        if (!CanReachTargetCleanly(origin, candidate, nav_mesh))
        {
            return false;
        }
        if (CanReachTargetCleanly(candidate, next_static_wp, nav_mesh))
        {
            return true;
        }
        if (has_after_wp && CanReachTargetCleanly(candidate, after_static_wp, nav_mesh))
        {
            return true;
        }
        return false;
    }

    bool HierarchicalGroupCrowdSolver::TryFindDetourCandidate(
        const Float2 &origin,
        const Float2 &encounter_center,
        const Float2 &side_dir,
        float full_offset,
        const Float2 &next_static_wp,
        bool has_after_wp,
        const Float2 &after_static_wp,
        NavMesh &nav_mesh,
        Float2 &out_candidate)
    {
        if (full_offset < 2.0f)
        {
            return false;
        }

        Float2 full_cand = encounter_center + side_dir * full_offset;
        if (ValidateDetourWaypoint(origin, full_cand, next_static_wp, has_after_wp, after_static_wp, nav_mesh))
        {
            out_candidate = full_cand;
            return true;
        }

        float seed_fractions[3] = {0.68f, 0.40f, 0.18f};
        float hi = full_offset;
        float lo = 0.0f;
        bool found_valid = false;

        for (int f = 0; f < 3; f++)
        {
            float dist = MathUtils::max(2.0f, full_offset * seed_fractions[f]);
            Float2 cand = encounter_center + side_dir * dist;
            if (ValidateDetourWaypoint(origin, cand, next_static_wp, has_after_wp, after_static_wp, nav_mesh))
            {
                lo = dist;
                found_valid = true;
                break;
            }
            hi = dist;
        }

        if (!found_valid)
        {
            Float2 min_cand = encounter_center + side_dir * 2.0f;
            if (ValidateDetourWaypoint(origin, min_cand, next_static_wp, has_after_wp, after_static_wp, nav_mesh))
            {
                lo = 2.0f;
                found_valid = true;
            }
        }

        if (!found_valid)
        {
            return false;
        }

        for (int iter = 0; iter < 6; iter++)
        {
            float mid = (lo + hi) * 0.5f;
            Float2 mid_cand = encounter_center + side_dir * mid;
            if (ValidateDetourWaypoint(origin, mid_cand, next_static_wp, has_after_wp, after_static_wp, nav_mesh))
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }

        float safe_dist = MathUtils::max(2.0f, lo - 1.0f);
        Float2 safe_cand = encounter_center + side_dir * safe_dist;
        if (ValidateDetourWaypoint(origin, safe_cand, next_static_wp, has_after_wp, after_static_wp, nav_mesh))
        {
            out_candidate = safe_cand;
            return true;
        }

        out_candidate = encounter_center + side_dir * lo;
        return true;
    }

    void HierarchicalGroupCrowdSolver::SnapshotPreviousActiveGroups()
    {
        previous_groups.clear();
        int active_count = active_group_indices.size();
        previous_groups.reserve(active_count);
        for (int i = 0; i < active_count; i++)
        {
            int node_idx = active_group_indices[i];
            if (node_idx >= 0 && node_idx < (int)nodes.size())
            {
                HierarchicalGroupPersistence entry;
                entry.persistent_id = nodes[node_idx].persistent_id;
                entry.centroid = nodes[node_idx].centroid;
                entry.effective_radius = nodes[node_idx].effective_radius;
                entry.desired_heading = nodes[node_idx].desired_heading;
                entry.destination = nodes[node_idx].destination;
                entry.resolved_destination = nodes[node_idx].resolved_destination;
                entry.destination_snapped = nodes[node_idx].destination_snapped;
                entry.agent_count = nodes[node_idx].agent_count;
                entry.detour_side = nodes[node_idx].detour_side;
                entry.detour_lock_steps = nodes[node_idx].detour_lock_steps;
                entry.has_locked_detour = nodes[node_idx].has_locked_detour;
                entry.locked_detour_point = nodes[node_idx].locked_detour_point;
                entry.active_detour_point = nodes[node_idx].active_detour_point;
                entry.detour_blend = nodes[node_idx].detour_blend;
                entry.detour_replan_cooldown = nodes[node_idx].detour_replan_cooldown;
                entry.is_yielding = nodes[node_idx].is_yielding;
                entry.yield_steps = nodes[node_idx].yield_steps;
                entry.yield_cooldown_steps = nodes[node_idx].yield_cooldown_steps;
                entry.yield_hold_target = nodes[node_idx].yield_hold_target;
                entry.has_valid_path = nodes[node_idx].has_valid_path;
                entry.static_waypoints = nodes[node_idx].static_waypoints;
                entry.current_static_waypoint = nodes[node_idx].current_static_waypoint;
                entry.matched = false;
                previous_groups.push_back(entry);
            }
        }
    }

    void HierarchicalGroupCrowdSolver::RebuildHierarchy(
        vector<Agent> &agents,
        vector<Float2> &agent_positions,
        vector<AgentType> &agent_types,
        NavMesh &nav_mesh,
        bool nav_mesh_changed)
    {
        if (active_group_indices.size() > 0)
        {
            SnapshotPreviousActiveGroups();
        }

        nodes.clear();
        level_starts.clear();
        level_counts.clear();
        active_group_indices.clear();
        sorted_agent_indices.clear();
        child_node_indices.clear();
        active_groups_count = 0;

        int agents_count = agents.size();
        int agent_types_count = agent_types.size();
        int prev_cache_size = agent_cached_steer_group.size();
        agent_to_active_group.resize(agents_count);
        agent_cached_steer_target.resize(agents_count);
        agent_cached_steer_group.resize(agents_count);
        agent_cached_steer_wp.resize(agents_count);
        agent_cached_steer_step.resize(agents_count);
        agent_cached_los_blocked_count.resize(agents_count);
        agent_cached_steer_mode.resize(agents_count);
        agent_individual_until_step.resize(agents_count);
        for (int i = 0; i < agents_count; i++)
        {
            agent_to_active_group[i] = -1;
            agent_cached_los_blocked_count[i] = 0;
            if (nav_mesh_changed || i >= prev_cache_size)
            {
                agent_cached_steer_group[i] = -1;
                agent_cached_steer_wp[i] = -1;
                agent_cached_steer_step[i] = -1000;
                agent_cached_steer_mode[i] = 0;
                agent_individual_until_step[i] = 0;
            }
        }

        temp_positions.resize(agents_count);
        temp_headings.resize(agents_count);
        temp_destinations.resize(agents_count);
        temp_moving_indices.clear();
        temp_moving_indices.reserve(agents_count);

        float avg_agent_radius = 0.5f;
        float radius_sum = 0.0f;
        int dynamic_radius_count = 0;

        for (int i = 0; i < agents_count; i++)
        {
            int type_idx = agents[i].agentTypeIndex;
            bool is_static = (type_idx < 0 || type_idx >= agent_types_count || agent_types[type_idx].isStatic);
            bool is_moving =
                !is_static &&
                (agents[i].followingPath || agents[i].destinationUpdateNeeded);
            if (is_moving)
            {
                bool keep_individual =
                    (current_step < agent_individual_until_step[i] &&
                     agents[i].followingPath &&
                     agents[i].waypoints.size() > 0);
                if (!keep_individual)
                {
                    temp_positions[i] = agent_positions[i];
                    temp_destinations[i] = agents[i].destination;
                    float pv_len_sqr = agents[i].pathVelocity.length_squared();
                    if (pv_len_sqr >= 0.96f && pv_len_sqr <= 1.04f)
                    {
                        temp_headings[i] = agents[i].pathVelocity;
                    }
                    else if (pv_len_sqr > 0.25f)
                    {
                        temp_headings[i] = agents[i].pathVelocity * (1.0f / MathUtils::sqrt(pv_len_sqr));
                    }
                    else
                    {
                        temp_headings[i] = SafeNormalize(agents[i].destination - agent_positions[i]);
                    }
                    temp_moving_indices.push_back(i);
                    radius_sum += agent_types[type_idx].radius;
                    dynamic_radius_count++;
                }
            }
        }

        if (dynamic_radius_count > 0)
        {
            avg_agent_radius = radius_sum / (float)dynamic_radius_count;
        }

        int moving_count = temp_moving_indices.size();
        last_moving_agents_count = moving_count;
        if (moving_count == 0)
        {
            ungrouped_sync_full_needed = true;
            last_rebuild_step = current_step;
            return;
        }

        // Level 1: spatial + heading + destination + wall-aware clustering of individual agents
        sorted_agent_indices = temp_moving_indices;
        temp_base_clusters.clear();
        float base_radius = MathUtils::max(12.0f, avg_agent_radius * 22.0f);
        float max_dest_dist = MathUtils::max(14.0f, avg_agent_radius * 26.0f);
        int level1_max_size = MathUtils::clamp(moving_count / 64, branching_factor, 36);
        SpatialParticleUtils::build_spatial_clusters(
            temp_positions,
            temp_headings,
            temp_destinations,
            sorted_agent_indices,
            level1_max_size,
            base_radius,
            0.72f,
            max_dest_dist,
            temp_base_clusters);

        int level1_start = 0;
        int base_clusters_count = temp_base_clusters.size();
        for (int c = 0; c < base_clusters_count; c++)
        {
            int slice_start = temp_base_clusters[c].member_start;
            int slice_count = temp_base_clusters[c].member_count;
            int sub_start = slice_start;
            int processed = 0;
            int max_split_iters = slice_count * 2 + 4;
            int split_iters = 0;

            while (sub_start < slice_start + slice_count && split_iters < max_split_iters)
            {
                split_iters++;
                int slice_end = slice_start + slice_count;
                int seed_agent = sorted_agent_indices[sub_start];
                Float2 seed_pos = agent_positions[seed_agent];
                int seed_region = GetWalkableRegionForAgent(agents[seed_agent], seed_pos, nav_mesh);

                // Partition matching agents to the front of [sub_start, slice_end)
                int write_pos = sub_start + 1;
                for (int r = sub_start + 1; r < slice_end; r++)
                {
                    int cand_agent = sorted_agent_indices[r];
                    Float2 cand_pos = agent_positions[cand_agent];
                    int cand_region = GetWalkableRegionForAgent(agents[cand_agent], cand_pos, nav_mesh);
                    bool compatible = (cand_region == seed_region);
                    if (compatible && seed_region != -1)
                    {
                        int seed_tri = agents[seed_agent].current_triangle;
                        bool same_tri = (seed_tri >= 0 && agents[cand_agent].current_triangle == seed_tri);
                        if (!same_tri)
                        {
                            float dist_sqr = (cand_pos - seed_pos).length_squared();
                            if (dist_sqr > 9.0f)
                            {
                                compatible = CanReachTargetCleanly(
                                    seed_pos,
                                    cand_pos,
                                    seed_tri,
                                    agents[cand_agent].current_triangle,
                                    nav_mesh);
                            }
                        }
                    }
                    if (compatible)
                    {
                        int tmp = sorted_agent_indices[write_pos];
                        sorted_agent_indices[write_pos] = sorted_agent_indices[r];
                        sorted_agent_indices[r] = tmp;
                        write_pos++;
                    }
                }

                int group_count = write_pos - sub_start;
                Float2 sum_pos = Float2(0.0f, 0.0f);
                Float2 sum_vel = Float2(0.0f, 0.0f);
                Float2 sum_head = Float2(0.0f, 0.0f);
                Float2 sum_dest = Float2(0.0f, 0.0f);
                float group_radius_sum = 0.0f;

                for (int k = 0; k < group_count; k++)
                {
                    int a = sorted_agent_indices[sub_start + k];
                    sum_pos = sum_pos + agent_positions[a];
                    sum_vel = sum_vel + agents[a].finalVelocity;
                    sum_head = sum_head + temp_headings[a];
                    sum_dest = sum_dest + agents[a].destination;
                    int type_idx = agents[a].agentTypeIndex;
                    if (type_idx >= 0 && type_idx < agent_types_count)
                    {
                        group_radius_sum += agent_types[type_idx].radius;
                    }
                    else
                    {
                        group_radius_sum += avg_agent_radius;
                    }
                }

                float inv_count = 1.0f / (float)group_count;
                int snapped_centroid_tri = -1;
                Float2 centroid = SnapPointToWalkableAgentPosition(
                    sum_pos * inv_count,
                    agents,
                    agent_positions,
                    sorted_agent_indices,
                    sub_start,
                    group_count,
                    agents[seed_agent].current_triangle,
                    nav_mesh,
                    snapped_centroid_tri);
                Float2 avg_vel = sum_vel * inv_count;
                Float2 avg_head = SafeNormalize(sum_head);
                bool dest_snapped = false;
                Float2 avg_dest = SnapPointToWalkableAgentDestination(
                    sum_dest * inv_count,
                    agents,
                    sorted_agent_indices,
                    sub_start,
                    group_count,
                    nav_mesh,
                    dest_snapped);
                float group_agent_radius = group_radius_sum * inv_count;
                float max_dist_sqr = 0.0f;
                for (int k = 0; k < group_count; k++)
                {
                    int a = sorted_agent_indices[sub_start + k];
                    float d_sqr = (agent_positions[a] - centroid).length_squared();
                    if (d_sqr > max_dist_sqr)
                    {
                        max_dist_sqr = d_sqr;
                    }
                }
                float bounding_radius = MathUtils::sqrt(max_dist_sqr);

                HierarchicalGroupNode node;
                node.level = 1;
                node.persistent_id = -1;
                node.parent_node_index = -1;
                node.child_start = -1;
                node.child_count = 0;
                node.agent_start = sub_start;
                node.agent_count = group_count;
                node.centroid = centroid;
                node.bounding_radius = bounding_radius;
                node.effective_radius = ComputeEffectiveRadius(group_count, bounding_radius, group_agent_radius);
                node.average_velocity = avg_vel;
                node.desired_heading = avg_head;
                node.destination = avg_dest;
                node.resolved_destination = avg_dest;
                node.destination_snapped = dest_snapped;
                node.walkable_region_id = seed_region;
                node.is_active_steering_group = false;
                node.has_valid_path = false;
                node.path_failed = false;
                node.current_static_waypoint = 0;
                node.current_active_waypoint = 0;
                node.detour_side = 0;
                node.detour_lock_steps = 0;
                node.has_locked_detour = false;
                node.locked_detour_point = centroid;
                node.active_detour_point = centroid;
                node.detour_blend = 0.0f;
                node.detour_replan_cooldown = 0;
                node.is_yielding = false;
                node.yield_steps = 0;
                node.yield_cooldown_steps = 0;
                node.yield_hold_target = centroid;
                node.yield_right_dir = Float2(0.0f, 0.0f);
                node.yield_pull_offset = 0.0f;
                node.last_path_build_step = -1000;
                node.inherited_from_persistent_id = -1;
                node.centroid_triangle = snapped_centroid_tri;
                node.active_wp_triangle = -1;
                node.active_next_wp_triangle = -1;
                node.last_string_pull_detour = centroid;
                node.last_string_pull_wp_start = -1;
                node.last_string_pull_had_detour = false;
                nodes.push_back(node);

                sub_start = write_pos;
                processed += group_count;
            }
            if (split_iters >= max_split_iters)
            {
                Debug::log("HierarchicalGroupCrowdSolver::RebuildHierarchy exceeded max Level 1 split iterations.");
            }
        }

        int level1_count = (int)nodes.size() - level1_start;
        level_starts.push_back(level1_start);
        level_counts.push_back(level1_count);

        // Levels 2 .. max_hierarchy_levels: dynamic bottom-up merging with contiguous agent slices
        int prev_level_start = level1_start;
        int prev_level_count = level1_count;
        int parent_branching_factor = 4;
        float level_radius = base_radius * 1.85f;

        for (int lvl = 2; lvl <= max_hierarchy_levels; lvl++)
        {
            if (prev_level_count <= 16)
            {
                break;
            }

            temp_positions.resize(prev_level_count);
            temp_headings.resize(prev_level_count);
            temp_destinations.resize(prev_level_count);
            temp_indices.resize(prev_level_count);
            for (int k = 0; k < prev_level_count; k++)
            {
                int n_idx = prev_level_start + k;
                temp_positions[k] = nodes[n_idx].centroid;
                temp_headings[k] = nodes[n_idx].desired_heading;
                temp_destinations[k] = nodes[n_idx].destination;
                temp_indices[k] = k;
            }

            temp_parent_clusters.clear();
            SpatialParticleUtils::build_spatial_clusters(
                temp_positions,
                temp_headings,
                temp_destinations,
                temp_indices,
                parent_branching_factor,
                level_radius,
                0.78f,
                max_dest_dist * 1.4f,
                temp_parent_clusters);

            int cur_level_start = nodes.size();
            temp_next_sorted_agents.clear();
            temp_next_sorted_agents.reserve(moving_count);
            int merged_nodes_with_children = 0;

            int parent_clusters_count = temp_parent_clusters.size();
            for (int pc = 0; pc < parent_clusters_count; pc++)
            {
                int p_start = temp_parent_clusters[pc].member_start;
                int p_count = temp_parent_clusters[pc].member_count;
                int p_end = p_start + p_count;
                int sub_start = p_start;
                int max_split_iters = p_count * 2 + 4;
                int split_iters = 0;

                while (sub_start < p_end && split_iters < max_split_iters)
                {
                    split_iters++;
                    int seed_local = temp_indices[sub_start];
                    int seed_node = prev_level_start + seed_local;
                    int seed_region = nodes[seed_node].walkable_region_id;
                    Float2 seed_centroid = nodes[seed_node].centroid;

                    int write_pos = sub_start + 1;
                    for (int r = sub_start + 1; r < p_end; r++)
                    {
                        int cand_local = temp_indices[r];
                        int cand_node = prev_level_start + cand_local;
                        bool compatible = (nodes[cand_node].walkable_region_id == seed_region);
                        if (compatible && seed_region != -1)
                        {
                            compatible = CanReachTargetCleanly(
                                seed_centroid,
                                nodes[cand_node].centroid,
                                nodes[seed_node].centroid_triangle,
                                nodes[cand_node].centroid_triangle,
                                nav_mesh);
                        }
                        if (compatible)
                        {
                            int tmp = temp_indices[write_pos];
                            temp_indices[write_pos] = temp_indices[r];
                            temp_indices[r] = tmp;
                            write_pos++;
                        }
                    }

                    int group_children_count = write_pos - sub_start;
                    int new_node_idx = nodes.size();
                    int new_child_start = child_node_indices.size();
                    int new_agent_start = temp_next_sorted_agents.size();
                    int total_agents = 0;
                    Float2 sum_pos = Float2(0.0f, 0.0f);
                    Float2 sum_vel = Float2(0.0f, 0.0f);
                    Float2 sum_head = Float2(0.0f, 0.0f);
                    Float2 sum_dest = Float2(0.0f, 0.0f);

                    for (int k = 0; k < group_children_count; k++)
                    {
                        int child_idx = prev_level_start + temp_indices[sub_start + k];
                        child_node_indices.push_back(child_idx);
                        nodes[child_idx].parent_node_index = new_node_idx;

                        int ca_start = nodes[child_idx].agent_start;
                        int ca_count = nodes[child_idx].agent_count;
                        for (int m = 0; m < ca_count; m++)
                        {
                            temp_next_sorted_agents.push_back(sorted_agent_indices[ca_start + m]);
                        }
                        total_agents += ca_count;
                        float weight = (float)ca_count;
                        sum_pos = sum_pos + nodes[child_idx].centroid * weight;
                        sum_vel = sum_vel + nodes[child_idx].average_velocity * weight;
                        sum_head = sum_head + nodes[child_idx].desired_heading * weight;
                        sum_dest = sum_dest + nodes[child_idx].destination * weight;
                    }

                    float inv_total = total_agents > 0 ? (1.0f / (float)total_agents) : 0.0f;
                    int snapped_parent_tri = -1;
                    Float2 centroid = SnapPointToWalkableAgentPosition(
                        sum_pos * inv_total,
                        agents,
                        agent_positions,
                        temp_next_sorted_agents,
                        new_agent_start,
                        total_agents,
                        nodes[seed_node].centroid_triangle,
                        nav_mesh,
                        snapped_parent_tri);
                    Float2 avg_vel = sum_vel * inv_total;
                    Float2 avg_head = SafeNormalize(sum_head);
                    bool parent_dest_snapped = false;
                    Float2 avg_dest = SnapPointToWalkableAgentDestination(
                        sum_dest * inv_total,
                        agents,
                        temp_next_sorted_agents,
                        new_agent_start,
                        total_agents,
                        nav_mesh,
                        parent_dest_snapped);
                    float max_dist_sqr = 0.0f;
                    for (int k = 0; k < group_children_count; k++)
                    {
                        int child_idx = child_node_indices[new_child_start + k];
                        float child_reach = (nodes[child_idx].centroid - centroid).length() + nodes[child_idx].bounding_radius;
                        float reach_sqr = child_reach * child_reach;
                        if (reach_sqr > max_dist_sqr)
                        {
                            max_dist_sqr = reach_sqr;
                        }
                    }
                    float bounding_radius = MathUtils::sqrt(max_dist_sqr);

                    HierarchicalGroupNode parent_node;
                    parent_node.level = lvl;
                    parent_node.persistent_id = -1;
                    parent_node.parent_node_index = -1;
                    parent_node.child_start = new_child_start;
                    parent_node.child_count = group_children_count;
                    parent_node.agent_start = new_agent_start;
                    parent_node.agent_count = total_agents;
                    parent_node.centroid = centroid;
                    parent_node.bounding_radius = bounding_radius;
                    parent_node.effective_radius = ComputeEffectiveRadius(total_agents, bounding_radius, avg_agent_radius);
                    parent_node.average_velocity = avg_vel;
                    parent_node.desired_heading = avg_head;
                    parent_node.destination = avg_dest;
                    parent_node.resolved_destination = avg_dest;
                    parent_node.destination_snapped = parent_dest_snapped;
                    parent_node.walkable_region_id = seed_region;
                    parent_node.is_active_steering_group = false;
                    parent_node.has_valid_path = false;
                    parent_node.path_failed = false;
                    parent_node.current_static_waypoint = 0;
                    parent_node.current_active_waypoint = 0;
                    parent_node.detour_side = 0;
                    parent_node.detour_lock_steps = 0;
                    parent_node.has_locked_detour = false;
                    parent_node.locked_detour_point = centroid;
                    parent_node.active_detour_point = centroid;
                    parent_node.detour_blend = 0.0f;
                    parent_node.detour_replan_cooldown = 0;
                    parent_node.is_yielding = false;
                    parent_node.yield_steps = 0;
                    parent_node.yield_cooldown_steps = 0;
                    parent_node.yield_hold_target = centroid;
                    parent_node.yield_right_dir = Float2(0.0f, 0.0f);
                    parent_node.yield_pull_offset = 0.0f;
                    parent_node.last_path_build_step = -1000;
                    parent_node.inherited_from_persistent_id = -1;
                    parent_node.centroid_triangle = snapped_parent_tri;
                    parent_node.active_wp_triangle = -1;
                    parent_node.active_next_wp_triangle = -1;
                    parent_node.last_string_pull_detour = centroid;
                    parent_node.last_string_pull_wp_start = -1;
                    parent_node.last_string_pull_had_detour = false;
                    nodes.push_back(parent_node);

                    if (group_children_count > 1)
                    {
                        merged_nodes_with_children++;
                    }
                    sub_start = write_pos;
                }
                if (split_iters >= max_split_iters)
                {
                    Debug::log("HierarchicalGroupCrowdSolver::RebuildHierarchy exceeded max parent split iterations.");
                }
            }

            int cur_level_count = (int)nodes.size() - cur_level_start;
            if (cur_level_count >= prev_level_count || merged_nodes_with_children == 0)
            {
                // Revert ineffective level so hierarchy stays compact
                nodes.resize(cur_level_start);
                break;
            }

            // Propagate contiguous agent_start offsets down child levels using a bounded stack
            int rebase_cursor = 0;
            for (int n = cur_level_start; n < (int)nodes.size(); n++)
            {
                int c_start = nodes[n].child_start;
                int c_count = nodes[n].child_count;
                for (int k = 0; k < c_count; k++)
                {
                    int child_idx = child_node_indices[c_start + k];
                    nodes[child_idx].agent_start = rebase_cursor;
                    rebase_cursor += nodes[child_idx].agent_count;
                }
            }
            int total_nodes_count = cur_level_start;
            temp_rebase_stack.clear();
            temp_rebase_stack.reserve(total_nodes_count);
            for (int k = 0; k < prev_level_count; k++)
            {
                temp_rebase_stack.push_back(prev_level_start + k);
            }
            int stack_iters = 0;
            int max_stack_iters = total_nodes_count * 2 + 64;
            while (temp_rebase_stack.size() > 0 && stack_iters < max_stack_iters)
            {
                stack_iters++;
                int parent_idx = temp_rebase_stack[temp_rebase_stack.size() - 1];
                temp_rebase_stack.pop_back();
                if (nodes[parent_idx].child_count > 0 && nodes[parent_idx].child_start >= 0)
                {
                    int cur_offset = nodes[parent_idx].agent_start;
                    int cs = nodes[parent_idx].child_start;
                    int cc = nodes[parent_idx].child_count;
                    for (int k = 0; k < cc; k++)
                    {
                        int ch = child_node_indices[cs + k];
                        nodes[ch].agent_start = cur_offset;
                        cur_offset += nodes[ch].agent_count;
                        if (nodes[ch].child_count > 0)
                        {
                            temp_rebase_stack.push_back(ch);
                        }
                    }
                }
            }

            sorted_agent_indices = temp_next_sorted_agents;
            level_starts.push_back(cur_level_start);
            level_counts.push_back(cur_level_count);

            prev_level_start = cur_level_start;
            prev_level_count = cur_level_count;
            level_radius *= 1.85f;
        }

        SelectActiveSteeringGroups(nav_mesh, nav_mesh_changed);
        MatchTemporalPersistence(nav_mesh, nav_mesh_changed);

        // Preserve static waypoints when a group shrinks below min_group_size to avoid individual A* spikes;
        // otherwise ensure ungrouped moving agents with empty waypoints request an individual A* path.
        bool can_inherit_prev_group = (!nav_mesh_changed && previous_groups.size() > 0);
        int prev_count = previous_groups.size();
        for (int m = 0; m < moving_count; m++)
        {
            int a = temp_moving_indices[m];
            if (agent_to_active_group[a] == -1 &&
                agents[a].followingPath &&
                !agents[a].destinationUpdateNeeded &&
                agents[a].waypoints.size() == 0)
            {
                bool inherited_waypoints = false;
                if (can_inherit_prev_group)
                {
                    int best_p = -1;
                    float best_d_sqr = MathUtils::FLOAT_MAX_VALUE;
                    Float2 a_pos = agent_positions[a];
                    Float2 a_dest = agents[a].destination;
                    for (int p = 0; p < prev_count; p++)
                    {
                        int p_wp_count = previous_groups[p].static_waypoints.size();
                        int p_cur_wp = previous_groups[p].current_static_waypoint;
                        if (previous_groups[p].has_valid_path &&
                            p_wp_count > 0 &&
                            p_cur_wp >= 0 &&
                            p_cur_wp < p_wp_count)
                        {
                            float max_r = previous_groups[p].effective_radius + 8.0f;
                            float pos_d_sqr = (previous_groups[p].centroid - a_pos).length_squared();
                            if (pos_d_sqr <= max_r * max_r && pos_d_sqr < best_d_sqr)
                            {
                                float dest_d_sqr = (previous_groups[p].destination - a_dest).length_squared();
                                if (dest_d_sqr <= 14.0f * 14.0f)
                                {
                                    best_d_sqr = pos_d_sqr;
                                    best_p = p;
                                }
                            }
                        }
                    }

                    if (best_p != -1)
                    {
                        int cur_wp = previous_groups[best_p].current_static_waypoint;
                        int wp_count = previous_groups[best_p].static_waypoints.size();
                        Float2 group_end_wp = previous_groups[best_p].static_waypoints[wp_count - 1];
                        bool end_matches_agent_dest =
                            ((group_end_wp - a_dest).length_squared() <= 0.04f) ||
                            nav_mesh.IsDestinationUnreachableOrUnwalkable(a_pos, a_dest);
                        if (end_matches_agent_dest &&
                            CanReachTargetCleanly(
                                a_pos,
                                previous_groups[best_p].static_waypoints[cur_wp],
                                agents[a].current_triangle,
                                -1,
                                nav_mesh))
                        {
                            agents[a].waypoints.clear();
                            agents[a].waypoints.reserve(wp_count - cur_wp);
                            for (int w = cur_wp; w < wp_count; w++)
                            {
                                agents[a].waypoints.push_back(previous_groups[best_p].static_waypoints[w]);
                            }
                            agents[a].currentWaypointIndex = 0;
                            agents[a].remainingPathDistance = ComputeRemainingPathLength(a_pos, agents[a].waypoints, 0);
                            inherited_waypoints = true;
                        }
                    }
                }

                if (!inherited_waypoints && !agents[a].searchPathLater)
                {
                    agents[a].destinationUpdateNeeded = true;
                }
            }
        }

        ungrouped_sync_full_needed = true;
        last_rebuild_step = current_step;
    }

    void HierarchicalGroupCrowdSolver::SelectActiveSteeringGroups(
        NavMesh &nav_mesh,
        bool nav_mesh_changed)
    {
        active_group_indices.clear();
        active_groups_count = 0;

        int levels_count = level_starts.size();
        if (levels_count == 0)
        {
            return;
        }

        int top_level_start = level_starts[levels_count - 1];
        int top_level_count = level_counts[levels_count - 1];
        int total_nodes = nodes.size();
        temp_stack.clear();
        temp_stack.reserve(total_nodes);
        for (int i = 0; i < top_level_count; i++)
        {
            temp_stack.push_back(top_level_start + i);
        }

        int stack_iters = 0;
        int max_stack_iters = total_nodes * 2 + 64;
        int sorted_count = sorted_agent_indices.size();
        int map_count = agent_to_active_group.size();
        int min_opposing_split_size = MathUtils::clamp(last_moving_agents_count / 32, 24, 96);

        while (temp_stack.size() > 0 && stack_iters < max_stack_iters)
        {
            stack_iters++;
            int node_idx = temp_stack[temp_stack.size() - 1];
            temp_stack.pop_back();

            bool should_refine = false;
            if (nodes[node_idx].level >= 2 && nodes[node_idx].child_count > 1)
            {
                float dest_dist_sqr = (nodes[node_idx].destination - nodes[node_idx].centroid).length_squared();
                float arrive_threshold = nodes[node_idx].effective_radius * 2.2f + 6.0f;
                if (dest_dist_sqr < arrive_threshold * arrive_threshold)
                {
                    should_refine = true;
                }

                if (!should_refine && nodes[node_idx].centroid_triangle == -1)
                {
                    should_refine = true;
                }

                if (!should_refine)
                {
                    int cs = nodes[node_idx].child_start;
                    int cc = nodes[node_idx].child_count;
                    for (int k = 0; k < cc; k++)
                    {
                        int ch = child_node_indices[cs + k];
                        if (!CanReachTargetCleanly(
                                nodes[node_idx].centroid,
                                nodes[ch].centroid,
                                nodes[node_idx].centroid_triangle,
                                nodes[ch].centroid_triangle,
                                nav_mesh))
                        {
                            should_refine = true;
                            break;
                        }
                    }
                }

                if (!should_refine && nodes[node_idx].agent_count > min_opposing_split_size)
                {
                    int same_lvl_idx = nodes[node_idx].level - 1;
                    int top_lvl_idx = levels_count - 1;
                    int check_levels[2] = {same_lvl_idx, top_lvl_idx};
                    int check_levels_count = (same_lvl_idx == top_lvl_idx) ? 1 : 2;

                    for (int cl = 0; cl < check_levels_count; cl++)
                    {
                        if (!should_refine)
                        {
                            int lvl_idx = check_levels[cl];
                            if (lvl_idx >= 0 && lvl_idx < levels_count)
                            {
                                int s_start = level_starts[lvl_idx];
                                int s_count = level_counts[lvl_idx];
                                for (int k = 0; k < s_count; k++)
                                {
                                    int other_idx = s_start + k;
                                    if (other_idx != node_idx)
                                    {
                                        float dest_diff_sqr = (nodes[node_idx].destination - nodes[other_idx].destination).length_squared();
                                        float heading_dot =
                                            nodes[node_idx].desired_heading.x * nodes[other_idx].desired_heading.x +
                                            nodes[node_idx].desired_heading.y * nodes[other_idx].desired_heading.y;
                                        if (dest_diff_sqr > 16.0f && heading_dot < -0.15f)
                                        {
                                            Float2 rel = nodes[other_idx].centroid - nodes[node_idx].centroid;
                                            float r_sum = nodes[node_idx].effective_radius + nodes[other_idx].effective_radius;
                                            float proximity = r_sum * 2.4f + 14.0f;
                                            float dist_sqr = rel.length_squared();
                                            if (dist_sqr < proximity * proximity &&
                                                rel.dot(nodes[node_idx].desired_heading) > -nodes[other_idx].effective_radius)
                                            {
                                                float near_corner_prox = r_sum * 1.5f + 8.0f;
                                                if (dist_sqr < near_corner_prox * near_corner_prox ||
                                                    CanReachTargetCleanly(
                                                        nodes[node_idx].centroid,
                                                        nodes[other_idx].centroid,
                                                        nodes[node_idx].centroid_triangle,
                                                        nodes[other_idx].centroid_triangle,
                                                        nav_mesh))
                                                {
                                                    should_refine = true;
                                                    break;
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }

            if (should_refine)
            {
                int cs = nodes[node_idx].child_start;
                int cc = nodes[node_idx].child_count;
                for (int k = 0; k < cc; k++)
                {
                    if ((int)temp_stack.size() < total_nodes)
                    {
                        temp_stack.push_back(child_node_indices[cs + k]);
                    }
                }
            }
            else if (nodes[node_idx].agent_count >= min_group_size &&
                     nodes[node_idx].centroid_triangle != -1)
            {
                nodes[node_idx].is_active_steering_group = true;
                active_group_indices.push_back(node_idx);

                int a_start = nodes[node_idx].agent_start;
                int a_count = nodes[node_idx].agent_count;
                for (int k = 0; k < a_count; k++)
                {
                    int s_pos = a_start + k;
                    if (s_pos >= 0 && s_pos < sorted_count)
                    {
                        int a = sorted_agent_indices[s_pos];
                        if (a >= 0 && a < map_count)
                        {
                            agent_to_active_group[a] = node_idx;
                        }
                    }
                }
            }
        }

        if (stack_iters >= max_stack_iters)
        {
            Debug::log("HierarchicalGroupCrowdSolver::SelectActiveSteeringGroups exceeded max stack iterations.");
        }

        active_groups_count = active_group_indices.size();
    }

    void HierarchicalGroupCrowdSolver::MatchTemporalPersistence(NavMesh &nav_mesh, bool nav_mesh_changed)
    {
        int prev_count = previous_groups.size();
        int active_count = active_group_indices.size();

        temp_matched_prev.resize(active_count);
        temp_best_prev.resize(active_count);
        temp_best_dist.resize(active_count);

        for (int i = 0; i < active_count; i++)
        {
            temp_matched_prev[i] = -1;
            int node_idx = active_group_indices[i];
            int best_prev = -1;
            float best_dist_sqr = MathUtils::FLOAT_MAX_VALUE;

            for (int p = 0; p < prev_count; p++)
            {
                if (!previous_groups[p].matched)
                {
                    float max_shift = MathUtils::min(
                        22.0f,
                        MathUtils::max(previous_groups[p].effective_radius, nodes[node_idx].effective_radius) * 1.15f + 4.0f);
                    float dist_sqr = (previous_groups[p].centroid - nodes[node_idx].centroid).length_squared();
                    if (dist_sqr <= max_shift * max_shift && dist_sqr < best_dist_sqr)
                    {
                        float head_dot =
                            previous_groups[p].desired_heading.x * nodes[node_idx].desired_heading.x +
                            previous_groups[p].desired_heading.y * nodes[node_idx].desired_heading.y;
                        float dest_dist_sqr = (previous_groups[p].destination - nodes[node_idx].destination).length_squared();
                        if (head_dot > 0.15f && dest_dist_sqr <= 18.0f * 18.0f)
                        {
                            best_dist_sqr = dist_sqr;
                            best_prev = p;
                        }
                    }
                }
            }

            temp_best_prev[i] = best_prev;
            temp_best_dist[i] = best_dist_sqr;
        }

        int match_iters = 0;
        int max_match_iters = active_count + 2;
        while (match_iters < max_match_iters)
        {
            match_iters++;
            int pick_i = -1;
            float pick_dist_sqr = MathUtils::FLOAT_MAX_VALUE;
            for (int i = 0; i < active_count; i++)
            {
                if (temp_matched_prev[i] == -1 && temp_best_prev[i] != -1)
                {
                    if (temp_best_dist[i] < pick_dist_sqr)
                    {
                        pick_dist_sqr = temp_best_dist[i];
                        pick_i = i;
                    }
                }
            }
            if (pick_i == -1)
            {
                break;
            }

            int pick_p = temp_best_prev[pick_i];
            temp_matched_prev[pick_i] = pick_p;
            previous_groups[pick_p].matched = true;

            for (int j = 0; j < active_count; j++)
            {
                if (temp_matched_prev[j] == -1 && temp_best_prev[j] == pick_p)
                {
                    int node_idx = active_group_indices[j];
                    int best_prev = -1;
                    float best_dist_sqr = MathUtils::FLOAT_MAX_VALUE;
                    for (int p = 0; p < prev_count; p++)
                    {
                        if (!previous_groups[p].matched)
                        {
                            float max_shift = MathUtils::min(
                                22.0f,
                                MathUtils::max(previous_groups[p].effective_radius, nodes[node_idx].effective_radius) * 1.15f + 4.0f);
                            float dist_sqr = (previous_groups[p].centroid - nodes[node_idx].centroid).length_squared();
                            if (dist_sqr <= max_shift * max_shift && dist_sqr < best_dist_sqr)
                            {
                                float head_dot =
                                    previous_groups[p].desired_heading.x * nodes[node_idx].desired_heading.x +
                                    previous_groups[p].desired_heading.y * nodes[node_idx].desired_heading.y;
                                float dest_dist_sqr = (previous_groups[p].destination - nodes[node_idx].destination).length_squared();
                                if (head_dot > 0.15f && dest_dist_sqr <= 18.0f * 18.0f)
                                {
                                    best_dist_sqr = dist_sqr;
                                    best_prev = p;
                                }
                            }
                        }
                    }
                    temp_best_prev[j] = best_prev;
                    temp_best_dist[j] = best_dist_sqr;
                }
            }
        }
        if (match_iters >= max_match_iters)
        {
            Debug::log("HierarchicalGroupCrowdSolver::MatchTemporalPersistence exceeded max match iterations.");
        }

        for (int i = 0; i < active_count; i++)
        {
            int node_idx = active_group_indices[i];
            int best_prev = temp_matched_prev[i];
            float best_dist_sqr = temp_best_dist[i];

            if (best_prev != -1)
            {
                nodes[node_idx].persistent_id = previous_groups[best_prev].persistent_id;
                nodes[node_idx].detour_side = previous_groups[best_prev].detour_side;
                nodes[node_idx].detour_lock_steps = previous_groups[best_prev].detour_lock_steps;
                nodes[node_idx].detour_replan_cooldown = previous_groups[best_prev].detour_replan_cooldown;
                nodes[node_idx].is_yielding = previous_groups[best_prev].is_yielding;
                nodes[node_idx].yield_steps = previous_groups[best_prev].yield_steps;
                nodes[node_idx].yield_cooldown_steps = previous_groups[best_prev].yield_cooldown_steps;
                nodes[node_idx].yield_hold_target = previous_groups[best_prev].yield_hold_target;

                bool detour_inactive =
                    (!previous_groups[best_prev].has_locked_detour && previous_groups[best_prev].detour_blend <= 0.01f);
                if (detour_inactive ||
                    CanReachTargetCleanly(
                        nodes[node_idx].centroid,
                        previous_groups[best_prev].active_detour_point,
                        nodes[node_idx].centroid_triangle,
                        -1,
                        nav_mesh))
                {
                    nodes[node_idx].has_locked_detour = previous_groups[best_prev].has_locked_detour;
                    nodes[node_idx].locked_detour_point = previous_groups[best_prev].locked_detour_point;
                    nodes[node_idx].active_detour_point = previous_groups[best_prev].active_detour_point;
                    nodes[node_idx].detour_blend = previous_groups[best_prev].detour_blend;
                }
                else
                {
                    nodes[node_idx].has_locked_detour = false;
                    nodes[node_idx].detour_blend = 0.0f;
                    nodes[node_idx].detour_replan_cooldown = 18;
                }

                float max_reuse_shift = MathUtils::max(8.0f, nodes[node_idx].effective_radius * 0.85f);
                int prev_wp_count = previous_groups[best_prev].static_waypoints.size();
                int prev_cur_wp = previous_groups[best_prev].current_static_waypoint;
                bool dest_close_enough =
                    ((previous_groups[best_prev].destination - nodes[node_idx].destination).length_squared() <= 8.0f * 8.0f) ||
                    ((previous_groups[best_prev].resolved_destination - nodes[node_idx].destination).length_squared() <= 8.0f * 8.0f);
                bool can_reuse_path =
                    !nav_mesh_changed &&
                    previous_groups[best_prev].has_valid_path &&
                    prev_wp_count > 0 &&
                    prev_cur_wp >= 0 &&
                    prev_cur_wp < prev_wp_count &&
                    best_dist_sqr <= max_reuse_shift * max_reuse_shift &&
                    dest_close_enough &&
                    CanReachTargetCleanly(
                        nodes[node_idx].centroid,
                        previous_groups[best_prev].static_waypoints[prev_cur_wp],
                        nodes[node_idx].centroid_triangle,
                        -1,
                        nav_mesh);
                if (can_reuse_path)
                {
                    nodes[node_idx].has_valid_path = true;
                    nodes[node_idx].path_failed = false;
                    nodes[node_idx].resolved_destination = previous_groups[best_prev].resolved_destination;
                    nodes[node_idx].destination_snapped = previous_groups[best_prev].destination_snapped;
                    nodes[node_idx].static_waypoints = previous_groups[best_prev].static_waypoints;
                    nodes[node_idx].current_static_waypoint = prev_cur_wp;
                    nodes[node_idx].active_waypoints.clear();
                    nodes[node_idx].current_active_waypoint = 0;
                    nodes[node_idx].last_path_build_step = current_step;
                }
            }
            else
            {
                nodes[node_idx].persistent_id = next_persistent_id;
                next_persistent_id++;

                // Non-exclusive path inheritance when a parent group splits or refines
                if (!nav_mesh_changed)
                {
                    int best_inherit = -1;
                    float best_inherit_dist_sqr = MathUtils::FLOAT_MAX_VALUE;
                    for (int p = 0; p < prev_count; p++)
                    {
                        int prev_wp_count = previous_groups[p].static_waypoints.size();
                        int prev_cur_wp = previous_groups[p].current_static_waypoint;
                        if (previous_groups[p].has_valid_path &&
                            prev_wp_count > 0 &&
                            prev_cur_wp >= 0 &&
                            prev_cur_wp < prev_wp_count)
                        {
                            float max_inherit_shift = MathUtils::min(
                                24.0f,
                                MathUtils::max(previous_groups[p].effective_radius, nodes[node_idx].effective_radius) * 1.35f + 4.0f);
                            float dist_sqr = (previous_groups[p].centroid - nodes[node_idx].centroid).length_squared();
                            if (dist_sqr <= max_inherit_shift * max_inherit_shift && dist_sqr < best_inherit_dist_sqr)
                            {
                                float head_dot =
                                    previous_groups[p].desired_heading.x * nodes[node_idx].desired_heading.x +
                                    previous_groups[p].desired_heading.y * nodes[node_idx].desired_heading.y;
                                float dest_dist_sqr = (previous_groups[p].destination - nodes[node_idx].destination).length_squared();
                                if (head_dot > 0.15f &&
                                    dest_dist_sqr <= 18.0f * 18.0f &&
                                    CanReachTargetCleanly(
                                        nodes[node_idx].centroid,
                                        previous_groups[p].static_waypoints[prev_cur_wp],
                                        nodes[node_idx].centroid_triangle,
                                        -1,
                                        nav_mesh))
                                {
                                    best_inherit_dist_sqr = dist_sqr;
                                    best_inherit = p;
                                }
                            }
                        }
                    }

                    if (best_inherit != -1)
                    {
                        nodes[node_idx].inherited_from_persistent_id = previous_groups[best_inherit].persistent_id;
                        nodes[node_idx].has_valid_path = true;
                        nodes[node_idx].path_failed = false;
                        nodes[node_idx].detour_side = previous_groups[best_inherit].detour_side;
                        nodes[node_idx].detour_lock_steps = previous_groups[best_inherit].detour_lock_steps;
                        nodes[node_idx].detour_replan_cooldown = previous_groups[best_inherit].detour_replan_cooldown;
                        bool can_inherit_detour =
                            previous_groups[best_inherit].has_locked_detour &&
                            CanReachTargetCleanly(
                                nodes[node_idx].centroid,
                                previous_groups[best_inherit].locked_detour_point,
                                nodes[node_idx].centroid_triangle,
                                -1,
                                nav_mesh) &&
                            (previous_groups[best_inherit].locked_detour_point - nodes[node_idx].centroid).dot(nodes[node_idx].desired_heading) > 1.0f &&
                            CanReachTargetCleanly(
                                nodes[node_idx].centroid,
                                previous_groups[best_inherit].active_detour_point,
                                nodes[node_idx].centroid_triangle,
                                -1,
                                nav_mesh);
                        if (can_inherit_detour)
                        {
                            nodes[node_idx].has_locked_detour = true;
                            nodes[node_idx].locked_detour_point = previous_groups[best_inherit].locked_detour_point;
                            nodes[node_idx].active_detour_point = previous_groups[best_inherit].active_detour_point;
                            nodes[node_idx].detour_blend = previous_groups[best_inherit].detour_blend;
                        }
                        else
                        {
                            nodes[node_idx].has_locked_detour = false;
                            nodes[node_idx].detour_blend = 0.0f;
                        }
                        nodes[node_idx].resolved_destination = previous_groups[best_inherit].resolved_destination;
                        nodes[node_idx].destination_snapped = previous_groups[best_inherit].destination_snapped;
                        nodes[node_idx].static_waypoints = previous_groups[best_inherit].static_waypoints;
                        nodes[node_idx].current_static_waypoint = previous_groups[best_inherit].current_static_waypoint;
                        nodes[node_idx].active_waypoints.clear();
                        nodes[node_idx].current_active_waypoint = 0;
                        nodes[node_idx].last_path_build_step = current_step;
                    }
                }
            }
        }
    }

    void HierarchicalGroupCrowdSolver::UpdateActiveGroupsLive(
        vector<Agent> &agents,
        vector<Float2> &agent_positions,
        vector<AgentType> &agent_types,
        NavMesh &nav_mesh)
    {
        int active_count = active_group_indices.size();
        int agents_count = agents.size();
        int agent_types_count = agent_types.size();
        int map_count = agent_to_active_group.size();

        for (int i = 0; i < active_count; i++)
        {
            int node_idx = active_group_indices[i];
            int a_start = nodes[node_idx].agent_start;
            int a_count = nodes[node_idx].agent_count;
            Float2 group_dest = nodes[node_idx].destination;
            bool sync_group_agent_flags = nodes[node_idx].has_valid_path || !nodes[node_idx].path_failed;

            Float2 sum_pos = Float2(0.0f, 0.0f);
            Float2 sum_vel = Float2(0.0f, 0.0f);
            Float2 sum_head = Float2(0.0f, 0.0f);
            Float2 sum_dest = Float2(0.0f, 0.0f);
            float radius_sum = 0.0f;
            int alive_count = 0;

            for (int k = 0; k < a_count; k++)
            {
                int a = sorted_agent_indices[a_start + k];
                if (a >= 0 && a < agents_count && a < map_count && agent_to_active_group[a] == node_idx)
                {
                    int type_idx = agents[a].agentTypeIndex;
                    bool is_static = (type_idx < 0 || type_idx >= agent_types_count || agent_types[type_idx].isStatic);
                    bool is_moving =
                        !is_static &&
                        (agents[a].followingPath || agents[a].destinationUpdateNeeded);
                    bool dest_diverged = (agents[a].destination - group_dest).length_squared() > 12.0f * 12.0f;

                    if (!is_moving)
                    {
                        agent_to_active_group[a] = -1;
                    }
                    else if (dest_diverged)
                    {
                        agent_to_active_group[a] = -1;
                        agents[a].destinationUpdateNeeded = true;
                        ungrouped_moving_indices.push_back(a);
                    }
                    else
                    {
                        if (sync_group_agent_flags)
                        {
                            agents[a].followingPath = true;
                            agents[a].destinationUpdateNeeded = false;
                            agents[a].searchPathLater = false;
                        }
                        sum_pos = sum_pos + agent_positions[a];
                        sum_vel = sum_vel + agents[a].finalVelocity;
                        float pv_len_sqr = agents[a].pathVelocity.length_squared();
                        Float2 live_heading = Float2(0.0f, 0.0f);
                        if (pv_len_sqr >= 0.96f && pv_len_sqr <= 1.04f)
                        {
                            live_heading = agents[a].pathVelocity;
                        }
                        else if (pv_len_sqr > 0.25f)
                        {
                            live_heading = agents[a].pathVelocity * (1.0f / MathUtils::sqrt(pv_len_sqr));
                        }
                        else
                        {
                            live_heading = SafeNormalize(agents[a].destination - agent_positions[a]);
                        }
                        sum_head = sum_head + live_heading;
                        sum_dest = sum_dest + agents[a].destination;
                        radius_sum += agent_types[type_idx].radius;
                        alive_count++;
                    }
                }
            }

            if (alive_count > 0)
            {
                float inv = 1.0f / (float)alive_count;
                Float2 centroid = sum_pos * inv;
                nodes[node_idx].centroid = centroid;
                nodes[node_idx].centroid_triangle = FindWalkableTriangleWithHint(centroid, nodes[node_idx].centroid_triangle, nav_mesh);
                nodes[node_idx].average_velocity = sum_vel * inv;
                nodes[node_idx].desired_heading = SafeNormalize(sum_head);
                nodes[node_idx].destination = sum_dest * inv;
                float avg_r = radius_sum * inv;
                nodes[node_idx].effective_radius = ComputeEffectiveRadius(alive_count, nodes[node_idx].bounding_radius, avg_r);
            }
            else
            {
                nodes[node_idx].is_active_steering_group = false;
                nodes[node_idx].has_valid_path = false;
            }
        }
    }

    void HierarchicalGroupCrowdSolver::UpdateGroupPathsAndEncounters(
        vector<Agent> &agents,
        vector<AgentType> &agent_types,
        Pathfinding &pathfinding,
        NavMesh &nav_mesh,
        bool nav_mesh_changed)
    {
        int active_count = active_group_indices.size();
        int repath_budget = nav_mesh_changed
            ? MathUtils::max(64, active_count)
            : MathUtils::min(96, MathUtils::max(max_group_repaths_per_step, active_count / 3 + 24));
        int repaths_used = 0;

        // 1. Unweighted static A* + exact funnel string pulling for active groups
        for (int i = 0; i < active_count; i++)
        {
            int node_idx = active_group_indices[i];
            if (nodes[node_idx].is_active_steering_group)
            {
                if (nodes[node_idx].detour_lock_steps > 0)
                {
                    nodes[node_idx].detour_lock_steps--;
                }
                if (nodes[node_idx].detour_replan_cooldown > 0)
                {
                    nodes[node_idx].detour_replan_cooldown--;
                }
                if (nodes[node_idx].yield_cooldown_steps > 0)
                {
                    nodes[node_idx].yield_cooldown_steps--;
                }

                // Periodically validate line of sight to current static waypoint (staggered)
                if (!nav_mesh_changed &&
                    nodes[node_idx].has_valid_path &&
                    ((current_step + node_idx) % 12) == 0)
                {
                    int wp_count = nodes[node_idx].static_waypoints.size();
                    int cur_wp = nodes[node_idx].current_static_waypoint;
                    if (cur_wp < 0 || cur_wp >= wp_count ||
                        !CanReachTargetCleanly(
                            nodes[node_idx].centroid,
                            nodes[node_idx].static_waypoints[cur_wp],
                            nodes[node_idx].centroid_triangle,
                            -1,
                            nav_mesh))
                    {
                        nodes[node_idx].has_valid_path = false;
                        nodes[node_idx].last_path_build_step = current_step - 30;
                    }
                }

                bool needs_path = nav_mesh_changed || !nodes[node_idx].has_valid_path;
                bool retry_allowed = nav_mesh_changed || (current_step - nodes[node_idx].last_path_build_step >= 30);
                if (needs_path && retry_allowed && repaths_used < repath_budget)
                {
                    Path path = pathfinding.FindPath(nodes[node_idx].centroid, nodes[node_idx].destination, nav_mesh);
                    repaths_used++;
                    nodes[node_idx].last_path_build_step = current_step;
                    if (path.success && path.waypoints.size() > 0)
                    {
                        Float2 path_end = path.waypoints[path.waypoints.size() - 1];
                        nodes[node_idx].resolved_destination = path_end;
                        nodes[node_idx].destination_snapped =
                            nodes[node_idx].destination_snapped ||
                            ((path_end - nodes[node_idx].destination).length_squared() > 1.0f);
                        nodes[node_idx].static_waypoints = path.waypoints;
                        nodes[node_idx].current_static_waypoint = 0;
                        nodes[node_idx].active_waypoints.clear();
                        nodes[node_idx].current_active_waypoint = 0;
                        nodes[node_idx].active_wp_triangle = -1;
                        nodes[node_idx].active_next_wp_triangle = -1;
                        nodes[node_idx].has_valid_path = true;
                        nodes[node_idx].path_failed = false;

                        // Immediately mark member agents as following path
                        int a_start = nodes[node_idx].agent_start;
                        int a_count = nodes[node_idx].agent_count;
                        int agents_count = agents.size();
                        int map_count = agent_to_active_group.size();
                        for (int k = 0; k < a_count; k++)
                        {
                            int a = sorted_agent_indices[a_start + k];
                            if (a >= 0 && a < agents_count && a < map_count && agent_to_active_group[a] == node_idx)
                            {
                                agents[a].followingPath = true;
                                agents[a].destinationUpdateNeeded = false;
                                agents[a].searchPathLater = false;
                            }
                        }
                    }
                    else
                    {
                        nodes[node_idx].has_valid_path = false;
                        nodes[node_idx].path_failed = true;
                        nodes[node_idx].is_active_steering_group = false;
                        ungrouped_sync_full_needed = true;

                        int a_start = nodes[node_idx].agent_start;
                        int a_count = nodes[node_idx].agent_count;
                        int agents_count = agents.size();
                        int map_count = agent_to_active_group.size();
                        for (int k = 0; k < a_count; k++)
                        {
                            int a = sorted_agent_indices[a_start + k];
                            if (a >= 0 && a < agents_count && a < map_count && agent_to_active_group[a] == node_idx)
                            {
                                agent_to_active_group[a] = -1;
                                agents[a].destinationUpdateNeeded = true;
                                agents[a].followingPath = true;
                                agents[a].searchPathLater = false;
                                if (a < (int)agent_individual_until_step.size())
                                {
                                    agent_individual_until_step[a] = current_step + 90;
                                }
                            }
                        }
                    }
                }
                else if (nodes[node_idx].has_valid_path)
                {
                    int wp_count = nodes[node_idx].static_waypoints.size();
                    int cur_wp = nodes[node_idx].current_static_waypoint;
                    if (cur_wp >= 0 && cur_wp < wp_count)
                    {
                        float dist_sqr = (nodes[node_idx].static_waypoints[cur_wp] - nodes[node_idx].centroid).length_squared();
                        if (cur_wp + 1 < wp_count)
                        {
                            if (dist_sqr <= 1.0f ||
                                CanReachTargetCleanly(nodes[node_idx].centroid, nodes[node_idx].static_waypoints[cur_wp + 1], nav_mesh))
                            {
                                nodes[node_idx].current_static_waypoint++;
                                nodes[node_idx].active_waypoints.clear();
                                nodes[node_idx].active_wp_triangle = -1;
                                nodes[node_idx].active_next_wp_triangle = -1;
                            }
                        }
                    }
                }
            }
        }

        // Sync moving agent states so ungrouped/detached/failed agents always request individual A*
        {
            int agents_count = agents.size();
            int agent_types_count = agent_types.size();
            int map_count = agent_to_active_group.size();
            int nodes_count = nodes.size();

            if (ungrouped_sync_full_needed)
            {
                ungrouped_moving_indices.clear();
                for (int i = 0; i < agents_count; i++)
                {
                    int type_idx = agents[i].agentTypeIndex;
                    bool is_static = (type_idx < 0 || type_idx >= agent_types_count || agent_types[type_idx].isStatic);
                    if (!is_static &&
                        (agents[i].followingPath || agents[i].destinationUpdateNeeded))
                    {
                        if (IsGroupSteeredAgent(i))
                        {
                            agents[i].followingPath = true;
                            agents[i].destinationUpdateNeeded = false;
                            agents[i].searchPathLater = false;
                        }
                        else
                        {
                            ungrouped_moving_indices.push_back(i);
                            bool is_pending_group = false;
                            if (i < map_count)
                            {
                                int g_idx = agent_to_active_group[i];
                                if (g_idx >= 0 && g_idx < nodes_count)
                                {
                                    is_pending_group =
                                        nodes[g_idx].is_active_steering_group &&
                                        !nodes[g_idx].has_valid_path &&
                                        !nodes[g_idx].path_failed;
                                }
                            }
                            if (!is_pending_group && agents[i].followingPath && !agents[i].searchPathLater)
                            {
                                int wp_count = agents[i].waypoints.size();
                                bool stale_single_wp =
                                    (wp_count == 1) &&
                                    ((agents[i].waypoints[0] - agents[i].destination).length_squared() > 900.0f);
                                if (stale_single_wp)
                                {
                                    agents[i].waypoints.clear();
                                    agents[i].currentWaypointIndex = 0;
                                    agents[i].destinationUpdateNeeded = true;
                                }
                                else if (wp_count == 0 ||
                                         agents[i].currentWaypointIndex < 0 ||
                                         agents[i].currentWaypointIndex >= wp_count)
                                {
                                    agents[i].destinationUpdateNeeded = true;
                                }
                            }
                        }
                    }
                }
                ungrouped_sync_full_needed = false;
            }
            else
            {
                int ungrouped_count = ungrouped_moving_indices.size();
                int write_idx = 0;
                for (int u = 0; u < ungrouped_count; u++)
                {
                    int i = ungrouped_moving_indices[u];
                    if (i >= 0 && i < agents_count)
                    {
                        int type_idx = agents[i].agentTypeIndex;
                        bool is_static = (type_idx < 0 || type_idx >= agent_types_count || agent_types[type_idx].isStatic);
                        if (!is_static &&
                            (agents[i].followingPath || agents[i].destinationUpdateNeeded))
                        {
                            if (IsGroupSteeredAgent(i))
                            {
                                agents[i].followingPath = true;
                                agents[i].destinationUpdateNeeded = false;
                                agents[i].searchPathLater = false;
                            }
                            else
                            {
                                ungrouped_moving_indices[write_idx] = i;
                                write_idx++;
                                bool is_pending_group = false;
                                if (i < map_count)
                                {
                                    int g_idx = agent_to_active_group[i];
                                    if (g_idx >= 0 && g_idx < nodes_count)
                                    {
                                        is_pending_group =
                                            nodes[g_idx].is_active_steering_group &&
                                            !nodes[g_idx].has_valid_path &&
                                            !nodes[g_idx].path_failed;
                                    }
                                }
                                if (!is_pending_group && agents[i].followingPath && !agents[i].searchPathLater)
                                {
                                    int wp_count = agents[i].waypoints.size();
                                    bool stale_single_wp =
                                        (wp_count == 1) &&
                                        ((agents[i].waypoints[0] - agents[i].destination).length_squared() > 900.0f);
                                    if (stale_single_wp)
                                    {
                                        agents[i].waypoints.clear();
                                        agents[i].currentWaypointIndex = 0;
                                        agents[i].destinationUpdateNeeded = true;
                                    }
                                    else if (wp_count == 0 ||
                                             agents[i].currentWaypointIndex < 0 ||
                                             agents[i].currentWaypointIndex >= wp_count)
                                    {
                                        agents[i].destinationUpdateNeeded = true;
                                    }
                                }
                            }
                        }
                    }
                }
                ungrouped_moving_indices.resize(write_idx);
            }
        }

        // Lazy remaining static path lengths for corridor yielding priority + precomputed planned velocities
        temp_remaining_lengths.resize(active_count);
        temp_group_planned_vel.resize(active_count);
        temp_group_planned_dir.resize(active_count);
        temp_group_planned_speed.resize(active_count);
        for (int i = 0; i < active_count; i++)
        {
            temp_remaining_lengths[i] = -1.0f;
            int node_idx = active_group_indices[i];
            if (nodes[node_idx].is_active_steering_group && nodes[node_idx].has_valid_path)
            {
                Float2 p_vel = GetPlannedGroupVelocity(nodes[node_idx]);
                float p_speed_sqr = p_vel.length_squared();
                temp_group_planned_vel[i] = p_vel;
                if (p_speed_sqr > 1e-8f)
                {
                    float p_speed = MathUtils::sqrt(p_speed_sqr);
                    temp_group_planned_speed[i] = p_speed;
                    temp_group_planned_dir[i] = p_vel * (1.0f / p_speed);
                }
                else
                {
                    temp_group_planned_speed[i] = 0.0f;
                    temp_group_planned_dir[i] = Float2(0.0f, 0.0f);
                }
            }
            else
            {
                temp_group_planned_vel[i] = Float2(0.0f, 0.0f);
                temp_group_planned_dir[i] = Float2(0.0f, 0.0f);
                temp_group_planned_speed[i] = 0.0f;
            }
        }

        // 2. Predictive group-vs-group CPA encounters, smooth symmetric detours, and tight-corridor yielding
        for (int i = 0; i < active_count; i++)
        {
            int node_a = active_group_indices[i];
            bool eval_encounter =
                nav_mesh_changed ||
                nodes[node_a].active_waypoints.size() == 0 ||
                ((i + current_step) % 6) == 0;
            bool has_blending_detour =
                nodes[node_a].has_locked_detour ||
                nodes[node_a].detour_blend > 0.01f;
            if (nodes[node_a].is_active_steering_group &&
                nodes[node_a].has_valid_path &&
                (eval_encounter || has_blending_detour))
            {
                int wp_start = nodes[node_a].current_static_waypoint;
                int wp_count = nodes[node_a].static_waypoints.size();
                if (wp_start < wp_count)
                {
                    Float2 next_static_wp = nodes[node_a].static_waypoints[wp_start];
                    Float2 fwd = SafeNormalize(next_static_wp - nodes[node_a].centroid);
                    if (fwd.x == 0.0f && fwd.y == 0.0f)
                    {
                        fwd = nodes[node_a].desired_heading;
                    }
                    Float2 vel_a = nodes[node_a].average_velocity;
                    float speed_a = vel_a.length();
                    if (speed_a < 1.0f)
                    {
                        vel_a = fwd * 5.0f;
                        speed_a = 5.0f;
                    }

                    // Validate any previously locked detour and smoothly extend active flanks instead of expiring into oscillation
                    Float2 to_lock = Float2(0.0f, 0.0f);
                    bool extending_active_detour = false;
                    if (nodes[node_a].has_locked_detour)
                    {
                        to_lock = nodes[node_a].locked_detour_point - nodes[node_a].centroid;
                        bool lock_lost_los = !CanReachTargetCleanly(nodes[node_a].centroid, nodes[node_a].locked_detour_point, nav_mesh);
                        float extend_trigger_dist = MathUtils::max(8.0f, nodes[node_a].effective_radius * 1.8f + 4.0f);
                        bool lock_needs_refresh =
                            nodes[node_a].detour_lock_steps <= 0 ||
                            to_lock.dot(fwd) <= extend_trigger_dist ||
                            to_lock.length_squared() <= extend_trigger_dist * extend_trigger_dist;
                        if (lock_lost_los)
                        {
                            nodes[node_a].has_locked_detour = false;
                            nodes[node_a].detour_replan_cooldown = 12;
                        }
                        else if (lock_needs_refresh)
                        {
                            extending_active_detour = true;
                        }
                    }

                    bool should_eval_encounter =
                        (eval_encounter && !nodes[node_a].has_locked_detour) ||
                        (eval_encounter && extending_active_detour) ||
                        (nodes[node_a].has_locked_detour && (nodes[node_a].detour_lock_steps <= 0 || to_lock.dot(fwd) <= 1.0f));

                    if (should_eval_encounter)
                    {
                        int best_other_slot = -1;
                        float best_t_cpa = 1e20f;
                        float best_dist_cpa = 1e20f;
                        float best_cur_dist = 1e20f;
                        Float2 best_pred_b = Float2(0.0f, 0.0f);
                        float best_avoid_dist = 0.0f;

                        for (int j = 0; j < active_count; j++)
                        {
                            if (j != i)
                            {
                                int node_b = active_group_indices[j];
                                if (nodes[node_b].is_active_steering_group && nodes[node_b].has_valid_path)
                                {
                                    Float2 rel_pos = nodes[node_b].centroid - nodes[node_a].centroid;
                                    float dist_sqr = rel_pos.length_squared();
                                    float dest_diff_sqr = (nodes[node_a].destination - nodes[node_b].destination).length_squared();
                                    float quick_max = nodes[node_a].effective_radius + nodes[node_b].effective_radius + 120.0f;
                                    if (dest_diff_sqr > 16.0f && dist_sqr <= quick_max * quick_max)
                                    {
                                        Float2 vel_b = temp_group_planned_vel[j];

                                        Float2 dir_a = SafeNormalize(vel_a);
                                        Float2 dir_b = temp_group_planned_dir[j];
                                        float dir_dot = dir_a.x * dir_b.x + dir_a.y * dir_b.y;

                                        // Focus on genuinely opposing and steep crossing encounters
                                        if (dir_dot < 0.15f)
                                        {
                                            float combined_r = nodes[node_a].effective_radius + nodes[node_b].effective_radius;
                                            float avoid_dist = combined_r + 2.0f;
                                            float t_horizon = MathUtils::clamp(combined_r * 2.2f / speed_a + 1.5f, 2.0f, 8.0f);

                                            float cur_dist = MathUtils::sqrt(dist_sqr);
                                            float max_check_dist = avoid_dist + (speed_a + temp_group_planned_speed[j]) * t_horizon;

                                            // Only react to groups ahead of us
                                            if (cur_dist <= max_check_dist && rel_pos.dot(fwd) > -nodes[node_b].effective_radius)
                                            {
                                                Float2 rel_vel = vel_b - vel_a;
                                                float rel_speed_sqr = rel_vel.length_squared();
                                                float t_cpa = -1.0f;
                                                float dist_cpa = cur_dist;

                                                if (cur_dist < avoid_dist * 0.95f && (dir_dot < -0.25f || rel_pos.dot(rel_vel) <= 0.0f))
                                                {
                                                    t_cpa = 0.0f;
                                                    dist_cpa = cur_dist;
                                                }
                                                else if (rel_speed_sqr > 0.04f)
                                                {
                                                    float t = -rel_pos.dot(rel_vel) / rel_speed_sqr;
                                                    if (t >= 0.0f && t <= t_horizon)
                                                    {
                                                        Float2 cpa_diff = rel_pos + rel_vel * t;
                                                        dist_cpa = cpa_diff.length();
                                                        if (dist_cpa < avoid_dist)
                                                        {
                                                            t_cpa = t;
                                                        }
                                                    }
                                                }

                                                if (t_cpa >= 0.0f)
                                                {
                                                    bool is_better = false;
                                                    if (best_other_slot == -1)
                                                    {
                                                        is_better = true;
                                                    }
                                                    else if (t_cpa < best_t_cpa - 0.08f)
                                                    {
                                                        is_better = true;
                                                    }
                                                    else if (MathUtils::abs(t_cpa - best_t_cpa) <= 0.08f && dist_cpa < best_dist_cpa - 0.25f)
                                                    {
                                                        is_better = true;
                                                    }
                                                    else if (MathUtils::abs(t_cpa - best_t_cpa) <= 0.08f &&
                                                             MathUtils::abs(dist_cpa - best_dist_cpa) <= 0.25f &&
                                                             cur_dist < best_cur_dist)
                                                    {
                                                        is_better = true;
                                                    }

                                                    if (is_better && CanReachTargetCleanly(
                                                            nodes[node_a].centroid,
                                                            nodes[node_b].centroid,
                                                            nodes[node_a].centroid_triangle,
                                                            nodes[node_b].centroid_triangle,
                                                            nav_mesh))
                                                    {
                                                        best_t_cpa = t_cpa;
                                                        best_dist_cpa = dist_cpa;
                                                        best_cur_dist = cur_dist;
                                                        best_other_slot = j;
                                                        best_pred_b = nodes[node_b].centroid + vel_b * t_cpa;
                                                        best_avoid_dist = avoid_dist;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }

                        if (best_other_slot == -1)
                        {
                            nodes[node_a].is_yielding = false;
                            nodes[node_a].yield_steps = 0;
                            if (nodes[node_a].has_locked_detour)
                            {
                                nodes[node_a].has_locked_detour = false;
                            }
                        }
                        else
                        {
                            int node_b = active_group_indices[best_other_slot];
                            float min_interleaved_dist = (nodes[node_a].effective_radius + nodes[node_b].effective_radius) * 0.45f;
                            bool skip_new_detour =
                                (!extending_active_detour) &&
                                ((nodes[node_a].detour_replan_cooldown > 12) ||
                                 (nodes[node_a].detour_replan_cooldown > 0 && best_t_cpa > 1.5f) ||
                                 (best_cur_dist < min_interleaved_dist));

                            if (!skip_new_detour)
                            {
                                Float2 right_vec = Float2(fwd.y, -fwd.x);
                                Float2 left_vec = Float2(-fwd.y, fwd.x);
                                bool has_after_wp = (wp_start + 1 < wp_count);
                                Float2 after_static_wp = has_after_wp ? nodes[node_a].static_waypoints[wp_start + 1] : next_static_wp;

                                Float2 direct_vec = next_static_wp - nodes[node_a].centroid;
                                float direct_dist = MathUtils::max(1.0f, direct_vec.length());
                                float max_fwd_dist = MathUtils::max(4.0f, direct_dist - 1.5f);

                                // Collect opposing lateral intervals (predicted positions + claimed detours) and forward column extent
                                Float2 rel_pred_b = best_pred_b - nodes[node_a].centroid;
                                float base_fwd_b = rel_pred_b.dot(fwd);
                                float base_lat_b = rel_pred_b.dot(right_vec);
                                float max_sym_reach = MathUtils::max(36.0f, nodes[node_a].effective_radius * 4.0f + 20.0f);
                                float min_passable_gap = MathUtils::max(3.5f, nodes[node_a].effective_radius * 1.05f);
                                float opp_fwd_max = base_fwd_b + nodes[node_b].effective_radius;

                                Float2 dir_b_ref = temp_group_planned_dir[best_other_slot];

                                temp_opp_min.clear();
                                temp_opp_max.clear();
                                temp_opp_min.push_back(base_lat_b - nodes[node_b].effective_radius);
                                temp_opp_max.push_back(base_lat_b + nodes[node_b].effective_radius);
                                if (nodes[node_b].has_locked_detour)
                                {
                                    Float2 rel_lock_b = nodes[node_b].locked_detour_point - nodes[node_a].centroid;
                                    float fwd_lock_b = rel_lock_b.dot(fwd);
                                    if (fwd_lock_b > 0.0f && fwd_lock_b <= direct_dist + 10.0f)
                                    {
                                        float lat_lock_b = rel_lock_b.dot(right_vec);
                                        temp_opp_min.push_back(lat_lock_b - nodes[node_b].effective_radius);
                                        temp_opp_max.push_back(lat_lock_b + nodes[node_b].effective_radius);
                                    }
                                }

                                for (int k = 0; k < active_count; k++)
                                {
                                    if (k != i && k != best_other_slot)
                                    {
                                        int node_k = active_group_indices[k];
                                        if (nodes[node_k].is_active_steering_group && nodes[node_k].has_valid_path)
                                        {
                                            float dest_diff_k_sqr = (nodes[node_a].destination - nodes[node_k].destination).length_squared();
                                            if (dest_diff_k_sqr > 16.0f)
                                            {
                                                Float2 vel_k = temp_group_planned_vel[k];
                                                Float2 dir_k = temp_group_planned_dir[k];
                                                float dir_dot_with_b = dir_k.x * dir_b_ref.x + dir_k.y * dir_b_ref.y;
                                                if (dir_dot_with_b > 0.5f)
                                                {
                                                    Float2 pred_k = nodes[node_k].centroid + vel_k * best_t_cpa;
                                                    float fwd_k = (pred_k - nodes[node_a].centroid).dot(fwd);
                                                    float lat_k = (pred_k - nodes[node_a].centroid).dot(right_vec);
                                                    float max_fwd_sep = (nodes[node_b].effective_radius + nodes[node_k].effective_radius) * 2.5f + 16.0f;
                                                    if (MathUtils::abs(fwd_k - base_fwd_b) <= max_fwd_sep)
                                                    {
                                                        temp_opp_min.push_back(lat_k - nodes[node_k].effective_radius);
                                                        temp_opp_max.push_back(lat_k + nodes[node_k].effective_radius);
                                                    }
                                                    if (nodes[node_k].has_locked_detour)
                                                    {
                                                        Float2 rel_lock_k = nodes[node_k].locked_detour_point - nodes[node_a].centroid;
                                                        float fwd_lock_k = rel_lock_k.dot(fwd);
                                                        if (fwd_lock_k > 0.0f && fwd_lock_k <= direct_dist + 10.0f)
                                                        {
                                                            float lat_lock_k = rel_lock_k.dot(right_vec);
                                                            temp_opp_min.push_back(lat_lock_k - nodes[node_k].effective_radius);
                                                            temp_opp_max.push_back(lat_lock_k + nodes[node_k].effective_radius);
                                                        }
                                                    }
                                                    if (fwd_k > -nodes[node_k].effective_radius &&
                                                        fwd_k <= direct_dist &&
                                                        MathUtils::abs(lat_k - base_lat_b) <= nodes[node_b].effective_radius + nodes[node_k].effective_radius + 10.0f)
                                                    {
                                                        opp_fwd_max = MathUtils::max(opp_fwd_max, fwd_k + nodes[node_k].effective_radius);
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }

                                // Sort intervals by min_lat ascending (insertion sort, bounded)
                                int opp_count = temp_opp_min.size();
                                for (int m = 1; m < opp_count; m++)
                                {
                                    float key_min = temp_opp_min[m];
                                    float key_max = temp_opp_max[m];
                                    int pos = m;
                                    int shift_iters = 0;
                                    while (pos > 0 && temp_opp_min[pos - 1] > key_min && shift_iters < opp_count + 2)
                                    {
                                        temp_opp_min[pos] = temp_opp_min[pos - 1];
                                        temp_opp_max[pos] = temp_opp_max[pos - 1];
                                        pos--;
                                        shift_iters++;
                                    }
                                    if (shift_iters >= opp_count + 2)
                                    {
                                        Debug::log("HierarchicalGroupCrowdSolver::UpdateGroupPathsAndEncounters exceeded max interval sort shifts.");
                                    }
                                    temp_opp_min[pos] = key_min;
                                    temp_opp_max[pos] = key_max;
                                }

                                // Merge overlapping / too-narrow intervals into disjoint opposing blocks
                                temp_block_min.clear();
                                temp_block_max.clear();
                                for (int m = 0; m < opp_count; m++)
                                {
                                    float clamped_min = MathUtils::max(-max_sym_reach, temp_opp_min[m]);
                                    float clamped_max = MathUtils::min(max_sym_reach, temp_opp_max[m]);
                                    if (clamped_max >= -max_sym_reach && clamped_min <= max_sym_reach && clamped_min <= clamped_max)
                                    {
                                        int b_count = temp_block_min.size();
                                        if (b_count == 0)
                                        {
                                            temp_block_min.push_back(clamped_min);
                                            temp_block_max.push_back(clamped_max);
                                        }
                                        else if (clamped_min <= temp_block_max[b_count - 1] + min_passable_gap)
                                        {
                                            if (clamped_max > temp_block_max[b_count - 1])
                                            {
                                                temp_block_max[b_count - 1] = clamped_max;
                                            }
                                        }
                                        else
                                        {
                                            temp_block_min.push_back(clamped_min);
                                            temp_block_max.push_back(clamped_max);
                                        }
                                    }
                                }

                                int blocks_count = temp_block_min.size();
                                float overall_min_lat = (blocks_count > 0) ? temp_block_min[0] : MathUtils::max(-max_sym_reach, base_lat_b - nodes[node_b].effective_radius);
                                float overall_max_lat = (blocks_count > 0) ? temp_block_max[blocks_count - 1] : MathUtils::min(max_sym_reach, base_lat_b + nodes[node_b].effective_radius);

                                float min_offset = nodes[node_a].effective_radius + 3.0f;
                                float right_offset = MathUtils::max(min_offset, overall_max_lat + nodes[node_a].effective_radius + 2.5f);
                                float left_offset = MathUtils::max(min_offset, (-overall_min_lat) + nodes[node_a].effective_radius + 2.5f);

                                // Shallow approach angle past the opposing column instead of sharp front-bumper spikes
                                float approx_lat_offset = MathUtils::min(right_offset, left_offset);
                                float min_shallow_fwd = MathUtils::min(max_fwd_dist, MathUtils::max(10.0f, approx_lat_offset * 1.45f));
                                float desired_fwd = MathUtils::max(
                                    base_fwd_b + nodes[node_b].effective_radius * 0.5f,
                                    MathUtils::min(opp_fwd_max, base_fwd_b + 32.0f));
                                float pred_fwd_dist = MathUtils::clamp(MathUtils::max(desired_fwd, min_shallow_fwd), 4.0f, max_fwd_dist);

                                Float2 encounter_center = nodes[node_a].centroid + fwd * pred_fwd_dist;
                                float max_bypass_len = 2.15f * (direct_dist + best_avoid_dist * 0.6f);
                                float same_side_bias = nodes[node_a].has_locked_detour ? 0.62f : 0.78f;

                                // Symmetric CPA separation preference relative to full opposing front & deterministic pair tie-breaker
                                float cpa_lat = -0.5f * (overall_min_lat + overall_max_lat);
                                int id_a = nodes[node_a].persistent_id;
                                int id_b = nodes[node_b].persistent_id;
                                int lo_id = MathUtils::min(id_a, id_b);
                                int hi_id = MathUtils::max(id_a, id_b);
                                int pair_tie_side = (((lo_id * 31 + hi_id) & 1) == 0) ? 1 : -1;

                                // Build up to 6 candidate lanes: outer right, outer left, and up to 4 interior gaps closest to 0
                                Float2 cand_pts[6];
                                int cand_sides[6];
                                bool cand_is_gap[6];
                                float cand_scores[6];
                                int cand_count = 0;

                                Float2 right_cand = Float2(0.0f, 0.0f);
                                if (TryFindDetourCandidate(
                                        nodes[node_a].centroid,
                                        encounter_center,
                                        right_vec,
                                        right_offset,
                                        next_static_wp,
                                        has_after_wp,
                                        after_static_wp,
                                        nav_mesh,
                                        right_cand))
                                {
                                    float len = (right_cand - nodes[node_a].centroid).length() + (next_static_wp - right_cand).length();
                                    if (len <= max_bypass_len)
                                    {
                                        cand_pts[cand_count] = right_cand;
                                        cand_sides[cand_count] = 1;
                                        cand_is_gap[cand_count] = false;
                                        cand_scores[cand_count] = len;
                                        cand_count++;
                                    }
                                }

                                Float2 left_cand = Float2(0.0f, 0.0f);
                                if (TryFindDetourCandidate(
                                        nodes[node_a].centroid,
                                        encounter_center,
                                        left_vec,
                                        left_offset,
                                        next_static_wp,
                                        has_after_wp,
                                        after_static_wp,
                                        nav_mesh,
                                        left_cand))
                                {
                                    float len = (left_cand - nodes[node_a].centroid).length() + (next_static_wp - left_cand).length();
                                    if (len <= max_bypass_len)
                                    {
                                        cand_pts[cand_count] = left_cand;
                                        cand_sides[cand_count] = -1;
                                        cand_is_gap[cand_count] = false;
                                        cand_scores[cand_count] = len;
                                        cand_count++;
                                    }
                                }

                                int gaps_count = blocks_count - 1;
                                if (gaps_count > 0)
                                {
                                    vector<float> gap_centers;
                                    gap_centers.reserve(gaps_count);
                                    for (int g = 0; g < gaps_count; g++)
                                    {
                                        gap_centers.push_back(0.5f * (temp_block_max[g] + temp_block_min[g + 1]));
                                    }
                                    for (int g = 1; g < gaps_count; g++)
                                    {
                                        float key_g = gap_centers[g];
                                        float key_abs = MathUtils::abs(key_g);
                                        int pos = g;
                                        int shift_iters = 0;
                                        while (pos > 0 && MathUtils::abs(gap_centers[pos - 1]) > key_abs && shift_iters < gaps_count + 2)
                                        {
                                            gap_centers[pos] = gap_centers[pos - 1];
                                            pos--;
                                            shift_iters++;
                                        }
                                        if (shift_iters >= gaps_count + 2)
                                        {
                                            Debug::log("HierarchicalGroupCrowdSolver::UpdateGroupPathsAndEncounters exceeded max gap sort shifts.");
                                        }
                                        gap_centers[pos] = key_g;
                                    }
                                    int pick_gaps = MathUtils::min(4, gaps_count);
                                    for (int g = 0; g < pick_gaps; g++)
                                    {
                                        if (cand_count < 6)
                                        {
                                            float gc = gap_centers[g];
                                            Float2 gap_pt = encounter_center + right_vec * gc;
                                            if (ValidateDetourWaypoint(
                                                    nodes[node_a].centroid,
                                                    gap_pt,
                                                    next_static_wp,
                                                    has_after_wp,
                                                    after_static_wp,
                                                    nav_mesh))
                                            {
                                                float len = (gap_pt - nodes[node_a].centroid).length() + (next_static_wp - gap_pt).length();
                                                if (len <= max_bypass_len)
                                                {
                                                    int g_side = 0;
                                                    if (MathUtils::abs(gc) >= 2.0f)
                                                    {
                                                        g_side = (gc > 0.0f) ? 1 : -1;
                                                    }
                                                    cand_pts[cand_count] = gap_pt;
                                                    cand_sides[cand_count] = g_side;
                                                    cand_is_gap[cand_count] = true;
                                                    cand_scores[cand_count] = len;
                                                    cand_count++;
                                                }
                                            }
                                        }
                                    }
                                }

                                // Score every valid candidate by opposing-collision clearance + commitment hysteresis + symmetric tie
                                Float2 dir_a_plan = SafeNormalize(vel_a);
                                for (int c = 0; c < cand_count; c++)
                                {
                                    float penalty = 0.0f;
                                    for (int k = 0; k < active_count; k++)
                                    {
                                        if (k != i)
                                        {
                                            int node_k = active_group_indices[k];
                                            if (nodes[node_k].is_active_steering_group && nodes[node_k].has_valid_path)
                                            {
                                                float dest_diff_k_sqr = (nodes[node_a].destination - nodes[node_k].destination).length_squared();
                                                if (dest_diff_k_sqr > 16.0f)
                                                {
                                                    Float2 vel_k = temp_group_planned_vel[k];
                                                    Float2 dir_k = temp_group_planned_dir[k];
                                                    float dir_dot_ak = dir_k.x * dir_a_plan.x + dir_k.y * dir_a_plan.y;
                                                    if (dir_dot_ak < 0.15f)
                                                    {
                                                        Float2 opp_pred = nodes[node_k].centroid + vel_k * best_t_cpa;
                                                        float safe_r = nodes[node_a].effective_radius + nodes[node_k].effective_radius + 1.5f;
                                                        float d_pred = (cand_pts[c] - opp_pred).length();
                                                        float min_d = d_pred;
                                                        if (nodes[node_k].has_locked_detour)
                                                        {
                                                            float d_lock = (cand_pts[c] - nodes[node_k].locked_detour_point).length();
                                                            if (d_lock < min_d)
                                                            {
                                                                min_d = d_lock;
                                                            }
                                                        }
                                                        if (min_d < safe_r)
                                                        {
                                                            penalty += (safe_r - min_d) * 3.5f;
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }

                                    cand_scores[c] += penalty;
                                    if (cand_is_gap[c] && penalty <= 2.0f)
                                    {
                                        cand_scores[c] *= 0.94f;
                                    }
                                    if (nodes[node_a].detour_lock_steps > 0 &&
                                        cand_sides[c] != 0 &&
                                        cand_sides[c] == nodes[node_a].detour_side)
                                    {
                                        cand_scores[c] *= same_side_bias;
                                    }
                                    if (!cand_is_gap[c])
                                    {
                                        if ((cand_sides[c] == 1 && cpa_lat > 0.25f) ||
                                            (cand_sides[c] == -1 && cpa_lat < -0.25f))
                                        {
                                            cand_scores[c] *= 0.92f;
                                        }
                                    }
                                }

                                if (cand_count > 0)
                                {
                                    nodes[node_a].is_yielding = false;
                                    nodes[node_a].yield_steps = 0;

                                    int best_idx = 0;
                                    float best_score = cand_scores[0];
                                    for (int c = 1; c < cand_count; c++)
                                    {
                                        if (cand_scores[c] < best_score)
                                        {
                                            best_score = cand_scores[c];
                                            best_idx = c;
                                        }
                                    }

                                    if (cand_sides[best_idx] == -pair_tie_side)
                                    {
                                        for (int c = 0; c < cand_count; c++)
                                        {
                                            if (cand_sides[c] == pair_tie_side && cand_scores[c] <= best_score * 1.01f)
                                            {
                                                best_idx = c;
                                                best_score = cand_scores[c];
                                                break;
                                            }
                                        }
                                    }

                                    int chosen_side = cand_sides[best_idx];
                                    Float2 chosen_cand = cand_pts[best_idx];

                                    if (chosen_side == 0 && !nodes[node_a].has_locked_detour)
                                    {
                                        // Clear straight-ahead center gap: no sideways detour needed
                                        nodes[node_a].is_yielding = false;
                                        nodes[node_a].yield_steps = 0;
                                    }
                                    else
                                    {
                                        if (nodes[node_a].has_locked_detour && chosen_side == nodes[node_a].detour_side)
                                        {
                                            Float2 smoothed_lock = nodes[node_a].locked_detour_point * 0.65f + chosen_cand * 0.35f;
                                            if (ValidateDetourWaypoint(
                                                    nodes[node_a].centroid,
                                                    smoothed_lock,
                                                    next_static_wp,
                                                    has_after_wp,
                                                    after_static_wp,
                                                    nav_mesh))
                                            {
                                                chosen_cand = smoothed_lock;
                                            }
                                            nodes[node_a].detour_lock_steps = detour_lock_duration_steps;
                                        }
                                        else if (nodes[node_a].detour_side != chosen_side || nodes[node_a].detour_lock_steps <= 0)
                                        {
                                            nodes[node_a].detour_side = chosen_side;
                                            nodes[node_a].detour_lock_steps = detour_lock_duration_steps;
                                        }
                                        if (nodes[node_a].detour_blend <= 0.001f)
                                        {
                                            nodes[node_a].active_detour_point = ProjectPointOnSegmentClamped(
                                                nodes[node_a].centroid,
                                                next_static_wp,
                                                chosen_cand,
                                                0.15f,
                                                0.90f);
                                        }
                                        nodes[node_a].has_locked_detour = true;
                                        nodes[node_a].locked_detour_point = chosen_cand;
                                    }
                                }
                                else
                                {
                                    if (extending_active_detour)
                                    {
                                        nodes[node_a].has_locked_detour = false;
                                    }
                                    // Tight corridor (no valid bypass): symmetric yielding toward clearer wall
                                    bool other_is_yielding = nodes[node_b].is_yielding;
                                    bool should_yield = false;
                                    float cur_other_dist_sqr = (nodes[node_b].centroid - nodes[node_a].centroid).length_squared();
                                    float yield_trigger_dist = nodes[node_a].effective_radius + nodes[node_b].effective_radius + 10.0f;

                                    if (!other_is_yielding &&
                                        best_t_cpa <= 2.5f &&
                                        cur_other_dist_sqr <= yield_trigger_dist * yield_trigger_dist &&
                                        nodes[node_a].yield_steps < max_yield_steps &&
                                        nodes[node_a].yield_cooldown_steps == 0)
                                    {
                                        if (temp_remaining_lengths[i] < 0.0f)
                                        {
                                            temp_remaining_lengths[i] = ComputeRemainingPathLength(
                                                nodes[node_a].centroid,
                                                nodes[node_a].static_waypoints,
                                                nodes[node_a].current_static_waypoint);
                                        }
                                        if (temp_remaining_lengths[best_other_slot] < 0.0f)
                                        {
                                            temp_remaining_lengths[best_other_slot] = ComputeRemainingPathLength(
                                                nodes[node_b].centroid,
                                                nodes[node_b].static_waypoints,
                                                nodes[node_b].current_static_waypoint);
                                        }
                                        float rem_a = temp_remaining_lengths[i];
                                        float rem_b = temp_remaining_lengths[best_other_slot];
                                        float diff = MathUtils::abs(rem_a - rem_b);
                                        float scale_ref = MathUtils::max(1.0f, MathUtils::max(rem_a, rem_b));

                                        if (diff > 0.05f * scale_ref)
                                        {
                                            should_yield = (rem_a > rem_b);
                                        }
                                        else if (nodes[node_a].agent_count != nodes[node_b].agent_count)
                                        {
                                            should_yield = (nodes[node_a].agent_count < nodes[node_b].agent_count);
                                        }
                                        else
                                        {
                                            should_yield = (nodes[node_a].persistent_id > nodes[node_b].persistent_id);
                                        }
                                    }

                                    if (should_yield)
                                    {
                                        float probe_dist = nodes[node_a].effective_radius + 6.0f;
                                        float right_clear = ProbeCorridorClearance(nodes[node_a].centroid, right_vec, probe_dist, nav_mesh);
                                        float left_clear = ProbeCorridorClearance(nodes[node_a].centroid, left_vec, probe_dist, nav_mesh);
                                        Float2 yield_dir = right_vec;
                                        float best_clear = right_clear;
                                        if (MathUtils::abs(right_clear - left_clear) <= 0.5f)
                                        {
                                            if (cpa_lat > 0.25f)
                                            {
                                                yield_dir = right_vec;
                                                best_clear = right_clear;
                                            }
                                            else if (cpa_lat < -0.25f)
                                            {
                                                yield_dir = left_vec;
                                                best_clear = left_clear;
                                            }
                                            else if (pair_tie_side < 0)
                                            {
                                                yield_dir = left_vec;
                                                best_clear = left_clear;
                                            }
                                        }
                                        else if (left_clear > right_clear)
                                        {
                                            yield_dir = left_vec;
                                            best_clear = left_clear;
                                        }

                                        float pull_offset = MathUtils::clamp(best_clear - 1.2f, 0.0f, nodes[node_a].effective_radius * 0.9f);
                                        Float2 hold_target = nodes[node_a].centroid + yield_dir * pull_offset;
                                        if (nav_mesh.FindWalkableTriangleForPoint(hold_target) == -1)
                                        {
                                            hold_target = nodes[node_a].centroid;
                                        }
                                        nodes[node_a].is_yielding = true;
                                        nodes[node_a].yield_steps++;
                                        nodes[node_a].yield_hold_target = hold_target;
                                        nodes[node_a].yield_right_dir = yield_dir;
                                        nodes[node_a].yield_pull_offset = pull_offset;
                                    }
                                    else
                                    {
                                        nodes[node_a].is_yielding = false;
                                        if (nodes[node_a].yield_steps >= max_yield_steps)
                                        {
                                            nodes[node_a].yield_steps = 0;
                                            nodes[node_a].yield_cooldown_steps = 120;
                                        }
                                    }
                                }
                            }
                        }
                    }

                    // Smooth per-step detour blending & active_waypoints assembly
                    Float2 ref_detour = nodes[node_a].has_locked_detour
                        ? nodes[node_a].locked_detour_point
                        : nodes[node_a].active_detour_point;
                    Float2 base_proj = ProjectPointOnSegmentClamped(
                        nodes[node_a].centroid,
                        next_static_wp,
                        ref_detour,
                        0.15f,
                        0.90f);

                    if (nodes[node_a].has_locked_detour)
                    {
                        nodes[node_a].is_yielding = false;
                        nodes[node_a].yield_steps = 0;
                        if (nodes[node_a].detour_blend <= 0.001f)
                        {
                            nodes[node_a].active_detour_point = base_proj;
                        }
                        nodes[node_a].detour_blend = MathUtils::min(1.0f, nodes[node_a].detour_blend + 0.05f);
                        Float2 step_vec = (nodes[node_a].locked_detour_point - nodes[node_a].active_detour_point) * 0.08f;
                        float step_len_sqr = step_vec.length_squared();
                        if (step_len_sqr > 0.5625f)
                        {
                            step_vec = step_vec * (0.75f / MathUtils::sqrt(step_len_sqr));
                        }
                        Float2 blended = nodes[node_a].active_detour_point + step_vec;
                        Float2 half_blended = nodes[node_a].active_detour_point + step_vec * 0.5f;
                        if (CanReachTargetCleanly(nodes[node_a].centroid, blended, nav_mesh))
                        {
                            nodes[node_a].active_detour_point = blended;
                        }
                        else if (CanReachTargetCleanly(nodes[node_a].centroid, half_blended, nav_mesh))
                        {
                            nodes[node_a].active_detour_point = half_blended;
                        }
                        else if (!CanReachTargetCleanly(nodes[node_a].centroid, nodes[node_a].active_detour_point, nav_mesh))
                        {
                            nodes[node_a].has_locked_detour = false;
                            nodes[node_a].detour_blend = 0.0f;
                            nodes[node_a].detour_replan_cooldown = 18;
                        }
                    }
                    else if (nodes[node_a].detour_blend > 0.01f)
                    {
                        nodes[node_a].detour_blend = MathUtils::max(0.0f, nodes[node_a].detour_blend - 0.035f);
                        Float2 fade_vec = (base_proj - nodes[node_a].active_detour_point) * 0.09f;
                        float fade_len_sqr = fade_vec.length_squared();
                        if (fade_len_sqr > 0.4225f)
                        {
                            fade_vec = fade_vec * (0.65f / MathUtils::sqrt(fade_len_sqr));
                        }
                        Float2 blended = nodes[node_a].active_detour_point + fade_vec;
                        if (nodes[node_a].detour_blend <= 0.05f ||
                            (blended - base_proj).length_squared() <= 0.4225f ||
                            !CanReachTargetCleanly(nodes[node_a].centroid, blended, nav_mesh))
                        {
                            nodes[node_a].detour_blend = 0.0f;
                        }
                        else
                        {
                            nodes[node_a].active_detour_point = blended;
                        }
                    }

                    bool has_detour_blend = (nodes[node_a].detour_blend > 0.01f);
                    bool need_rebuild_active_wps =
                        nodes[node_a].active_waypoints.size() == 0 ||
                        wp_start != nodes[node_a].last_string_pull_wp_start ||
                        has_detour_blend != nodes[node_a].last_string_pull_had_detour ||
                        (has_detour_blend &&
                         (nodes[node_a].active_detour_point - nodes[node_a].last_string_pull_detour).length_squared() > 0.0025f);

                    if (need_rebuild_active_wps)
                    {
                        if (has_detour_blend)
                        {
                            temp_tail_waypoints.clear();
                            temp_tail_waypoints.reserve(wp_count - wp_start);
                            for (int w = wp_start; w < wp_count; w++)
                            {
                                temp_tail_waypoints.push_back(nodes[node_a].static_waypoints[w]);
                            }
                            StringPullWaypoints(nodes[node_a].active_detour_point, temp_tail_waypoints, nav_mesh);

                            nodes[node_a].active_waypoints.clear();
                            nodes[node_a].active_waypoints.push_back(nodes[node_a].active_detour_point);
                            int tail_count = temp_tail_waypoints.size();
                            for (int w = 0; w < tail_count; w++)
                            {
                                nodes[node_a].active_waypoints.push_back(temp_tail_waypoints[w]);
                            }
                            nodes[node_a].current_active_waypoint = 0;
                        }
                        else
                        {
                            nodes[node_a].active_waypoints.clear();
                            for (int w = wp_start; w < wp_count; w++)
                            {
                                nodes[node_a].active_waypoints.push_back(nodes[node_a].static_waypoints[w]);
                            }
                            nodes[node_a].current_active_waypoint = 0;
                        }
                        nodes[node_a].last_string_pull_detour = nodes[node_a].active_detour_point;
                        nodes[node_a].last_string_pull_wp_start = wp_start;
                        nodes[node_a].last_string_pull_had_detour = has_detour_blend;
                        nodes[node_a].active_wp_triangle = -1;
                        nodes[node_a].active_next_wp_triangle = -1;
                    }

                    if (nodes[node_a].active_wp_triangle == -1 && nodes[node_a].active_waypoints.size() > 0)
                    {
                        nodes[node_a].active_wp_triangle = nav_mesh.FindWalkableTriangleForPoint(nodes[node_a].active_waypoints[0]);
                        nodes[node_a].active_next_wp_triangle = (nodes[node_a].active_waypoints.size() > 1)
                            ? nav_mesh.FindWalkableTriangleForPoint(nodes[node_a].active_waypoints[1])
                            : -1;
                    }
                }

                // Refresh cached planned velocity so later groups in this step see updated detours immediately
                Float2 updated_vel = GetPlannedGroupVelocity(nodes[node_a]);
                float updated_speed_sqr = updated_vel.length_squared();
                temp_group_planned_vel[i] = updated_vel;
                if (updated_speed_sqr > 1e-8f)
                {
                    float updated_speed = MathUtils::sqrt(updated_speed_sqr);
                    temp_group_planned_speed[i] = updated_speed;
                    temp_group_planned_dir[i] = updated_vel * (1.0f / updated_speed);
                }
                else
                {
                    temp_group_planned_speed[i] = 0.0f;
                    temp_group_planned_dir[i] = Float2(0.0f, 0.0f);
                }
            }
        }
    }

    void HierarchicalGroupCrowdSolver::PrepareGroups(
        vector<Agent> &agents,
        vector<Float2> &agent_positions,
        vector<AgentType> &agent_types,
        Pathfinding &pathfinding,
        NavMesh &nav_mesh)
    {
        current_step++;
        if (current_step > 1000000000)
        {
            current_step = 0;
            last_rebuild_step = -1000;
            int ind_count = agent_individual_until_step.size();
            for (int i = 0; i < ind_count; i++)
            {
                agent_individual_until_step[i] = 0;
            }
        }

        bool nav_mesh_changed = (!has_synced_nav_mesh || nav_mesh.hierarchical_groups_needs_sync);
        if (nav_mesh_changed)
        {
            has_synced_nav_mesh = true;
            nav_mesh.hierarchical_groups_needs_sync = false;
        }

        int agents_count = agents.size();
        bool agent_count_shrunk = (agents_count < last_agents_count);
        bool agent_count_grew = (agents_count > last_agents_count);
        bool interval_due = (current_step - last_rebuild_step >= rebuild_interval_steps);

        if (nav_mesh_changed || agents_reindexed || agent_count_shrunk || interval_due || last_agents_count == 0)
        {
            RebuildHierarchy(agents, agent_positions, agent_types, nav_mesh, nav_mesh_changed);
            agents_reindexed = false;
            last_agents_count = agents_count;
        }
        else
        {
            if (agent_count_grew)
            {
                int old_size = agent_to_active_group.size();
                agent_to_active_group.resize(agents_count);
                agent_cached_steer_target.resize(agents_count);
                agent_cached_steer_group.resize(agents_count);
                agent_cached_steer_wp.resize(agents_count);
                agent_cached_steer_step.resize(agents_count);
                agent_cached_los_blocked_count.resize(agents_count);
                agent_cached_steer_mode.resize(agents_count);
                agent_individual_until_step.resize(agents_count);
                int agent_types_count = agent_types.size();
                for (int i = old_size; i < agents_count; i++)
                {
                    agent_to_active_group[i] = -1;
                    agent_cached_steer_group[i] = -1;
                    agent_cached_steer_wp[i] = -1;
                    agent_cached_steer_step[i] = -1000;
                    agent_cached_los_blocked_count[i] = 0;
                    agent_cached_steer_mode[i] = 0;
                    agent_individual_until_step[i] = 0;
                    int type_idx = agents[i].agentTypeIndex;
                    bool is_static = (type_idx < 0 || type_idx >= agent_types_count || agent_types[type_idx].isStatic);
                    if (!is_static && (agents[i].followingPath || agents[i].destinationUpdateNeeded))
                    {
                        ungrouped_moving_indices.push_back(i);
                    }
                }
                last_agents_count = agents_count;
            }
            UpdateActiveGroupsLive(agents, agent_positions, agent_types, nav_mesh);
        }

        UpdateGroupPathsAndEncounters(agents, agent_types, pathfinding, nav_mesh, nav_mesh_changed);
    }

    bool HierarchicalGroupCrowdSolver::CalculateGroupPathVelocity(
        int agent_index,
        const Float2 &position,
        Agent &agent,
        NavMesh &nav_mesh)
    {
        if (!agent.followingPath && !agent.destinationUpdateNeeded)
        {
            return false;
        }
        if (agent_index < 0 || agent_index >= (int)agent_to_active_group.size())
        {
            return false;
        }
        int node_idx = agent_to_active_group[agent_index];
        if (node_idx < 0 || node_idx >= (int)nodes.size() || !nodes[node_idx].is_active_steering_group)
        {
            return false;
        }

        float stop_distance_sqr = MathUtils::interpolate_clamped(agent.density, 0.0f, 1.0f, 0.04f, 1.8f);
        Float2 effective_goal = nodes[node_idx].destination_snapped
            ? nodes[node_idx].resolved_destination
            : agent.destination;
        Float2 to_own_dest = effective_goal - position;
        float dist_to_dest_sqr = to_own_dest.length_squared();
        if (dist_to_dest_sqr <= stop_distance_sqr)
        {
            float own_dest_dist_sqr = (agent.destination - position).length_squared();
            bool dest_unreachable = nav_mesh.IsDestinationUnreachableOrUnwalkable(position, agent.destination);
            bool reached_own_dest =
                (own_dest_dist_sqr <= stop_distance_sqr) &&
                (own_dest_dist_sqr <= 0.01f ||
                 dest_unreachable ||
                 CanReachTargetCleanly(position, agent.destination, agent.current_triangle, -1, nav_mesh));
            bool reached_snapped_unwalkable =
                (!reached_own_dest) &&
                nodes[node_idx].destination_snapped &&
                dest_unreachable &&
                (dist_to_dest_sqr <= 0.01f ||
                 CanReachTargetCleanly(position, effective_goal, agent.current_triangle, -1, nav_mesh));

            if (reached_own_dest || reached_snapped_unwalkable)
            {
                if (agent.waypoints.size() == 0)
                {
                    agent.waypoints.push_back(effective_goal);
                }
                agent.followingPath = false;
                agent.destinationUpdateNeeded = false;
                agent.searchPathLater = false;
                agent.pathMovementFailuresCount = 0;
                agent.currentWaypointIndex = agent.waypoints.size();
                agent.pathVelocity = Float2(0.0f, 0.0f);
                agent_to_active_group[agent_index] = -1;
                return true;
            }

            agent_to_active_group[agent_index] = -1;
            ungrouped_moving_indices.push_back(agent_index);
            if (agent_index < (int)agent_individual_until_step.size())
            {
                agent_individual_until_step[agent_index] = current_step + 90;
            }
            agent.destinationUpdateNeeded = true;
            agent.followingPath = true;
            agent.searchPathLater = false;
            agent.waypoints.clear();
            agent.currentWaypointIndex = 0;
            agent.pathVelocity = SafeNormalize(agent.destination - position);
            return true;
        }

        // Pending first path: keep agent alive without letting FollowPath clear followingPath
        if (!nodes[node_idx].has_valid_path)
        {
            if (nodes[node_idx].path_failed)
            {
                if (agent.followingPath &&
                    !agent.searchPathLater &&
                    (agent.waypoints.size() == 0 ||
                     agent.currentWaypointIndex < 0 ||
                     agent.currentWaypointIndex >= (int)agent.waypoints.size()))
                {
                    agent.destinationUpdateNeeded = true;
                }
                return false;
            }
            agent.followingPath = true;
            if (agent.pathVelocity.length_squared() <= 0.04f)
            {
                agent.pathVelocity = SafeNormalize(to_own_dest) * 0.5f;
            }
            return true;
        }

        int wp_count = nodes[node_idx].active_waypoints.size();
        int wp_idx = nodes[node_idx].current_active_waypoint;
        if (wp_count == 0 || wp_idx < 0 || wp_idx >= wp_count)
        {
            if (agent.followingPath &&
                !agent.searchPathLater &&
                (agent.waypoints.size() == 0 ||
                 agent.currentWaypointIndex < 0 ||
                 agent.currentWaypointIndex >= (int)agent.waypoints.size()))
            {
                agent.destinationUpdateNeeded = true;
            }
            return false;
        }

        Float2 base_wp = nodes[node_idx].active_waypoints[wp_idx];
        bool is_detour_wp = (wp_idx == 0 && (nodes[node_idx].has_locked_detour || nodes[node_idx].detour_blend > 0.01f));
        bool has_detour_active = (nodes[node_idx].has_locked_detour || nodes[node_idx].detour_blend > 0.01f);

        // Immediate close direct approach (O(1), no raycast)
        if (dist_to_dest_sqr <= 9.0f)
        {
            if ((int)agent.waypoints.size() != 1)
            {
                agent.waypoints.resize(1);
            }
            agent.waypoints[0] = effective_goal;
            agent.currentWaypointIndex = 0;
            agent.pathVelocity = SafeNormalize(to_own_dest);
            return true;
        }

        // Tight-corridor yielding: hug right wall lane with gentle forward creep (never full stop)
        if (nodes[node_idx].is_yielding)
        {
            Float2 fwd_dir = SafeNormalize(base_wp - position);
            Float2 right_dir = nodes[node_idx].yield_right_dir;
            float lat = (position - nodes[node_idx].centroid).dot(right_dir);
            Float2 desired_yield_dir = fwd_dir * 0.55f;
            if (lat < nodes[node_idx].yield_pull_offset - 0.5f)
            {
                desired_yield_dir = SafeNormalize(fwd_dir * 0.35f + right_dir * 0.85f) * 0.65f;
            }
            agent.pathVelocity = SmoothPathDirection(agent.pathVelocity, desired_yield_dir, agent.wall_contact_steps);
            if (agent.waypoints.size() > 0)
            {
                agent.waypoints.clear();
            }
            agent.currentWaypointIndex = 0;
            return true;
        }

        int persistent_id = nodes[node_idx].persistent_id;
        int max_steer_cache_steps = has_detour_active ? 6 : 14;
        int wp_cache_key =
            nodes[node_idx].current_static_waypoint * 256 +
            wp_count * 16 +
            wp_idx +
            (has_detour_active ? 65536 : 0);
        int cache_size = agent_cached_steer_group.size();
        bool cache_matches = false;
        bool same_phase_refresh = false;
        if (agent_index < cache_size)
        {
            int cached_g = agent_cached_steer_group[agent_index];
            bool group_matches =
                (cached_g == persistent_id) ||
                (!has_detour_active &&
                 nodes[node_idx].inherited_from_persistent_id != -1 &&
                 cached_g == nodes[node_idx].inherited_from_persistent_id);
            if (group_matches && agent_cached_steer_wp[agent_index] == wp_cache_key)
            {
                same_phase_refresh = true;
                if (agent.wall_contact_steps < 2 &&
                    (current_step - agent_cached_steer_step[agent_index]) < max_steer_cache_steps)
                {
                    cache_matches = true;
                }
            }
        }

        bool on_final_shared_leg =
            (wp_idx == wp_count - 1) &&
            (nodes[node_idx].destination_snapped || (agent.destination - base_wp).length_squared() <= 0.25f) &&
            (dist_to_dest_sqr <= 25.0f * 25.0f);

        // Reuse cached per-agent steering target before running any visibility raycasts
        if (cache_matches)
        {
            unsigned char mode = agent_cached_steer_mode[agent_index];
            Float2 cached_target = agent_cached_steer_target[agent_index];
            if (mode == 1)
            {
                bool goal_matches = ((cached_target - effective_goal).length_squared() <= 0.01f);
                if (!nodes[node_idx].destination_snapped)
                {
                    goal_matches = ((cached_target - agent.destination).length_squared() <= 0.01f);
                }
                if (goal_matches)
                {
                    if ((int)agent.waypoints.size() != 1)
                    {
                        agent.waypoints.resize(1);
                    }
                    agent.waypoints[0] = cached_target;
                    agent.currentWaypointIndex = 0;
                    agent.pathVelocity = SafeNormalize(cached_target - position);
                    return true;
                }
            }
            else
            {
                float dist_to_base_sqr = (base_wp - position).length_squared();
                bool close_to_detour_wp = is_detour_wp && dist_to_base_sqr <= 4.0f;
                bool close_to_corner_wp = (mode == 0) && (wp_idx + 1 < wp_count) && dist_to_base_sqr <= 1.44f;
                Float2 to_cached = cached_target - position;
                if (!close_to_detour_wp && !close_to_corner_wp && to_cached.length_squared() > 2.25f)
                {
                    if (on_final_shared_leg)
                    {
                        if ((int)agent.waypoints.size() != 1)
                        {
                            agent.waypoints.resize(1);
                        }
                        agent.waypoints[0] = effective_goal;
                    }
                    else
                    {
                        if (agent.waypoints.size() > 0)
                        {
                            agent.waypoints.clear();
                        }
                    }
                    agent.currentWaypointIndex = 0;
                    agent.pathVelocity = SmoothPathDirection(agent.pathVelocity, SafeNormalize(to_cached), agent.wall_contact_steps);
                    return true;
                }
            }
        }

        int base_wp_tri = -1;
        int next_wp_tri = -1;
        if (wp_idx == 0)
        {
            base_wp_tri = nodes[node_idx].active_wp_triangle;
            next_wp_tri = nodes[node_idx].active_next_wp_triangle;
        }
        else if (wp_idx == 1)
        {
            base_wp_tri = nodes[node_idx].active_next_wp_triangle;
        }

        bool used_corner_lookahead = false;
        // Per-agent corner lookahead so front agents smoothly turn corners without waiting for centroid
        if (wp_idx + 1 < wp_count)
        {
            Float2 next_wp = nodes[node_idx].active_waypoints[wp_idx + 1];
            float dist_to_base_sqr = (base_wp - position).length_squared();
            if (is_detour_wp)
            {
                Float2 seg_after = next_wp - base_wp;
                float passed = (position - base_wp).dot(seg_after);
                if (dist_to_base_sqr <= 4.0f ||
                    (passed > 0.0f && CanReachTargetCleanly(position, next_wp, agent.current_triangle, next_wp_tri, nav_mesh)))
                {
                    wp_idx++;
                    base_wp = next_wp;
                    base_wp_tri = next_wp_tri;
                    used_corner_lookahead = true;
                }
            }
            else if (dist_to_base_sqr <= 1.44f ||
                     (dist_to_base_sqr <= 64.0f && CanReachTargetCleanly(position, next_wp, agent.current_triangle, next_wp_tri, nav_mesh)))
            {
                wp_idx++;
                base_wp = next_wp;
                base_wp_tri = next_wp_tri;
                used_corner_lookahead = true;
            }
        }

        // Direct final approach when close to own destination (cached above)
        if (dist_to_dest_sqr <= 64.0f)
        {
            if (CanReachTargetCleanly(position, effective_goal, agent.current_triangle, -1, nav_mesh))
            {
                if ((int)agent.waypoints.size() != 1)
                {
                    agent.waypoints.resize(1);
                }
                agent.waypoints[0] = effective_goal;
                agent.currentWaypointIndex = 0;
                agent.pathVelocity = SafeNormalize(to_own_dest);
                if (agent_index < cache_size)
                {
                    agent_cached_steer_target[agent_index] = effective_goal;
                    agent_cached_steer_group[agent_index] = persistent_id;
                    agent_cached_steer_wp[agent_index] = wp_cache_key;
                    agent_cached_steer_step[agent_index] = same_phase_refresh
                        ? current_step
                        : (current_step - (agent_index % max_steer_cache_steps));
                    agent_cached_steer_mode[agent_index] = 1;
                }
                return true;
            }
        }

        // Fan out to personal destination on the final group leg (cached above)
        if (wp_idx == wp_count - 1 &&
            !nodes[node_idx].destination_snapped &&
            (agent.destination - base_wp).length_squared() > 0.25f)
        {
            if (CanReachTargetCleanly(position, agent.destination, agent.current_triangle, -1, nav_mesh))
            {
                if ((int)agent.waypoints.size() != 1)
                {
                    agent.waypoints.resize(1);
                }
                agent.waypoints[0] = agent.destination;
                agent.currentWaypointIndex = 0;
                agent.pathVelocity = SafeNormalize(to_own_dest);
                if (agent_index < cache_size)
                {
                    agent_cached_steer_target[agent_index] = agent.destination;
                    agent_cached_steer_group[agent_index] = persistent_id;
                    agent_cached_steer_wp[agent_index] = wp_cache_key;
                    agent_cached_steer_step[agent_index] = same_phase_refresh
                        ? current_step
                        : (current_step - (agent_index % max_steer_cache_steps));
                    agent_cached_steer_mode[agent_index] = 1;
                }
                return true;
            }
            else if (nav_mesh.FindWalkableTriangleForPoint(agent.destination) != -1)
            {
                agent_to_active_group[agent_index] = -1;
                ungrouped_moving_indices.push_back(agent_index);
                if (agent_index < (int)agent_individual_until_step.size())
                {
                    agent_individual_until_step[agent_index] = current_step + 90;
                }
                agent.destinationUpdateNeeded = true;
                agent.followingPath = true;
                if (agent.waypoints.size() > 0)
                {
                    agent.waypoints.clear();
                }
                agent.currentWaypointIndex = 0;
                agent.pathVelocity = SafeNormalize(base_wp - position);
                return true;
            }
        }

        on_final_shared_leg =
            (wp_idx == wp_count - 1) &&
            (nodes[node_idx].destination_snapped || (agent.destination - base_wp).length_squared() <= 0.25f) &&
            (dist_to_dest_sqr <= 25.0f * 25.0f);

        Float2 seg_dir = SafeNormalize(base_wp - nodes[node_idx].centroid);
        if (seg_dir.x == 0.0f && seg_dir.y == 0.0f)
        {
            seg_dir = SafeNormalize(base_wp - position);
        }

        // Broad-front lateral lane offset so wide crowds do not pinch onto a single point
        Float2 steer_target = base_wp;
        bool target_reachable = false;
        if (wp_idx < wp_count - 1)
        {
            Float2 perp = Float2(-seg_dir.y, seg_dir.x);
            float raw_lat = (position - nodes[node_idx].centroid).dot(perp);
            float max_lat = nodes[node_idx].effective_radius * 0.55f;
            float clamped_lat = MathUtils::clamp(raw_lat, -max_lat, max_lat);

            if (MathUtils::abs(clamped_lat) > 1.5f)
            {
                Float2 lane_candidate = base_wp + perp * clamped_lat;
                if (CanReachTargetCleanly(position, lane_candidate, agent.current_triangle, base_wp_tri, nav_mesh))
                {
                    steer_target = lane_candidate;
                    target_reachable = true;
                }
            }
        }

        // Corner-trailing rescue before detaching stragglers to individual A*
        if (!target_reachable)
        {
            if (CanReachTargetCleanly(position, base_wp, agent.current_triangle, base_wp_tri, nav_mesh))
            {
                steer_target = base_wp;
                target_reachable = true;
            }
        }
        if (!target_reachable && wp_idx == 0 && nodes[node_idx].current_static_waypoint > 0)
        {
            int prev_idx = nodes[node_idx].current_static_waypoint - 1;
            if (prev_idx >= 0 && prev_idx < (int)nodes[node_idx].static_waypoints.size())
            {
                Float2 prev_wp = nodes[node_idx].static_waypoints[prev_idx];
                if (CanReachTargetCleanly(position, prev_wp, agent.current_triangle, -1, nav_mesh))
                {
                    steer_target = prev_wp;
                    target_reachable = true;
                }
            }
        }

        if (!target_reachable)
        {
            bool should_detach = true;
            if (agent_index < (int)agent_cached_los_blocked_count.size())
            {
                agent_cached_los_blocked_count[agent_index]++;
                should_detach = (agent_cached_los_blocked_count[agent_index] >= 3);
            }
            if (should_detach)
            {
                agent_to_active_group[agent_index] = -1;
                ungrouped_moving_indices.push_back(agent_index);
                if (agent_index < cache_size)
                {
                    agent_cached_steer_group[agent_index] = -1;
                }
                if (agent_index < (int)agent_individual_until_step.size())
                {
                    agent_individual_until_step[agent_index] = current_step + 90;
                }
                agent.destinationUpdateNeeded = true;
                agent.followingPath = true;
            }
            else if (agent_index < cache_size)
            {
                agent_cached_steer_target[agent_index] = base_wp;
                agent_cached_steer_group[agent_index] = persistent_id;
                agent_cached_steer_wp[agent_index] = wp_cache_key;
                agent_cached_steer_step[agent_index] = current_step - (max_steer_cache_steps - 4);
                agent_cached_steer_mode[agent_index] = used_corner_lookahead ? 2 : 0;
            }
            if (agent.waypoints.size() > 0)
            {
                agent.waypoints.clear();
            }
            agent.currentWaypointIndex = 0;
            agent.pathVelocity = SafeNormalize(base_wp - position);
            return true;
        }
        else if (agent_index < (int)agent_cached_los_blocked_count.size())
        {
            agent_cached_los_blocked_count[agent_index] = 0;
        }

        if (agent_index < cache_size)
        {
            agent_cached_steer_target[agent_index] = steer_target;
            agent_cached_steer_group[agent_index] = persistent_id;
            agent_cached_steer_wp[agent_index] = wp_cache_key;
            agent_cached_steer_step[agent_index] = same_phase_refresh
                ? current_step
                : (current_step - (agent_index % max_steer_cache_steps));
            agent_cached_steer_mode[agent_index] = used_corner_lookahead ? 2 : 0;
        }

        if (on_final_shared_leg)
        {
            if ((int)agent.waypoints.size() != 1)
            {
                agent.waypoints.resize(1);
            }
            agent.waypoints[0] = effective_goal;
        }
        else
        {
            if (agent.waypoints.size() > 0)
            {
                agent.waypoints.clear();
            }
        }
        agent.currentWaypointIndex = 0;
        agent.pathVelocity = SmoothPathDirection(agent.pathVelocity, SafeNormalize(steer_target - position), agent.wall_contact_steps);
        return true;
    }
}
