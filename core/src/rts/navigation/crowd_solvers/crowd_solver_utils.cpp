#include "crowd_solver_utils.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    bool CrowdSolverUtils::IsMonotonicCompactionMask(const vector<int> &new_indices)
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

    void CrowdSolverUtils::CompactFloatVector(vector<float> &values, const vector<int> &new_indices)
    {
        int old_count = new_indices.size();
        int values_size = values.size();
        int limit = values_size < old_count ? values_size : old_count;
        int new_size = 0;
        for (int i = 0; i < limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                values[mapped] = values[i];
                new_size = mapped + 1;
            }
        }
        values.resize(new_size);
    }

    void CrowdSolverUtils::CompactIntVector(vector<int> &values, const vector<int> &new_indices)
    {
        int old_count = new_indices.size();
        int values_size = values.size();
        int limit = values_size < old_count ? values_size : old_count;
        int new_size = 0;
        for (int i = 0; i < limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                values[mapped] = values[i];
                new_size = mapped + 1;
            }
        }
        values.resize(new_size);
    }

    void CrowdSolverUtils::CompactByteVector(vector<unsigned char> &values, const vector<int> &new_indices)
    {
        int old_count = new_indices.size();
        int values_size = values.size();
        int limit = values_size < old_count ? values_size : old_count;
        int new_size = 0;
        for (int i = 0; i < limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                values[mapped] = values[i];
                new_size = mapped + 1;
            }
        }
        values.resize(new_size);
    }

    bool CrowdSolverUtils::CanReachPointCleanly(const Float2 &position, const Float2 &target, NavMesh &nav_mesh)
    {
        Float2 to_target = target - position;
        float to_target_len_sqr = to_target.length_squared();
        Float2 pulled_target = target;
        if (to_target_len_sqr > 0.01f)
        {
            float to_target_len = MathUtils::sqrt(to_target_len_sqr);
            float pull_distance = MathUtils::min(0.05f, to_target_len * 0.25f);
            pulled_target = target - to_target * (pull_distance / to_target_len);
        }
        return nav_mesh.CanPointsBeReachedInStraightLine(position, pulled_target);
    }

    void CrowdSolverUtils::CommitAgentStepWithWallSlide(
        Agent &agent,
        const Float2 &current_position,
        Float2 new_position,
        float speed_delta_time,
        bool extra_wall_contact,
        NavMesh &nav_mesh,
        Float2 &out_realized,
        Float2 &out_velocity_sample)
    {
        GetNearestWalkablePositionResult res = nav_mesh.TryMoveToWalkableAreaCached(new_position, agent.current_triangle);
        if (res.wasMoved)
        {
            new_position = res.position;
            agent.wall_contact_steps++;
        }
        else if (extra_wall_contact)
        {
            agent.wall_contact_steps++;
        }
        else
        {
            agent.wall_contact_steps = 0;
        }

        Float2 realized = new_position - current_position;
        Float2 velocity_sample = realized;
        float max_step_sqr = speed_delta_time * speed_delta_time;
        if (speed_delta_time > 0.0f && velocity_sample.length_squared() > max_step_sqr)
        {
            velocity_sample = velocity_sample.normalized() * speed_delta_time;
        }

        if (res.wasMoved && speed_delta_time > 0.0f && realized.length_squared() > max_step_sqr)
        {
            Float2 clamped_step = realized.normalized() * speed_delta_time;
            Float2 clamped_pos = current_position + clamped_step;
            bool clamped_walkable = nav_mesh.worldBounds.IsInside(clamped_pos) &&
                                    nav_mesh.FindUnwalkableTriangleForPoint(clamped_pos) == -1;
            if (clamped_walkable)
            {
                realized = clamped_step;
                agent.current_triangle = nav_mesh.FindWalkableTriangleForPoint(clamped_pos);
            }
            else
            {
                bool current_walkable = nav_mesh.worldBounds.IsInside(current_position) &&
                                        nav_mesh.FindUnwalkableTriangleForPoint(current_position) == -1;
                if (!current_walkable)
                {
                    realized = clamped_step;
                    agent.current_triangle = -1;
                }
                else
                {
                    Float2 slide_probe = current_position + clamped_step * 0.45f;
                    GetNearestWalkablePositionResult slide_res = nav_mesh.TryMoveToWalkableAreaCached(slide_probe, agent.current_triangle);
                    Float2 slide_step = slide_res.position - current_position;
                    bool slide_valid =
                        slide_step.length_squared() <= max_step_sqr &&
                        nav_mesh.worldBounds.IsInside(slide_res.position) &&
                        nav_mesh.FindUnwalkableTriangleForPoint(slide_res.position) == -1;
                    if (slide_valid)
                    {
                        realized = slide_step;
                        velocity_sample = slide_step;
                    }
                    else
                    {
                        realized = Float2(0.0f, 0.0f);
                        velocity_sample = Float2(0.0f, 0.0f);
                        agent.current_triangle = nav_mesh.FindWalkableTriangleForPoint(current_position);
                    }
                }
            }
        }

        out_realized = realized;
        out_velocity_sample = velocity_sample;
    }

    bool CrowdSolverUtils::UpdateCrowdArrivalTimer(
        Agent &agent,
        const Float2 &agent_position,
        const Float2 &realized_or_velocity,
        float speed_delta_time,
        float delta_time,
        bool blocked_by_arrived,
        bool flow_goal_direct,
        NavMesh &nav_mesh,
        float &crowd_arrive_time)
    {
        if (agent.followingPath && !agent.destinationUpdateNeeded)
        {
            float forward_disp = realized_or_velocity.x * agent.pathVelocity.x + realized_or_velocity.y * agent.pathVelocity.y;
            if (blocked_by_arrived && forward_disp < 0.35f * speed_delta_time)
            {
                crowd_arrive_time += delta_time;
                if (crowd_arrive_time >= 0.22f)
                {
                    int wp_count = agent.waypoints.size();
                    Float2 last_wp = (wp_count > 0) ? agent.waypoints[wp_count - 1] : agent.destination;
                    bool last_wp_is_goal =
                        (wp_count > 0) &&
                        (((last_wp - agent.destination).length_squared() <= 1.0f) ||
                         nav_mesh.IsDestinationUnreachableOrUnwalkable(agent_position, agent.destination));
                    bool can_reach_last_wp = false;
                    if (last_wp_is_goal)
                    {
                        can_reach_last_wp = CanReachPointCleanly(agent_position, last_wp, nav_mesh);
                    }

                    bool arrived = false;
                    if ((last_wp_is_goal && can_reach_last_wp) || flow_goal_direct)
                    {
                        agent.followingPath = false;
                        agent.destinationUpdateNeeded = false;
                        agent.searchPathLater = false;
                        agent.currentWaypointIndex = wp_count;
                        agent.pathVelocity = Float2(0.0f, 0.0f);
                        agent.pathMovementFailuresCount = 0;
                        arrived = true;
                    }
                    else if (!last_wp_is_goal)
                    {
                        agent.destinationUpdateNeeded = true;
                    }
                    crowd_arrive_time = 0.0f;
                    return arrived;
                }
            }
            else
            {
                crowd_arrive_time = MathUtils::max(0.0f, crowd_arrive_time - 2.0f * delta_time);
            }
        }
        else
        {
            crowd_arrive_time = 0.0f;
        }
        return false;
    }
}
