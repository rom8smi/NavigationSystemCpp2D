#ifndef RTS_CROWD_SOLVER_UTILS_HPP
#define RTS_CROWD_SOLVER_UTILS_HPP

#include "rts/math/float2.hpp"
#include <vector>
#include "../agent.hpp"
#include "../nav_mesh.hpp"

using namespace std;

namespace rts
{
    struct CrowdSolverUtils
    {
        static bool IsMonotonicCompactionMask(const vector<int> &new_indices);
        static void CompactFloatVector(vector<float> &values, const vector<int> &new_indices);
        static void CompactIntVector(vector<int> &values, const vector<int> &new_indices);
        static void CompactByteVector(vector<unsigned char> &values, const vector<int> &new_indices);
        static bool CanReachPointCleanly(const Float2 &position, const Float2 &target, NavMesh &nav_mesh);
        static void CommitAgentStepWithWallSlide(
            Agent &agent,
            const Float2 &current_position,
            Float2 new_position,
            float speed_delta_time,
            bool extra_wall_contact,
            NavMesh &nav_mesh,
            Float2 &out_realized,
            Float2 &out_velocity_sample);
        static bool UpdateCrowdArrivalTimer(
            Agent &agent,
            const Float2 &agent_position,
            const Float2 &realized_or_velocity,
            float speed_delta_time,
            float delta_time,
            bool blocked_by_arrived,
            bool flow_goal_direct,
            NavMesh &nav_mesh,
            float &crowd_arrive_time);
    };
}

#endif
