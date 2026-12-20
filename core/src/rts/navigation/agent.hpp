#ifndef RTS_AGENT_HPP
#define RTS_AGENT_HPP

#include "rts/math/float2.hpp"
#include <vector>

using namespace std;

namespace rts
{
    struct Agent
    {
        int unitIndex;
        int agentTypeIndex;
        float speed;
        Float2 destination;
        vector<Float2> waypoints;
        int currentWaypointIndex;
        bool followingPath;
        bool searchPathLater;
        bool destinationUpdateNeeded;
        Float2 pathVelocity;
        Float2 localAvoidanceVelocity;
        float powerFactorSum;
        Float2 finalVelocity;
        float remainingPathDistance;
        int pathMovementFailuresCount;
        int wall_contact_steps;
        int corner_repath_cooldown;
        int waypoint_lookahead_cooldown;
        float density;
        bool externalSpeedFlag;
        int current_triangle;
    };
}

#endif
