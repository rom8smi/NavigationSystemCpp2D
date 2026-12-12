#include "agents_mover.hpp"
#include "path_utils.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    rts::AgentsMover::AgentsMover()
    {
        epsilon = 0.001f;
        findPathsIndex = 0;
        maxRepathsCount = 25;
        velocitySmoothingMin = 0.8f;
        velocitySmoothingMax = 0.97f;
        localAvoidancePowerFactor = 5;
        maxLocalAvoidanceNeighbours = 10;
        grid_cell_size = 1.0f;
        grid_inverse_cell_size = 1.0f;
        grid_bucket_mask = 0;
        force_walkable_check_next_step = true;
    }

    void AgentsMover::MoveAgents(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        float largestAgentRadius,
        NavMesh &navMesh,
        Pathfinding &pathfinding,
        float deltaTime)
    {
        Repath(agents, agentPositions, pathfinding, navMesh);
        CalculatePathVelocities(agents, agentPositions, navMesh);

        if (agents.size() < 3)
        {
            CalculateVelocitiesDirect(agents, agentPositions, agentTypes, navMesh, deltaTime);
        }
        else
        {
            BuildSpatialGrid(agentPositions, largestAgentRadius);
            CalculateVelocitiesWithSpatialGrid(agents, agentPositions, agentTypes, navMesh, deltaTime);
        }
    }

    void AgentsMover::CalculatePathVelocities(vector<Agent> &agents, vector<Float2> &agentPositions, NavMesh &navMesh)
    {
        int agents_count = agents.size();
        for (int i = 0; i < agents_count; i++)
        {
            agents[i].pathVelocity = FollowPath(agentPositions[i], agents[i], navMesh);
        }
    }

    int AgentsMover::HashGridCell(int cell_x, int cell_y, int bucket_mask)
    {
        unsigned int h = ((unsigned int)cell_x * 73856093u) ^ ((unsigned int)cell_y * 19349663u);
        return (int)(h & (unsigned int)bucket_mask);
    }

    void AgentsMover::BuildSpatialGrid(
        vector<Float2> &agentPositions,
        float largestAgentRadius)
    {
        int agents_count = agentPositions.size();
        grid_cell_size = 2.0f * largestAgentRadius;
        if (grid_cell_size < 0.001f)
        {
            grid_cell_size = 1.0f;
        }
        grid_inverse_cell_size = 1.0f / grid_cell_size;

        if (agents_count < 2)
        {
            return;
        }

        int target_buckets = 256;
        while (target_buckets < agents_count * 2)
        {
            target_buckets = target_buckets * 2;
        }

        if ((int)grid_cell_heads.size() < target_buckets)
        {
            grid_cell_heads.resize(target_buckets);
            for (int i = 0; i < target_buckets; i++)
            {
                grid_cell_heads[i] = -1;
            }
            grid_touched_buckets.clear();
        }
        else
        {
            int touched_count = grid_touched_buckets.size();
            for (int i = 0; i < touched_count; i++)
            {
                grid_cell_heads[grid_touched_buckets[i]] = -1;
            }
            grid_touched_buckets.clear();
        }

        grid_bucket_mask = (int)grid_cell_heads.size() - 1;

        grid_agent_next.resize(agents_count);
        grid_agent_cell_x.resize(agents_count);
        grid_agent_cell_y.resize(agents_count);

        for (int i = 0; i < agents_count; i++)
        {
            int cell_x = MathUtils::floor(agentPositions[i].x * grid_inverse_cell_size);
            int cell_y = MathUtils::floor(agentPositions[i].y * grid_inverse_cell_size);
            grid_agent_cell_x[i] = cell_x;
            grid_agent_cell_y[i] = cell_y;

            int bucket = HashGridCell(cell_x, cell_y, grid_bucket_mask);
            if (grid_cell_heads[bucket] == -1)
            {
                grid_touched_buckets.push_back(bucket);
            }
            grid_agent_next[i] = grid_cell_heads[bucket];
            grid_cell_heads[bucket] = i;
        }
    }

    void AgentsMover::AccumulateAvoidancePair(
        int first_agent_index,
        int second_agent_index,
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes)
    {
        int first_agent_type = agents[first_agent_index].agentTypeIndex;
        int second_agent_type = agents[second_agent_index].agentTypeIndex;
        bool is_static_first = agentTypes[first_agent_type].isStatic;
        bool is_static_second = agentTypes[second_agent_type].isStatic;

        if (is_static_first && is_static_second)
        {
            return;
        }

        float radii_sum = agentTypes[first_agent_type].radius + agentTypes[second_agent_type].radius;
        float radii_sum_square = radii_sum * radii_sum;

        Float2 relative = agentPositions[first_agent_index] - agentPositions[second_agent_index];
        float distance_square = relative.length_squared();

        if (distance_square < epsilon)
        {
            distance_square = epsilon;
        }

        float normalized_distance_square = distance_square / radii_sum_square;
        if (normalized_distance_square < 1.0f)
        {
            float inverse_distance = 1.0f / MathUtils::sqrt(distance_square);
            Float2 relative_normalized = Float2(relative.x * inverse_distance, relative.y * inverse_distance);

            bool first_uses_soft = agentTypes[second_agent_type].softLocalAvoidance;
            bool second_uses_soft = agentTypes[first_agent_type].softLocalAvoidance;

            float inverse_power_factor = 0.0f;
            if ((!is_static_first && !first_uses_soft) || (!is_static_second && !second_uses_soft))
            {
                float power_factor = 1.0f;
                for (int l = 0; l < localAvoidancePowerFactor; l++)
                {
                    power_factor *= normalized_distance_square;
                }
                inverse_power_factor = 1.0f / power_factor;
            }

            if (!is_static_first)
            {
                if (first_uses_soft)
                {
                    soft_avoidance_velocities[first_agent_index] += relative_normalized;
                    has_soft_avoidance[first_agent_index] = true;
                }
                else
                {
                    agents[first_agent_index].localAvoidanceVelocity += relative_normalized * inverse_power_factor;
                    agents[first_agent_index].powerFactorSum += inverse_power_factor;
                }
            }

            if (!is_static_second)
            {
                Float2 opposite_normalized = Float2(-relative_normalized.x, -relative_normalized.y);
                if (second_uses_soft)
                {
                    soft_avoidance_velocities[second_agent_index] += opposite_normalized;
                    has_soft_avoidance[second_agent_index] = true;
                }
                else
                {
                    agents[second_agent_index].localAvoidanceVelocity += opposite_normalized * inverse_power_factor;
                    agents[second_agent_index].powerFactorSum += inverse_power_factor;
                }
            }
        }
    }

    void AgentsMover::ScanForwardCellForAvoidance(
        int first_agent_index,
        int target_cell_x,
        int target_cell_y,
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes)
    {
        int bucket = HashGridCell(target_cell_x, target_cell_y, grid_bucket_mask);
        int second_agent_index = grid_cell_heads[bucket];

        while (second_agent_index != -1)
        {
            if (grid_agent_cell_x[second_agent_index] == target_cell_x &&
                grid_agent_cell_y[second_agent_index] == target_cell_y)
            {
                AccumulateAvoidancePair(first_agent_index, second_agent_index, agents, agentPositions, agentTypes);
            }

            second_agent_index = grid_agent_next[second_agent_index];
        }
    }

    void AgentsMover::FinalizeAgentVelocities(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime)
    {
        int agents_count = agents.size();
        for (int i = 0; i < agents_count; i++)
        {
            if (has_soft_avoidance[i])
            {
                Float2 soft_velocity = soft_avoidance_velocities[i];
                soft_velocity.normalize();
                soft_velocity = soft_velocity * (agents[i].pathVelocity.length() * 0.8f);
                agents[i].localAvoidanceVelocity += soft_velocity;
            }

            int agent_type_index = agents[i].agentTypeIndex;
            if (!agentTypes[agent_type_index].isStatic)
            {
                CalculateFinalVelocities(agents, agentPositions, navMesh, deltaTime, i);
            }
        }

        force_walkable_check_next_step = false;
    }

    void AgentsMover::CalculateVelocitiesDirect(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime)
    {
        int agents_count = agents.size();
        soft_avoidance_velocities.resize(agents_count);
        has_soft_avoidance.resize(agents_count);

        for (int i = 0; i < agents_count; i++)
        {
            agents[i].localAvoidanceVelocity = Float2(0.0f, 0.0f);
            agents[i].powerFactorSum = 0.0f;
            soft_avoidance_velocities[i] = Float2(0.0f, 0.0f);
            has_soft_avoidance[i] = false;
        }

        for (int i = 0; i < agents_count; i++)
        {
            for (int j = i + 1; j < agents_count; j++)
            {
                AccumulateAvoidancePair(i, j, agents, agentPositions, agentTypes);
            }
        }

        FinalizeAgentVelocities(agents, agentPositions, agentTypes, navMesh, deltaTime);
    }

    void AgentsMover::CalculateVelocitiesWithSpatialGrid(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime)
    {
        int agents_count = agents.size();
        soft_avoidance_velocities.resize(agents_count);
        has_soft_avoidance.resize(agents_count);

        for (int i = 0; i < agents_count; i++)
        {
            agents[i].localAvoidanceVelocity = Float2(0.0f, 0.0f);
            agents[i].powerFactorSum = 0.0f;
            soft_avoidance_velocities[i] = Float2(0.0f, 0.0f);
            has_soft_avoidance[i] = false;
        }

        if (agents_count >= 2)
        {
            for (int i = 0; i < agents_count; i++)
            {
                int cell_x = grid_agent_cell_x[i];
                int cell_y = grid_agent_cell_y[i];

                // 1. Same cell (visit j > i only)
                int same_cell_bucket = HashGridCell(cell_x, cell_y, grid_bucket_mask);
                int j = grid_cell_heads[same_cell_bucket];
                while (j != -1)
                {
                    if (j > i && grid_agent_cell_x[j] == cell_x && grid_agent_cell_y[j] == cell_y)
                    {
                        AccumulateAvoidancePair(i, j, agents, agentPositions, agentTypes);
                    }
                    j = grid_agent_next[j];
                }

                // 2. Right cell (+1, 0)
                ScanForwardCellForAvoidance(i, cell_x + 1, cell_y, agents, agentPositions, agentTypes);
                // 3. Top-left cell (-1, +1)
                ScanForwardCellForAvoidance(i, cell_x - 1, cell_y + 1, agents, agentPositions, agentTypes);
                // 4. Top cell (0, +1)
                ScanForwardCellForAvoidance(i, cell_x, cell_y + 1, agents, agentPositions, agentTypes);
                // 5. Top-right cell (+1, +1)
                ScanForwardCellForAvoidance(i, cell_x + 1, cell_y + 1, agents, agentPositions, agentTypes);
            }
        }

        FinalizeAgentVelocities(agents, agentPositions, agentTypes, navMesh, deltaTime);
    }

    void AgentsMover::CalculateFinalVelocities(vector<Agent> &agents, vector<Float2> &agentPositions, NavMesh &navMesh, float deltaTime, int i)
    {
        float previousDensity = agents[i].density;
        float density = 1.0f - MathUtils::clamp01(1.0f / agents[i].powerFactorSum);
        density = 0.9f * previousDensity + 0.1f * density;
        agents[i].density = density;

        Float2 finalVelocity = agents[i].finalVelocity;
        float currentVelocitySmoothingFactor = MathUtils::interpolate_clamped(density, 0.0f, 1.0f, velocitySmoothingMin, velocitySmoothingMax);
        float speedDeltaTime = agents[i].speed * deltaTime;
        Float2 desired_velocity = agents[i].pathVelocity + agents[i].localAvoidanceVelocity;

        if (desired_velocity.length_squared() == 0.0f)
        {
            finalVelocity = finalVelocity * currentVelocitySmoothingFactor;
            if (finalVelocity.length_squared() < 1e-8f)
            {
                finalVelocity = Float2(0.0f, 0.0f);
                if (!force_walkable_check_next_step)
                {
                    agents[i].finalVelocity = Float2(0.0f, 0.0f);
                    return;
                }
            }
        }
        else
        {
            finalVelocity = finalVelocity * currentVelocitySmoothingFactor +
                            desired_velocity.normalized() * (1.0f - currentVelocitySmoothingFactor) * speedDeltaTime;
        }

        Float2 currentPosition = agentPositions[i];
        Float2 newPosition = currentPosition + finalVelocity;
        GetNearestWalkablePositionResult getNearestWalkablePositionResult = navMesh.TryMoveToWalkableArea(newPosition);

        if (getNearestWalkablePositionResult.wasMoved)
        {
            newPosition = getNearestWalkablePositionResult.position;
            finalVelocity = newPosition - currentPosition;

            if (finalVelocity.length_squared() > speedDeltaTime * speedDeltaTime)
            {
                finalVelocity = finalVelocity.normalized() * speedDeltaTime;
            }
        }

        agents[i].finalVelocity = finalVelocity;
        agentPositions[i] += finalVelocity;
    }

    void AgentsMover::Repath(vector<Agent> &agents, vector<Float2> &agentPositions, Pathfinding &pathfinding, NavMesh &navMesh)
    {
        int repathsCount = 0;

        int agents_count = agents.size();
        for (int i = 0; i < agents_count; i++)
        {
            findPathsIndex++;
            if (findPathsIndex >= agents.size())
            {
                findPathsIndex = 0;
            }

            if (agents[findPathsIndex].destinationUpdateNeeded)
            {
                Float2 targetPosition = agents[findPathsIndex].destination;
                Path path = pathfinding.FindPath(agentPositions[findPathsIndex], targetPosition, navMesh);

                if (path.success)
                {
                    agents[findPathsIndex].waypoints = path.waypoints;
                    agents[findPathsIndex].currentWaypointIndex = 0;
                    agents[findPathsIndex].followingPath = true;
                    agents[findPathsIndex].searchPathLater = false;
                }
                else
                {
                    agents[findPathsIndex].searchPathLater = true;
                }

                agents[findPathsIndex].destinationUpdateNeeded = false;
                repathsCount++;

                if (repathsCount >= maxRepathsCount)
                {
                    return;
                }
            }
            else
            {
                if (agents[findPathsIndex].followingPath)
                {
                    int currentWaypointIndex = agents[findPathsIndex].currentWaypointIndex;
                    float remainingPathDistance = (agents[findPathsIndex].waypoints[currentWaypointIndex] - agentPositions[findPathsIndex]).length() +
                                                  PathUtils::CalculatePathLength(agents[findPathsIndex].waypoints, currentWaypointIndex);

                    if (remainingPathDistance >= agents[findPathsIndex].remainingPathDistance)
                    {
                        agents[findPathsIndex].pathMovementFailuresCount++;

                        if (agents[findPathsIndex].pathMovementFailuresCount > 50)
                        {
                            Float2 targetPosition = agents[findPathsIndex].destination;
                            Path path = pathfinding.FindPath(agentPositions[findPathsIndex], targetPosition, navMesh);

                            if (path.success)
                            {
                                agents[findPathsIndex].waypoints = path.waypoints;
                                agents[findPathsIndex].currentWaypointIndex = 0;
                            }

                            agents[findPathsIndex].pathMovementFailuresCount = 0;
                            repathsCount++;

                            if (repathsCount >= maxRepathsCount)
                            {
                                return;
                            }
                        }
                    }

                    agents[findPathsIndex].remainingPathDistance = remainingPathDistance;
                }
                else if (agents[findPathsIndex].searchPathLater)
                {
                    agents[findPathsIndex].pathMovementFailuresCount++;

                    if (agents[findPathsIndex].pathMovementFailuresCount > 100)
                    {
                        Float2 targetPosition = agents[findPathsIndex].destination;
                        Path path = pathfinding.FindPath(agentPositions[findPathsIndex], targetPosition, navMesh);

                        if (path.success)
                        {
                            agents[findPathsIndex].waypoints = path.waypoints;
                            agents[findPathsIndex].currentWaypointIndex = 0;
                            agents[findPathsIndex].followingPath = true;
                            agents[findPathsIndex].searchPathLater = false;
                        }

                        agents[findPathsIndex].pathMovementFailuresCount = 0;
                        repathsCount++;

                        if (repathsCount >= maxRepathsCount)
                        {
                            return;
                        }
                    }
                }
            }
        }
    }

    Float2 AgentsMover::FollowPath(Float2 &position, Agent &agent, NavMesh &navMesh)
    {
        if (!agent.followingPath)
        {
            return Float2(0.0f, 0.0f);
        }

        Float2 relative = agent.waypoints[agent.currentWaypointIndex] - position;
        float stopDistanceSquare = MathUtils::interpolate_clamped(agent.density, 0.0f, 1.0f, 0.01f, 1.5f);
        float currentDistanceSqr = relative.length_squared();

        if (currentDistanceSqr < stopDistanceSquare)
        {
            bool canNextWaypointBeReached = true;
            int nextWaypoint = agent.currentWaypointIndex + 1;

            if (nextWaypoint < agent.waypoints.size() &&
                currentDistanceSqr > 0.2f * stopDistanceSquare &&
                !navMesh.CanPointsBeReachedInStraightLine(position, agent.waypoints[nextWaypoint]))
            {
                canNextWaypointBeReached = false;
            }

            if (canNextWaypointBeReached)
            {
                agent.currentWaypointIndex++;
                if (agent.currentWaypointIndex >= agent.waypoints.size())
                {
                    agent.followingPath = false;
                    return Float2(0.0f, 0.0f);
                }
            }
        }

        return relative.normalized();
    }
}
