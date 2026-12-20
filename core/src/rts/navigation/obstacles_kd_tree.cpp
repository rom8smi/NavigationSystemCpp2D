#include "obstacles_kd_tree.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/vector_utils.hpp"
#include "rts/navigation/obstacle_utils.hpp"

namespace rts
{
    ObstaclesKdTree::ObstaclesKdTree()
    {
        largest_corners_distance = 0.0f;
    }

    void ObstaclesKdTree::build(vector<Obstacle> &obstacles)
    {
        int obstacles_count = obstacles.size();
        centers.resize(obstacles_count);

        largest_corners_distance = 0.0f;

        for (int i = 0; i < obstacles_count; i++)
        {
            Float2 center = obstacles[i].center;            
            centers[i] = center;
            largest_corners_distance = MathUtils::max(largest_corners_distance, obstacles[i].largest_corner_distance);
        }

        kd_tree.make_from_points_2d(centers);
    }

    bool ObstaclesKdTree::intersects(Obstacle &obstacle, vector<Obstacle> &obstacles)
    {
        int corners_count = obstacle.obstacleCorners.size();
        int obstacles_count = obstacles.size();

        if (obstacles_count == 0 || corners_count == 0)
        {
            return false;
        }

        Float2 center = obstacle.center;
        float obstacle_largest_corner_distance = obstacle.largest_corner_distance;
        float distance_to_search = largest_corners_distance + obstacle_largest_corner_distance + 0.1f;

        center_neighbours.clear();
        kd_tree.find_nearests_ball(center, distance_to_search, center_neighbours);

        int center_neighbours_count = center_neighbours.size();
        for (int i = 0; i < center_neighbours_count; i++)
        {
            int neighbourIndex = center_neighbours[i];

            Float2 neighbour_center = obstacles[neighbourIndex].center;
            float combined_radius = obstacle_largest_corner_distance + obstacles[neighbourIndex].largest_corner_distance + 0.1f;
            float centers_distance_sq = (center - neighbour_center).length_squared();

            if (centers_distance_sq < combined_radius * combined_radius)
            {
                if (ObstacleUtils::are_obstacles_intersecting(obstacle.obstacleCorners, obstacles[neighbourIndex].obstacleCorners))
                {
                    return true;
                }
            }
        }

        return false;
    }

    bool ObstaclesKdTree::intersects_linear(Obstacle &obstacle, vector<Obstacle> &obstacles)
    {
        Float2 center_a = obstacle.center;
        float r_a = obstacle.largest_corner_distance;

        int obstacles_count = obstacles.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            Float2 center_b = obstacles[i].center;
            float r_b = obstacles[i].largest_corner_distance;

            float centers_distance = (center_a - center_b).length();
            float largest_center_distance = r_a + r_b + 0.1f;

            if (centers_distance < largest_center_distance)
            {
                if (ObstacleUtils::are_obstacles_intersecting(obstacle.obstacleCorners, obstacles[i].obstacleCorners))
                {
                    return true;
                }
            }
        }
        return false;
    }

    void ObstaclesKdTree::shift_origin(const Float2 &delta)
    {
        int centers_count = centers.size();
        for (int i = 0; i < centers_count; i++)
        {
            centers[i] += delta;
        }
        kd_tree.shift_origin_2d(delta);
    }
}