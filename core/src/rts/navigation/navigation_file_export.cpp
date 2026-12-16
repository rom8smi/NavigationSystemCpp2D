#include "navigation_file_export.hpp"
#include "rts/math/math_utils.hpp"
#include <fstream>
#include <cstdint>
#include <iomanip>
#include <limits>

namespace rts
{
    void NavigationFileExport::save(const vector<Obstacle> &obstacles, Aabb &bounds, Aabb &target_bounds)
    {
        save(obstacles, bounds, target_bounds, "navigation_mesh_export_data.txt");
    }

    void NavigationFileExport::save(const vector<Obstacle> &obstacles, Aabb &bounds, Aabb &target_bounds, const string &filename)
    {
        float srcWidth = bounds.maxX - bounds.minX;
        float srcHeight = bounds.maxY - bounds.minY;
        float dstWidth = target_bounds.maxX - target_bounds.minX;
        float dstHeight = target_bounds.maxY - target_bounds.minY;

        float scaleX = (srcWidth > 0.0f) ? (dstWidth / srcWidth) : 1.0f;
        float scaleY = (srcHeight > 0.0f) ? (dstHeight / srcHeight) : 1.0f;
        float maxScale = MathUtils::max(scaleX, scaleY);

        vector<Obstacle> scaled_obstacles;
        deep_copy_obstacles(obstacles, scaled_obstacles);

        int scaled_obstacles_count = scaled_obstacles.size();
        for (int i = 0; i < scaled_obstacles_count; i++)
        {
            scaled_obstacles[i].center.x = remap(scaled_obstacles[i].center.x, bounds.minX, scaleX, target_bounds.minX);
            scaled_obstacles[i].center.y = remap(scaled_obstacles[i].center.y, bounds.minY, scaleY, target_bounds.minY);
            scaled_obstacles[i].largest_corner_distance *= maxScale;

            int corners_count = scaled_obstacles[i].obstacleCorners.size();
            for (int j = 0; j < corners_count; j++)
            {
                scaled_obstacles[i].obstacleCorners[j].x = remap(scaled_obstacles[i].obstacleCorners[j].x, bounds.minX, scaleX, target_bounds.minX);
                scaled_obstacles[i].obstacleCorners[j].y = remap(scaled_obstacles[i].obstacleCorners[j].y, bounds.minY, scaleY, target_bounds.minY);
            }
        }

        save(scaled_obstacles, target_bounds, filename);
    }

    void NavigationFileExport::deep_copy_obstacles(const vector<Obstacle> &original, vector<Obstacle> &copy)
    {
        int original_count = original.size();
        copy.resize(original_count);

        for (int i = 0; i < original_count; i++)
        {
            copy[i].pointsIndexStart = original[i].pointsIndexStart;
            copy[i].pointsCount = original[i].pointsCount;
            copy[i].center = original[i].center;
            copy[i].largest_corner_distance = original[i].largest_corner_distance;
            copy[i].isWalkable = original[i].isWalkable;
            copy[i].is_walkability_enabled = original[i].is_walkability_enabled;
            copy[i].is_dynamic_walkability = original[i].is_dynamic_walkability;

            int corners_count = original[i].obstacleCorners.size();
            copy[i].obstacleCorners.resize(corners_count);
            for (int j = 0; j < corners_count; j++)
            {
                copy[i].obstacleCorners[j] = original[i].obstacleCorners[j];
            }

            int intersections_count = original[i].isCornerIntersectingWithWorldBounds.size();
            copy[i].isCornerIntersectingWithWorldBounds.resize(intersections_count);
            for (int j = 0; j < intersections_count; j++)
            {
                copy[i].isCornerIntersectingWithWorldBounds[j] = original[i].isCornerIntersectingWithWorldBounds[j];
            }

            int splits_count = original[i].nSplits.size();
            copy[i].nSplits.resize(splits_count);
            for (int j = 0; j < splits_count; j++)
            {
                copy[i].nSplits[j] = original[i].nSplits[j];
            }
        }
    }

    float NavigationFileExport::remap(float x, float boundsMin, float scale, float targetBoundsMin)
    {
        return targetBoundsMin + (x - boundsMin) * scale;
    }

    void NavigationFileExport::save(const vector<Obstacle> &obstacles, Aabb &bounds)
    {
        save(obstacles, bounds, "navigation_mesh_export_data.txt");
    }

    void NavigationFileExport::save(const vector<Obstacle> &obstacles, Aabb &bounds, const string &filename)
    {
        ofstream out(filename);
        if (!out.is_open())
        {
            return;
        }

        out << std::setprecision(std::numeric_limits<float>::max_digits10);

        out << bounds.minX << " " << bounds.maxX << " "
            << bounds.minY << " " << bounds.maxY << "\n";

        int obstacles_count = obstacles.size();
        out << obstacles_count << "\n";

        for (int i = 0; i < obstacles_count; i++)
        {
            out << obstacles[i].pointsIndexStart << " "
                << obstacles[i].pointsCount << " "
                << obstacles[i].center.x << " "
                << obstacles[i].center.y << " "
                << obstacles[i].largest_corner_distance << " "
                << (obstacles[i].isWalkable ? 1 : 0) << "\n";

            int corners_count = obstacles[i].obstacleCorners.size();
            out << corners_count;
            for (int j = 0; j < corners_count; j++)
            {
                out << " " << obstacles[i].obstacleCorners[j].x << " " << obstacles[i].obstacleCorners[j].y;
            }
            out << "\n";

            int intersections_count = obstacles[i].isCornerIntersectingWithWorldBounds.size();
            out << intersections_count;
            for (int j = 0; j < intersections_count; j++)
            {
                out << " " << (obstacles[i].isCornerIntersectingWithWorldBounds[j] ? 1 : 0);
            }
            out << "\n";

            int splits_count = obstacles[i].nSplits.size();
            out << splits_count;
            for (int j = 0; j < splits_count; j++)
            {
                out << " " << obstacles[i].nSplits[j];
            }
            out << "\n";
        }

        out.close();
    }

    void NavigationFileExport::load(vector<Obstacle> &obstacles, Aabb &bounds)
    {
        load(obstacles, bounds, "navigation_mesh_export_data.txt");
    }

    void NavigationFileExport::load(vector<Obstacle> &obstacles, Aabb &bounds, const string &filename)
    {
        ifstream in(filename);
        if (!in.is_open())
        {
            return;
        }

        obstacles.clear();

        if (!(in >> bounds.minX >> bounds.maxX >> bounds.minY >> bounds.maxY))
        {
            return;
        }

        size_t obstacleCount = 0;
        if (!(in >> obstacleCount))
        {
            return;
        }

        obstacles.resize(obstacleCount);

        for (size_t i = 0; i < obstacleCount; ++i)
        {
            int walkableInt = 0;

            in >> obstacles[i].pointsIndexStart >> obstacles[i].pointsCount >> obstacles[i].center.x >> obstacles[i].center.y >> obstacles[i].largest_corner_distance >> walkableInt;

            obstacles[i].isWalkable = (walkableInt != 0);
            obstacles[i].is_walkability_enabled = true;
            obstacles[i].is_dynamic_walkability = false;

            size_t cornersCount = 0;
            in >> cornersCount;
            obstacles[i].obstacleCorners.resize(cornersCount);
            for (size_t j = 0; j < cornersCount; ++j)
            {
                in >> obstacles[i].obstacleCorners[j].x >> obstacles[i].obstacleCorners[j].y;
            }

            size_t boundsIntersectionCount = 0;
            in >> boundsIntersectionCount;
            obstacles[i].isCornerIntersectingWithWorldBounds.resize(boundsIntersectionCount);
            for (size_t j = 0; j < boundsIntersectionCount; ++j)
            {
                int isIntersecting = 0;
                in >> isIntersecting;
                obstacles[i].isCornerIntersectingWithWorldBounds[j] = (isIntersecting != 0);
            }

            size_t splitsCount = 0;
            in >> splitsCount;
            obstacles[i].nSplits.resize(splitsCount);
            for (size_t j = 0; j < splitsCount; ++j)
            {
                in >> obstacles[i].nSplits[j];
            }
        }

        in.close();
    }
}
