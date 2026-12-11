#include "nav_mesh.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/vector_utils.hpp"
#include "rts/math/heap_sort.hpp"
#include "rts/debug/debug.hpp"
#include "rts/math/duplicate_utils.hpp"
#include "rts/math/collections_utils.hpp"

namespace rts
{
    NavMesh::NavMesh()
    {
        random.seed = 8;
    }

    void NavMesh::Create(vector<Obstacle> &obstacles, Aabb &bounds, const string &reason)
    {
        worldBounds = bounds;
        SubdivideAndBuildConstrainedTriangulation(obstacles, reason);

        allTriangles = delaunator.GetTriangles();
        allEdges = delaunator.GetEdges();

        CalculateTriangleBounds();

        CalculateTriangleCentroids();
        CalculateEdgesAroundPointsMap();
        FindWalkableEdges(obstacles);
        FindWalkableTriangles(obstacles);

        ResolveObstacleHullEdges(obstacles);

        CalulateHullEdgeTriangulationEdgeToObstacleIndices();
        CalculateSizeOfSmallestHullEdge();
        CreateTriangulationSearch();
        CreateVisitedTriangles();
    }

    vector<Float2> NavMesh::GetSubdividedWorldBoundEdges(vector<Obstacle> &obstacles)
    {
        vector<Float2> worldBoundCorners = GetDefaultWorldBounds();
        vector<Float2> subdividedWorldBoundCorners;

        int world_bound_corners_count = worldBoundCorners.size();
        int obstacles_count = obstacles.size();

        for (int i = 0; i < world_bound_corners_count; i++)
        {
            int iNext = i + 1;
            if (iNext == world_bound_corners_count)
            {
                iNext = 0;
            }

            Float2 p1 = worldBoundCorners[i];
            Float2 p2 = worldBoundCorners[iNext];
            float minDistanceSqr = MathUtils::FLOAT_MAX_VALUE;

            for (int j = 0; j < obstacles_count; j++)
            {
                vector<Float2> obstacleCorners = obstacles[j].obstacleCorners;
                int obstacle_corners_count = obstacleCorners.size();
                for (int k = 0; k < obstacle_corners_count; k++)
                {
                    if (worldBounds.IsInside(obstacleCorners[k]))
                    {
                        Float2 projectedPoint = VectorUtils::FindNearestPointOnLineSegment(p1, p2, obstacleCorners[k]);
                        float distanceSqr = (obstacleCorners[k] - projectedPoint).length_squared();

                        if (distanceSqr > 0.0f && distanceSqr < minDistanceSqr)
                        {
                            minDistanceSqr = distanceSqr;
                        }
                    }
                }
            }

            int nSubdivides = (int)(0.5f * (p2 - p1).length() / MathUtils::sqrt(minDistanceSqr));
            if (nSubdivides > 5)
            {
                nSubdivides = 5;
            }

            Float2 diff_p2_p1 = p2 - p1;
            Float2 normal = VectorUtils::PerpendicularCounterClockwise(diff_p2_p1).normalized() * 0.001f;

            for (int j = 0; j < nSubdivides; j++)
            {
                float f1 = 1.0f * (j + 1) / (nSubdivides + 1);
                float f2 = 1.0f - f1;

                Float2 subdividedCorner = p1 * f1 + p2 * f2;
                bool isInsideObstacle = false;

                for (int k = 0; k < obstacles_count; k++)
                {
                    Float2 subdividedCornerWithOffset = subdividedCorner + normal;

                    if (!isInsideObstacle && VectorUtils::IsPointInPolygon(subdividedCornerWithOffset, obstacles[k].obstacleCorners))
                    {
                        isInsideObstacle = true;
                    }
                }

                if (!isInsideObstacle)
                {
                    subdividedWorldBoundCorners.push_back(p1 * f1 + p2 * f2);
                }
            }
        }

        int subdivided_world_bound_corners_count = subdividedWorldBoundCorners.size();
        for (int i = 0; i < subdivided_world_bound_corners_count; i++)
        {
            worldBoundCorners.push_back(subdividedWorldBoundCorners[i]);
        }

        return worldBoundCorners;
    }

    void NavMesh::SubdivideAndBuildConstrainedTriangulation(vector<Obstacle> &obstacles, const string &reason)
    {
        vector<Float2> worldBoundCorners = GetSubdividedWorldBoundEdges(obstacles);
        totalNumberOfWorldBoundCorners = worldBoundCorners.size();

        allPoints.clear();
        obstacleWalkablityIndices.clear();
        isObstacleCornerIntersectingWithWorldBounds.clear();

        for (int i = 0; i < totalNumberOfWorldBoundCorners; i++)
        {
            allPoints.push_back(worldBoundCorners[i]);
            obstacleWalkablityIndices.push_back(-1);
            isObstacleCornerIntersectingWithWorldBounds.push_back(false);
        }

        vector<ConstraintEdge> constraintEdges;
        if (obstacles.size() > 0)
        {
            AddObstaclesWithConstraints(
                obstacles,
                constraintEdges,
                allPoints,
                obstacleWalkablityIndices,
                obstacleIntersections,
                isObstacleCornerIntersectingWithWorldBounds);
        }

        delaunator.Create(allPoints);
        delaunator.ClearTemporaryLists();

        constrainautor.Create(delaunator, constraintEdges, reason);
        constrainautor.ClearTemporaryLists();
    }

    void NavMesh::FindWalkableTriangles(vector<Obstacle> &obstacles)
    {
        unwalkableTriangles.clear();
        walkableTriangles.clear();
        unwalkableTrianglesObstacleIndices.clear();
        allToUnwalkableTriangleIndices.clear();

        int all_triangles_count = allTriangles.size();
        for (int i = 0; i < all_triangles_count; i++)
        {
            DelaunatorTriangle triangle = allTriangles[i];
            vector<int> trianglePoints = triangle.points;

            bool isWalkable = trianglesWalkability[i] == -1;

            if (!isWalkable)
            {
                allToUnwalkableTriangleIndices.push_back(unwalkableTriangles.size());
                unwalkableTriangles.push_back(i);
                unwalkableTrianglesObstacleIndices.push_back(trianglesWalkability[i]);
            }
            else
            {
                allToUnwalkableTriangleIndices.push_back(-1);
                walkableTriangles.push_back(i);
            }
        }
    }

    void NavMesh::FindWalkableEdges(vector<Obstacle> &obstacles)
    {
        edgesWalkability.resize(delaunator.trianglesLen);

        int edges_walkability_count = edgesWalkability.size();
        for (int i = 0; i < edges_walkability_count; i++)
        {
            edgesWalkability[i] = true;
        }

        int all_triangles_count = allTriangles.size();
        trianglesWalkability.resize(all_triangles_count);

        for (int i = 0; i < all_triangles_count; i++)
        {
            trianglesWalkability[i] = -1;
        }

        float epsilon = 0.001f;
        vector<int> neighbours;

        int obstacles_count = obstacles.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            int corners_count = obstacles[i].obstacleCorners.size();
            if (corners_count > 0)
            {
                float obs_min_x = obstacles[i].obstacleCorners[0].x;
                float obs_max_x = obs_min_x;
                float obs_min_y = obstacles[i].obstacleCorners[0].y;
                float obs_max_y = obs_min_y;

                for (int c = 1; c < corners_count; c++)
                {
                    Float2 corner = obstacles[i].obstacleCorners[c];
                    obs_min_x = MathUtils::min(obs_min_x, corner.x);
                    obs_max_x = MathUtils::max(obs_max_x, corner.x);
                    obs_min_y = MathUtils::min(obs_min_y, corner.y);
                    obs_max_y = MathUtils::max(obs_max_y, corner.y);
                }

                Float2 center = obstacles[i].center;
                float largestCornerDistance = obstacles[i].largest_corner_distance;

                neighbours.clear();
                allTriangleCentroidsKdTree.find_nearests_ball(center, largestCornerDistance + 2.0f * epsilon, neighbours);

                int neighbours_count = neighbours.size();
                for (int j = 0; j < neighbours_count; j++)
                {
                    int triangleIndex = neighbours[j];
                    if (trianglesWalkability[triangleIndex] == -1 &&
                        VectorUtils::IsPointInPolygonWithAabb(
                            allTriangleCentroids[triangleIndex],
                            obstacles[i].obstacleCorners,
                            obs_min_x,
                            obs_max_x,
                            obs_min_y,
                            obs_max_y))
                    {
                        trianglesWalkability[triangleIndex] = i;
                    }
                }
            }
        }

        for (int i = 0; i < obstacles_count; i++)
        {
            if (obstacles[i].isWalkable)
            {
                int corners_count = obstacles[i].obstacleCorners.size();
                if (corners_count > 0)
                {
                    float obs_min_x = obstacles[i].obstacleCorners[0].x;
                    float obs_max_x = obs_min_x;
                    float obs_min_y = obstacles[i].obstacleCorners[0].y;
                    float obs_max_y = obs_min_y;

                    for (int c = 1; c < corners_count; c++)
                    {
                        Float2 corner = obstacles[i].obstacleCorners[c];
                        obs_min_x = MathUtils::min(obs_min_x, corner.x);
                        obs_max_x = MathUtils::max(obs_max_x, corner.x);
                        obs_min_y = MathUtils::min(obs_min_y, corner.y);
                        obs_max_y = MathUtils::max(obs_max_y, corner.y);
                    }

                    Float2 center = obstacles[i].center;
                    float largestCornerDistance = obstacles[i].largest_corner_distance;

                    neighbours.clear();
                    allTriangleCentroidsKdTree.find_nearests_ball(center, largestCornerDistance + 2.0f * epsilon, neighbours);

                    int neighbours_count = neighbours.size();
                    for (int j = 0; j < neighbours_count; j++)
                    {
                        int triangleIndex = neighbours[j];
                        if (trianglesWalkability[triangleIndex] != -1 &&
                            VectorUtils::IsPointInPolygonWithAabb(
                                allTriangleCentroids[triangleIndex],
                                obstacles[i].obstacleCorners,
                                obs_min_x,
                                obs_max_x,
                                obs_min_y,
                                obs_max_y))
                        {
                            trianglesWalkability[triangleIndex] = -1;
                        }
                    }
                }
            }
        }

        for (int i = 0; i < all_triangles_count; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                int e = 3 * i + j;
                int opposite = delaunator.halfedges[e];

                if (opposite >= 0)
                {
                    int nextTriangle = Delaunator::TriangleOfEdge(opposite);
                    if ((trianglesWalkability[i] != -1 && trianglesWalkability[nextTriangle] != -1))
                    {
                        edgesWalkability[e] = false;
                        edgesWalkability[opposite] = false;
                    }
                }
            }
        }

        int all_edges_count = allEdges.size();
        for (int i = 0; i < all_edges_count; i++)
        {
            int p = allEdges[i].p;
            int q = allEdges[i].q;

            Float2 midPoint = (allPoints[p] + allPoints[q]) * 0.5f;

            if (!worldBounds.IsInside(midPoint))
            {
                if (isObstacleCornerIntersectingWithWorldBounds[p] && isObstacleCornerIntersectingWithWorldBounds[q])
                {
                    int e = allEdges[i].index;
                    edgesWalkability[e] = false;
                }
                else if (
                    (isObstacleCornerIntersectingWithWorldBounds[p] && q < totalNumberOfWorldBoundCorners) ||
                    (isObstacleCornerIntersectingWithWorldBounds[q] && p < totalNumberOfWorldBoundCorners))
                {
                    int e = allEdges[i].index;
                    edgesWalkability[e] = false;
                }
            }
        }
    }

    void NavMesh::CalculateSizeOfSmallestHullEdge()
    {
        smallestHullEdgeSize = worldBounds.maxX - worldBounds.minX;

        int obstacle_hull_edges_count = obstacleHullEdges.size();
        for (int i = 0; i < obstacle_hull_edges_count; i++)
        {
            int edgeIndex = obstacleHullEdges[i];
            int p = allEdges[edgeIndex].p;
            int q = allEdges[edgeIndex].q;

            float edgeSize = (allPoints[p] - allPoints[q]).length();

            smallestHullEdgeSize = MathUtils::min(smallestHullEdgeSize, edgeSize);
        }
    }

    void NavMesh::CalculateTriangleBounds()
    {
        int all_triangles_count = allTriangles.size();
        allTriangleBounds.resize(all_triangles_count);

        for (int i = 0; i < all_triangles_count; i++)
        {
            int e0 = 3 * i;
            Float2 p0 = allPoints[delaunator.triangles[e0]];
            Float2 p1 = allPoints[delaunator.triangles[e0 + 1]];
            Float2 p2 = allPoints[delaunator.triangles[e0 + 2]];

            float min_x = MathUtils::min(p0.x, p1.x);
            min_x = MathUtils::min(min_x, p2.x);
            float max_x = MathUtils::max(p0.x, p1.x);
            max_x = MathUtils::max(max_x, p2.x);

            float min_y = MathUtils::min(p0.y, p1.y);
            min_y = MathUtils::min(min_y, p2.y);
            float max_y = MathUtils::max(p0.y, p1.y);
            max_y = MathUtils::max(max_y, p2.y);

            allTriangleBounds[i] = Aabb{
                .minX = min_x,
                .maxX = max_x,
                .minY = min_y,
                .maxY = max_y,
            };
        }
    }

    void NavMesh::CalculateTriangleCentroids()
    {
        int all_triangles_count = allTriangles.size();
        allTriangleCentroids.resize(all_triangles_count);

        for (int i = 0; i < all_triangles_count; i++)
        {
            int e0 = 3 * i;
            Float2 p1 = allPoints[delaunator.triangles[e0]];
            Float2 p2 = allPoints[delaunator.triangles[e0 + 1]];
            Float2 p3 = allPoints[delaunator.triangles[e0 + 2]];

            allTriangleCentroids[i] = (p1 + p2 + p3) / 3.0f;
        }

        allTriangleCentroidsKdTree.make_from_points(allTriangleCentroids);
    }

    void NavMesh::CreateTriangulationSearch()
    {
        int trianglesCount = allTriangles.size();
        int resolution = 40;

        Aabb triangulationGridBounds = Aabb{
            .minX = worldBounds.minX - 1.0f,
            .maxX = worldBounds.maxX + 1.0f,
            .minY = worldBounds.minY - 1.0f,
            .maxY = worldBounds.maxY + 1.0f};

        allTriangulationGridSearch.BeginCreate(triangulationGridBounds, resolution);
        walkableTriangulationGridSearch.BeginCreate(triangulationGridBounds, resolution);
        unwalkableTriangulationGridSearch.BeginCreate(triangulationGridBounds, resolution);

        float node_diameter_x = allTriangulationGridSearch.nodeDiameterX;
        float node_diameter_y = allTriangulationGridSearch.nodeDiameterY;
        float bounds_min_x = triangulationGridBounds.minX;
        float bounds_min_y = triangulationGridBounds.minY;

        for (int i = 0; i < trianglesCount; i++)
        {
            int e0 = 3 * i;
            Float2 p1 = allPoints[delaunator.triangles[e0]];
            Float2 p2 = allPoints[delaunator.triangles[e0 + 1]];
            Float2 p3 = allPoints[delaunator.triangles[e0 + 2]];

            int ip1x = allTriangulationGridSearch.GetGridIndexX(p1);
            int ip2x = allTriangulationGridSearch.GetGridIndexX(p2);
            int ip3x = allTriangulationGridSearch.GetGridIndexX(p3);

            int ip1y = allTriangulationGridSearch.GetGridIndexY(p1);
            int ip2y = allTriangulationGridSearch.GetGridIndexY(p2);
            int ip3y = allTriangulationGridSearch.GetGridIndexY(p3);

            int minX = MathUtils::min(ip1x, ip2x);
            minX = MathUtils::min(minX, ip3x);
            int maxX = MathUtils::max(ip1x, ip2x);
            maxX = MathUtils::max(maxX, ip3x);

            int minY = MathUtils::min(ip1y, ip2y);
            minY = MathUtils::min(minY, ip3y);
            int maxY = MathUtils::max(ip1y, ip2y);
            maxY = MathUtils::max(maxY, ip3y);

            minX = MathUtils::clamp(minX, 0, resolution - 1);
            maxX = MathUtils::clamp(maxX, 0, resolution - 1);
            minY = MathUtils::clamp(minY, 0, resolution - 1);
            maxY = MathUtils::clamp(maxY, 0, resolution - 1);

            bool is_walkable = trianglesWalkability[i] == -1;

            if (minX == maxX && minY == maxY)
            {
                int ik = minX * resolution + minY;
                allTriangulationGridSearch.AddTriangleCell(ik, i);
                if (is_walkable)
                {
                    walkableTriangulationGridSearch.AddTriangleCell(ik, i);
                }
                else
                {
                    unwalkableTriangulationGridSearch.AddTriangleCell(ik, i);
                }
            }
            else
            {
                for (int ix = minX; ix <= maxX; ix++)
                {
                    float cx0 = node_diameter_x * ix + bounds_min_x;
                    float cx1 = cx0 + node_diameter_x;

                    for (int iy = minY; iy <= maxY; iy++)
                    {
                        float cy0 = node_diameter_y * iy + bounds_min_y;
                        float cy1 = cy0 + node_diameter_y;

                        if (TriangulationGridSearch::DoesTriangleOverlapCell(p1, p2, p3, cx0, cx1, cy0, cy1))
                        {
                            int ik = ix * resolution + iy;
                            allTriangulationGridSearch.AddTriangleCell(ik, i);
                            if (is_walkable)
                            {
                                walkableTriangulationGridSearch.AddTriangleCell(ik, i);
                            }
                            else
                            {
                                unwalkableTriangulationGridSearch.AddTriangleCell(ik, i);
                            }
                        }
                    }
                }
            }
        }

        allTriangulationGridSearch.FinishCreate();
        walkableTriangulationGridSearch.FinishCreate();
        unwalkableTriangulationGridSearch.FinishCreate();
    }

    void NavMesh::CalculateEdgesAroundPointsMap()
    {
        int all_points_count = allPoints.size();
        edgesAroundPointsMap.resize(all_points_count);

        for (int i = 0; i < all_points_count; i++)
        {
            edgesAroundPointsMap[i].clear();
        }

        int all_edges_count = allEdges.size();
        for (int i = 0; i < all_edges_count; i++)
        {
            int p = allEdges[i].p;
            int q = allEdges[i].q;

            edgesAroundPointsMap[p].push_back(i);
            edgesAroundPointsMap[q].push_back(i);
        }
    }

    void NavMesh::CalulateHullEdgeTriangulationEdgeToObstacleIndices()
    {
        hullEdgeTriangulationEdgeToObstacleIndices.clear();
        for (int i = 0; i < delaunator.trianglesLen; i++)
        {
            hullEdgeTriangulationEdgeToObstacleIndices.push_back(-1);
        }

        int obstacle_hull_edges_count = obstacleHullEdges.size();
        for (int i = 0; i < obstacle_hull_edges_count; i++)
        {
            int edgeIndex = obstacleHullEdges[i];
            hullEdgeTriangulationEdgeToObstacleIndices[allEdges[edgeIndex].index] = obstacleHullEdgeObstacleIndices[i];
        }
    }

    void NavMesh::CreateVisitedTriangles()
    {
        int all_triangles_count = allTriangles.size();
        visitedTriangles.resize(all_triangles_count);
        for (int i = 0; i < all_triangles_count; i++)
        {
            visitedTriangles[i] = false;
        }
    }

    vector<Float2> NavMesh::GetDefaultWorldBounds()
    {
        vector<Float2> points;
        points.push_back(Float2(worldBounds.minX, worldBounds.minY));
        points.push_back(Float2(worldBounds.maxX, worldBounds.minY));
        points.push_back(Float2(worldBounds.maxX, worldBounds.maxY));
        points.push_back(Float2(worldBounds.minX, worldBounds.maxY));

        return points;
    }

    void NavMesh::AddObstacles(vector<Obstacle> &obstacles)
    {
        int obstacles_count = obstacles.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            AddObstacle(obstacles, i);
        }
    }

    void NavMesh::AddObstaclesWithConstraints(
        vector<Obstacle> &obstacles,
        vector<ConstraintEdge> &constraintEdges,
        vector<Float2> &newPoints,
        vector<int> &newObstacleWalkablityIndices,
        vector<vector<int>> &newObstacleIntersections,
        vector<bool> &newIsObstacleCornerIntersectingWithWorldBounds)
    {
        vector<Float2> segmentStarts;
        vector<Float2> segmentEnds;
        vector<Float2> segmentCenters;
        vector<float> segmentRadii;
        vector<int> segmentObstacleIndices;
        vector<int> segmentCornerStartInObstacleIndices;

        vector<vector<vector<Float2>>> intersectionPointsByCorners;
        vector<vector<vector<int>>> intersectionObstacleIndicesByCorners;
        vector<vector<vector<int>>> intersectionCornerIndicesByCorners;
        vector<vector<vector<int>>> newPointsIndicesByCorners;
        vector<vector<vector<int>>> intersectionCornerIndicesByCornersNeighbours;

        float maxRadius = 0.0f;
        float intersection_search_epsilon = 0.001f;
        float intersection_parallel_epsilon = 0.00001f;
        float intersection_endpoint_epsilon = 0.00001f;
        float intersection_collinearity_epsilon = 0.00001f;

        int obstaclesCount = obstacles.size();

        newObstacleIntersections.resize(obstaclesCount);

        intersectionPointsByCorners.resize(obstaclesCount);
        intersectionObstacleIndicesByCorners.resize(obstaclesCount);
        intersectionCornerIndicesByCorners.resize(obstaclesCount);
        newPointsIndicesByCorners.resize(obstaclesCount);
        intersectionCornerIndicesByCornersNeighbours.resize(obstaclesCount);

        int totalCornersCount = 0;
        for (int i = 0; i < obstaclesCount; i++)
        {
            totalCornersCount += obstacles[i].obstacleCorners.size();
        }

        segmentStarts.resize(totalCornersCount);
        segmentEnds.resize(totalCornersCount);
        segmentCenters.resize(totalCornersCount);
        segmentRadii.resize(totalCornersCount);
        segmentObstacleIndices.resize(totalCornersCount);
        segmentCornerStartInObstacleIndices.resize(totalCornersCount);

        int totalCornerIndex = 0;

        for (int i = 0; i < obstaclesCount; i++)
        {
            newObstacleIntersections[i].clear();

            int obstacleCornersCount = obstacles[i].obstacleCorners.size();

            intersectionPointsByCorners[i].resize(obstacleCornersCount);
            intersectionObstacleIndicesByCorners[i].resize(obstacleCornersCount);
            intersectionCornerIndicesByCorners[i].resize(obstacleCornersCount);
            newPointsIndicesByCorners[i].resize(obstacleCornersCount);
            intersectionCornerIndicesByCornersNeighbours[i].resize(obstacleCornersCount);

            for (int j = 0; j < obstacleCornersCount; j++)
            {
                intersectionPointsByCorners[i][j].clear();
                intersectionObstacleIndicesByCorners[i][j].clear();
                intersectionCornerIndicesByCorners[i][j].clear();
                newPointsIndicesByCorners[i][j].clear();
                intersectionCornerIndicesByCornersNeighbours[i][j].clear();

                int nextCornerIndex = j + 1;
                if (nextCornerIndex >= obstacleCornersCount)
                {
                    nextCornerIndex = 0;
                }

                Float2 segmentStart = obstacles[i].obstacleCorners[j];
                Float2 segmentEnd = obstacles[i].obstacleCorners[nextCornerIndex];
                Float2 segmentCenter = (segmentStart + segmentEnd) * 0.5f;
                float segmentRadius = (segmentCenter - segmentStart).length();
                maxRadius = MathUtils::max(maxRadius, segmentRadius);

                segmentStarts[totalCornerIndex] = segmentStart;
                segmentEnds[totalCornerIndex] = segmentEnd;
                segmentCenters[totalCornerIndex] = segmentCenter;
                segmentRadii[totalCornerIndex] = segmentRadius;
                segmentObstacleIndices[totalCornerIndex] = i;
                segmentCornerStartInObstacleIndices[totalCornerIndex] = j;

                totalCornerIndex++;
            }
        }

        KdTree2D segmentCentersKdTree;
        segmentCentersKdTree.make_from_points(segmentCenters);
        vector<int> neighbours;

        int segment_centers_count = segmentCenters.size();
        for (int i = 0; i < segment_centers_count; i++)
        {
            Float2 startPointI = segmentStarts[i];
            Float2 endPointI = segmentEnds[i];

            float searchDistance = maxRadius + segmentRadii[i] + 6.0f * intersection_search_epsilon;

            Float2 queryPoint = segmentCenters[i];
            neighbours.clear();
            segmentCentersKdTree.find_nearests_ball(queryPoint, searchDistance, neighbours);
            int neighboursCount = neighbours.size();

            int iSegmentObstacleIndex = segmentObstacleIndices[i];

            if (neighboursCount > 0)
            {
                HeapSort::Sort(neighbours);

                for (int j = 0; j < neighboursCount; j++)
                {
                    int neighbour = neighbours[j];
                    int neighbourSegmentObstacleIndex = segmentObstacleIndices[neighbour];

                    if (neighbour > i && iSegmentObstacleIndex != neighbourSegmentObstacleIndex)
                    {
                        Float2 startPointNeighbour = segmentStarts[neighbour];
                        Float2 endPointNeighbour = segmentEnds[neighbour];

                        LineSegmentsIntersectionResult result = VectorUtils::LineSegmentsIntersection(
                            startPointI,
                            endPointI,
                            startPointNeighbour,
                            endPointNeighbour,
                            intersection_parallel_epsilon,
                            intersection_endpoint_epsilon);
                        if (result.intersects &&
                            !VectorUtils::PointOnLine2D(startPointNeighbour, startPointI, endPointI, intersection_collinearity_epsilon) &&
                            !VectorUtils::PointOnLine2D(endPointNeighbour, startPointI, endPointI, intersection_collinearity_epsilon) &&
                            !VectorUtils::PointOnLine2D(startPointI, startPointNeighbour, endPointNeighbour, intersection_collinearity_epsilon) &&
                            !VectorUtils::PointOnLine2D(endPointI, startPointNeighbour, endPointNeighbour, intersection_collinearity_epsilon))
                        {
                            int iSegmentCornerStartIndex = segmentCornerStartInObstacleIndices[i];
                            int neighbourSegmentCornerStartIndex = segmentCornerStartInObstacleIndices[neighbour];

                            intersectionPointsByCorners[iSegmentObstacleIndex][iSegmentCornerStartIndex].push_back(result.intersection);
                            intersectionObstacleIndicesByCorners[iSegmentObstacleIndex][iSegmentCornerStartIndex].push_back(-1);
                            intersectionCornerIndicesByCorners[iSegmentObstacleIndex][iSegmentCornerStartIndex].push_back(-1);
                            newPointsIndicesByCorners[iSegmentObstacleIndex][iSegmentCornerStartIndex].push_back(-1);
                            intersectionCornerIndicesByCornersNeighbours[iSegmentObstacleIndex][iSegmentCornerStartIndex].push_back(-1);

                            intersectionPointsByCorners[neighbourSegmentObstacleIndex][neighbourSegmentCornerStartIndex].push_back(result.intersection);
                            intersectionObstacleIndicesByCorners[neighbourSegmentObstacleIndex][neighbourSegmentCornerStartIndex].push_back(iSegmentObstacleIndex);
                            intersectionCornerIndicesByCorners[neighbourSegmentObstacleIndex][neighbourSegmentCornerStartIndex].push_back(iSegmentCornerStartIndex);
                            newPointsIndicesByCorners[neighbourSegmentObstacleIndex][neighbourSegmentCornerStartIndex].push_back(-1);

                            intersectionCornerIndicesByCornersNeighbours[neighbourSegmentObstacleIndex][neighbourSegmentCornerStartIndex].push_back(
                                intersectionPointsByCorners[iSegmentObstacleIndex][iSegmentCornerStartIndex].size() - 1);

                            newObstacleIntersections[iSegmentObstacleIndex].push_back(neighbourSegmentObstacleIndex);
                            newObstacleIntersections[neighbourSegmentObstacleIndex].push_back(iSegmentObstacleIndex);
                        }
                    }
                }
            }
        }

        vector<int> segmentsBegin;
        vector<int> segmentsEnd;

        vector<int> sortedIndices;
        vector<float> sqrDistancesFromInitialPoint;

        for (int i = 0; i < obstaclesCount; i++)
        {
            int newPointsCountStart = newPoints.size();
            int obstacleICornersSize = obstacles[i].obstacleCorners.size();

            int currentSegmentsEndCount = 0;

            for (int j = 0; j < obstacleICornersSize; j++)
            {
                int jNext = j + 1;
                if (jNext >= obstacleICornersSize)
                {
                    jNext = 0;
                }

                newPoints.push_back(obstacles[i].obstacleCorners[j]);
                newObstacleWalkablityIndices.push_back(i);
                newIsObstacleCornerIntersectingWithWorldBounds.push_back(obstacles[i].isCornerIntersectingWithWorldBounds[j]);

                int currentNewPointsCount = newPoints.size();
                segmentsBegin.push_back(currentNewPointsCount - 1);
                segmentsEnd.push_back(currentNewPointsCount);

                int intersectionPointsByCornersIJCount = intersectionPointsByCorners[i][j].size();
                if (intersectionPointsByCornersIJCount > 0)
                {
                    sortedIndices.resize(intersectionPointsByCornersIJCount);
                    sqrDistancesFromInitialPoint.resize(intersectionPointsByCornersIJCount);

                    for (int k = 0; k < intersectionPointsByCornersIJCount; k++)
                    {
                        sortedIndices[k] = k;
                        sqrDistancesFromInitialPoint[k] = (obstacles[i].obstacleCorners[j] - intersectionPointsByCorners[i][j][k]).length_squared();
                    }

                    HeapSort::Sort(sortedIndices, sqrDistancesFromInitialPoint);

                    for (int k = 0; k < intersectionPointsByCornersIJCount; k++)
                    {
                        int kSorted = sortedIndices[k];

                        if (intersectionObstacleIndicesByCorners[i][j][kSorted] == -1)
                        {
                            newPoints.push_back(intersectionPointsByCorners[i][j][kSorted]);
                            newObstacleWalkablityIndices.push_back(i);
                            newIsObstacleCornerIntersectingWithWorldBounds.push_back(obstacles[i].isCornerIntersectingWithWorldBounds[j] && obstacles[i].isCornerIntersectingWithWorldBounds[jNext]);

                            currentNewPointsCount = newPoints.size();
                            segmentsBegin.push_back(currentNewPointsCount - 1);
                            segmentsEnd.push_back(currentNewPointsCount);
                            newPointsIndicesByCorners[i][j][kSorted] = currentNewPointsCount - 1;
                        }
                        else
                        {
                            int iNewPoint = intersectionObstacleIndicesByCorners[i][j][kSorted];
                            int jNewPoint = intersectionCornerIndicesByCorners[i][j][kSorted];
                            int kNewPoint = intersectionCornerIndicesByCornersNeighbours[i][j][kSorted];

                            int newPointsBeginIndex = newPointsIndicesByCorners[iNewPoint][jNewPoint][kNewPoint];

                            currentSegmentsEndCount = segmentsEnd.size();
                            segmentsEnd[currentSegmentsEndCount - 1] = newPointsBeginIndex;
                            segmentsBegin.push_back(newPointsBeginIndex);

                            currentNewPointsCount = newPoints.size();
                            segmentsEnd.push_back(currentNewPointsCount);
                        }
                    }
                }
            }

            currentSegmentsEndCount = segmentsEnd.size();
            segmentsEnd[currentSegmentsEndCount - 1] = newPointsCountStart;
        }

        int segmentsBeginCount = segmentsBegin.size();
        constraintEdges.resize(segmentsBeginCount);

        for (int i = 0; i < segmentsBeginCount; i++)
        {
            constraintEdges[i] = ConstraintEdge{
                .p = segmentsBegin[i],
                .q = segmentsEnd[i]};
        }

        // Currently causes more problems than solving
        // SplitCollinearConstrainedEdges(constraintEdges, newPoints, epsilon);
    }

    void NavMesh::SplitCollinearConstrainedEdges(
        vector<ConstraintEdge> &constraintEdges,
        vector<Float2> &newPoints,
        float epsilon)
    {
        bool anyEdgesAdded = true;
        int anyEdgesAddedCount = 0;
        int maxAnyEdgesAddedCount = constraintEdges.size();
        int newPointsCount = newPoints.size();
        vector<vector<int>> edgeConnections;
        edgeConnections.resize(newPointsCount);

        while (anyEdgesAdded && anyEdgesAddedCount < maxAnyEdgesAddedCount)
        {
            int constraintEdgesCount = constraintEdges.size();
            anyEdgesAdded = false;
            anyEdgesAddedCount++;
            vector<Float2> constrainedEdgeCenters;
            vector<float> constrainedEdgeRadii;
            vector<bool> affectedSegments;
            constrainedEdgeCenters.resize(constraintEdgesCount);
            constrainedEdgeRadii.resize(constraintEdgesCount);
            affectedSegments.resize(constraintEdgesCount);

            float constrainedEdgeMaxRadius = 0.0f;

            for (int i = 0; i < newPointsCount; i++)
            {
                edgeConnections[i].clear();
            }

            for (int i = 0; i < constraintEdgesCount; i++)
            {
                int p = constraintEdges[i].p;
                int q = constraintEdges[i].q;
                Float2 center = (newPoints[p] + newPoints[q]) * 0.5f;
                float radius = (center - newPoints[p]).length();

                constrainedEdgeCenters[i] = center;
                constrainedEdgeRadii[i] = radius;
                affectedSegments[i] = false;

                constrainedEdgeMaxRadius = MathUtils::max(constrainedEdgeMaxRadius, radius);

                edgeConnections[p].push_back(q);
                edgeConnections[q].push_back(p);
            }

            KdTree2D constrainedEdgeCentersKdTree;
            constrainedEdgeCentersKdTree.make_from_points(constrainedEdgeCenters);

            vector<int> neighbours;

            for (int i = 0; i < constraintEdgesCount; i++)
            {
                if (!affectedSegments[i])
                {
                    float searchDistance = constrainedEdgeMaxRadius + constrainedEdgeRadii[i] + 6.0f * epsilon;

                    neighbours.clear();
                    constrainedEdgeCentersKdTree.find_nearests_ball(constrainedEdgeCenters[i], searchDistance, neighbours);
                    int neighboursCount = neighbours.size();

                    for (int j = 0; j < neighboursCount; j++)
                    {
                        int neighbour = neighbours[j];
                        if (neighbour != i && !affectedSegments[neighbour])
                        {
                            int ip = constraintEdges[i].p;
                            int iq = constraintEdges[i].q;
                            int neighbourp = constraintEdges[neighbour].p;
                            int neighbourq = constraintEdges[neighbour].q;

                            Float2 ipPoint = newPoints[ip];
                            Float2 iqPoint = newPoints[iq];
                            Float2 neighbourpPoint = newPoints[neighbourp];
                            Float2 neighbourqPoint = newPoints[neighbourq];

                            if (VectorUtils::AreLineSegmentsCollinearAndOverlapping(ipPoint, iqPoint, neighbourpPoint, neighbourqPoint, epsilon))
                            {
                                vector<int> selectedPointIndices;
                                vector<Float2> selectedPoints;
                                selectedPointIndices.resize(4);
                                selectedPoints.resize(4);

                                selectedPointIndices[0] = ip;
                                selectedPointIndices[1] = iq;
                                selectedPointIndices[2] = neighbourp;
                                selectedPointIndices[3] = neighbourq;

                                selectedPoints[0] = ipPoint;
                                selectedPoints[1] = iqPoint;
                                selectedPoints[2] = neighbourpPoint;
                                selectedPoints[3] = neighbourqPoint;

                                int masterStartPoint = 0;
                                float masterEndStartDistanceSqr = 0.0f;

                                for (int k = 1; k < 4; k++)
                                {
                                    float distSqr = (selectedPoints[0] - selectedPoints[k]).length_squared();
                                    if (distSqr > masterEndStartDistanceSqr)
                                    {
                                        masterEndStartDistanceSqr = distSqr;
                                        masterStartPoint = k;
                                    }
                                }

                                vector<float> distanceSqrFromMasterPoint;
                                vector<int> sortedIndicesFromMasterPoint;
                                distanceSqrFromMasterPoint.resize(4);
                                sortedIndicesFromMasterPoint.resize(4);

                                for (int k = 0; k < 4; k++)
                                {
                                    distanceSqrFromMasterPoint[k] = (selectedPoints[masterStartPoint] - selectedPoints[k]).length_squared();
                                    sortedIndicesFromMasterPoint[k] = k;
                                }

                                HeapSort::Sort(sortedIndicesFromMasterPoint, distanceSqrFromMasterPoint);

                                bool shouldSplit = true;

                                for (int k = 1; k < 4; k++)
                                {
                                    int kSortedPrevious = sortedIndicesFromMasterPoint[k - 1];
                                    int kSortedCurrent = sortedIndicesFromMasterPoint[k];

                                    int selectedPointIndexPrevious = selectedPointIndices[kSortedPrevious];
                                    int selectedPointIndexCurrent = selectedPointIndices[kSortedCurrent];

                                    if (selectedPointIndexPrevious == selectedPointIndexCurrent)
                                    {
                                        shouldSplit = false;
                                    }
                                    // if (shouldSplit && IsSegmentAdded(selectedPointIndexPrevious, selectedPointIndexCurrent, constraintEdges))
                                    if (shouldSplit && CollectionsUtils::contains(edgeConnections[selectedPointIndexPrevious], selectedPointIndexCurrent))
                                    {
                                        shouldSplit = false;
                                    }
                                }

                                if (shouldSplit)
                                {
                                    for (int k = 1; k < 4; k++)
                                    {
                                        int kSortedPrevious = sortedIndicesFromMasterPoint[k - 1];
                                        int kSortedCurrent = sortedIndicesFromMasterPoint[k];

                                        int selectedPointIndexPrevious = selectedPointIndices[kSortedPrevious];
                                        int selectedPointIndexCurrent = selectedPointIndices[kSortedCurrent];

                                        constraintEdges.push_back(ConstraintEdge{
                                            .p = selectedPointIndexPrevious,
                                            .q = selectedPointIndexCurrent});

                                        edgeConnections[selectedPointIndexPrevious].push_back(selectedPointIndexCurrent);
                                        edgeConnections[selectedPointIndexCurrent].push_back(selectedPointIndexPrevious);

                                        affectedSegments.push_back(false);

                                        affectedSegments[i] = true;
                                        affectedSegments[neighbour] = true;
                                        anyEdgesAdded = true;
                                    }
                                }
                            }
                        }
                    }
                }
            }

            if (anyEdgesAdded)
            {
                int iNew = 0;
                int updated_constraint_edges_count = constraintEdges.size();
                for (int i = 0; i < updated_constraint_edges_count; i++)
                {
                    if (!affectedSegments[i])
                    {
                        constraintEdges[iNew] = constraintEdges[i];
                        iNew++;
                    }
                }

                constraintEdges.resize(iNew);
            }
        }

        DuplicateLineSegmentsTest(constraintEdges);
        int duplicateCount = DuplicateUtils::FindDuplicatesCountKdTree(newPoints, epsilon);
        if (duplicateCount > 0)
        {
            Debug::log("duplicateCount: " + to_string(duplicateCount));
        }
    }

    void NavMesh::DuplicateLineSegmentsTest(vector<ConstraintEdge> &constraintEdges)
    {
        int constraint_edges_count = constraintEdges.size();
        for (int i = 0; i < constraint_edges_count; i++)
        {
            int p = constraintEdges[i].p;
            int q = constraintEdges[i].q;
            for (int j = 0; j < constraint_edges_count; j++)
            {
                if (i != j)
                {
                    if ((p == constraintEdges[j].p && q == constraintEdges[j].q) || (p == constraintEdges[j].q && q == constraintEdges[j].p))
                    {
                        Debug::log("DuplicateLineSegmentsTest: " + to_string(i) + " " + to_string(j));
                    }
                }
            }
        }
    }

    // bool NavMesh::IsSegmentAdded(int p, int q, vector<ConstraintEdge> &constraintEdges)
    // {
    //     for (int i = 0; i < constraintEdges.size(); i++)
    //     {
    //         if ((p == constraintEdges[i].p && q == constraintEdges[i].q) || (p == constraintEdges[i].q && q == constraintEdges[i].p))
    //         {
    //             return true;
    //         }
    //     }
    //     return false;
    // }

    void NavMesh::AddObstacle(vector<Obstacle> &obstacles, int obstacleIndex)
    {
        Obstacle obstacle = obstacles[obstacleIndex];
        vector<Float2> obstacleCorners = obstacle.obstacleCorners;

        obstacle.pointsIndexStart = allPoints.size();
        obstacle.pointsCount = 0;

        int obstacle_corners_count = obstacleCorners.size();
        for (int i = 0; i < obstacle_corners_count; i++)
        {
            allPoints.push_back(obstacleCorners[i]);
            obstacleWalkablityIndices.push_back(obstacleIndex);
            isObstacleCornerIntersectingWithWorldBounds.push_back(obstacle.isCornerIntersectingWithWorldBounds[i]);
            obstacle.pointsCount++;

            int nextCornerIndex = i + 1;
            if (nextCornerIndex >= obstacle_corners_count)
            {
                nextCornerIndex = 0;
            }

            int nSplits = obstacle.nSplits[i];

            for (int j = 0; j < nSplits; j++)
            {
                float p1 = 1.0f * (j + 1) / (nSplits + 1);
                float p2 = 1.0f - p1;

                allPoints.push_back(obstacleCorners[i] * p2 + obstacleCorners[nextCornerIndex] * p1);
                obstacleWalkablityIndices.push_back(obstacleIndex);
                isObstacleCornerIntersectingWithWorldBounds.push_back(
                    obstacle.isCornerIntersectingWithWorldBounds[i] &&
                    obstacle.isCornerIntersectingWithWorldBounds[nextCornerIndex]);

                obstacle.pointsCount++;
            }
        }

        obstacles[obstacleIndex] = obstacle;
    }

    void NavMesh::ResolveObstacleHullEdges(vector<Obstacle> &obstacles)
    {
        int obstacles_count = obstacles.size();
        obstacleHullEdges.clear();
        obstacleHullEdgesByObstacles.resize(obstacles_count);
        obstacleHullEdgeObstacleIndices.clear();

        for (int i = 0; i < obstacles_count; i++)
        {
            obstacleHullEdgesByObstacles[i].clear();
        }

        int all_edges_count = allEdges.size();
        for (int i = 0; i < all_edges_count; i++)
        {
            int e = allEdges[i].index;
            int opposite = delaunator.halfedges[e];
            if (opposite >= 0)
            {
                int triangle = Delaunator::TriangleOfEdge(e);
                int nextTriangle = Delaunator::TriangleOfEdge(opposite);

                if (trianglesWalkability[triangle] != -1 && trianglesWalkability[nextTriangle] == -1)
                {
                    int obstacleIndex = trianglesWalkability[triangle];

                    obstacleHullEdges.push_back(i);
                    obstacleHullEdgesByObstacles[obstacleIndex].push_back(i);
                    obstacleHullEdgeObstacleIndices.push_back(obstacleIndex);
                }
                else if (trianglesWalkability[triangle] == -1 && trianglesWalkability[nextTriangle] != -1)
                {
                    int obstacleIndex = trianglesWalkability[nextTriangle];

                    obstacleHullEdges.push_back(i);
                    obstacleHullEdgesByObstacles[obstacleIndex].push_back(i);
                    obstacleHullEdgeObstacleIndices.push_back(obstacleIndex);
                }
            }
        }
    }

    int NavMesh::FindTriangleForPoint(Float2 &point)
    {
        return allTriangulationGridSearch.FindTriangleForPoint(point, delaunator, allPoints);
    }

    int NavMesh::FindWalkableTriangleForPoint(Float2 &point)
    {
        return walkableTriangulationGridSearch.FindTriangleForPoint(point, delaunator, allPoints);
    }

    int NavMesh::FindUnwalkableTriangleForPoint(Float2 &point)
    {
        return unwalkableTriangulationGridSearch.FindTriangleForPoint(point, delaunator, allPoints);
    }

    GetNearestWalkablePositionResult NavMesh::TryMoveToWalkableArea(Float2 &p_position)
    {
        Float2 position = p_position;
        float epsilon = 0.001f;
        bool wasAdjusted = false;
        position = VectorUtils::AdjustForBoundaries(position, worldBounds.minX, worldBounds.maxX, worldBounds.minY, worldBounds.maxY, epsilon, wasAdjusted);

        GetNearestWalkablePositionResult nearestWalkablePositionResult = GetNearestWalkablePosition(position, epsilon);
        if (nearestWalkablePositionResult.wasMoved)
        {
            Float2 randomInsideUnitCircle = VectorUtils::random_inside_unit_circle(random);
            nearestWalkablePositionResult.position += randomInsideUnitCircle * epsilon * 0.5f;
        }

        if (wasAdjusted)
        {
            nearestWalkablePositionResult.wasMoved = true;
        }

        return nearestWalkablePositionResult;
    }

    GetNearestWalkablePositionResult NavMesh::GetNearestWalkablePosition(Float2 &position, float epsilon)
    {
        int triangle = unwalkableTriangulationGridSearch.FindTriangleForPoint(position, delaunator, allPoints);

        if (triangle != -1)
        {
            int unwalkableTriangleIndex = allToUnwalkableTriangleIndices[triangle];
            if (unwalkableTriangleIndex != -1)
            {
                int obstacleIndex = unwalkableTrianglesObstacleIndices[unwalkableTriangleIndex];

                int nearestHullEdge = -1;
                float nearestHullEdgeDistanceSqr = MathUtils::FLOAT_MAX_VALUE;
                Float2 nearestHullEdgePoint = position;

                if (obstacleIndex != -1)
                {
                    vector<int> obstacleIndicesToConsider;
                    int obstacle_intersections_count = obstacleIntersections[obstacleIndex].size();
                    int obstacleIndicesToConsiderCount = obstacle_intersections_count + 1;
                    obstacleIndicesToConsider.resize(obstacleIndicesToConsiderCount);
                    obstacleIndicesToConsider[0] = obstacleIndex;

                    for (int i = 0; i < obstacle_intersections_count; i++)
                    {
                        obstacleIndicesToConsider[i + 1] = obstacleIntersections[obstacleIndex][i];
                    }

                    for (int i = 0; i < obstacleIndicesToConsiderCount; i++)
                    {
                        int nextObstacleIndex = obstacleIndicesToConsider[i];
                        int obstacle_hull_edges_count = obstacleHullEdgesByObstacles[nextObstacleIndex].size();

                        for (int j = 0; j < obstacle_hull_edges_count; j++)
                        {
                            int edgeIndex = obstacleHullEdgesByObstacles[nextObstacleIndex][j];

                            if (edgesWalkability[allEdges[edgeIndex].index])
                            {
                                int p = allEdges[edgeIndex].p;
                                int q = allEdges[edgeIndex].q;

                                Float2 nearestEdgePoint = VectorUtils::FindNearestPointOnLineSegment(allPoints[p], allPoints[q], position);
                                float sqrDistance = (nearestEdgePoint - position).length_squared();

                                if (sqrDistance < nearestHullEdgeDistanceSqr)
                                {
                                    nearestHullEdge = edgeIndex;
                                    nearestHullEdgeDistanceSqr = sqrDistance;
                                    nearestHullEdgePoint = nearestEdgePoint;
                                }
                            }
                        }
                    }
                }

                if (nearestHullEdge != -1)
                {
                    Float2 relativeDirection = nearestHullEdgePoint - position;
                    if (relativeDirection.length_squared() > 0.0f)
                    {
                        nearestHullEdgePoint += relativeDirection.normalized() * epsilon;
                    }
                    else
                    {
                        Float2 centroid = allTriangleCentroids[triangle];
                        Float2 centroidDirection = (nearestHullEdgePoint - centroid).normalized();

                        int p = allEdges[nearestHullEdge].p;
                        int q = allEdges[nearestHullEdge].q;

                        Float2 diff_p_q = allPoints[p] - allPoints[q];

                        Float2 direction = VectorUtils::PerpendicularCounterClockwise(diff_p_q).normalized();
                        if (direction.dot(centroidDirection) < 0.0f)
                        {
                            direction = -direction;
                        }

                        nearestHullEdgePoint += direction * epsilon;
                    }
                }

                return GetNearestWalkablePositionResult{
                    .wasMoved = nearestHullEdge != -1,
                    .position = nearestHullEdgePoint};
            }
        }

        return GetNearestWalkablePositionResult{
            .wasMoved = false,
            .position = position};
    }

    Float2 NavMesh::FindNearestObstacleHullEdgePointToTarget(int lowestHCostNode, Float2 &lowestHCostNodePosition, Float2 &target)
    {
        vector<int> edgesAroundPoint = edgesAroundPointsMap[lowestHCostNode];

        float smallestFinalDistanceSqr = (target - lowestHCostNodePosition).length_squared();
        Float2 finalPosition = lowestHCostNodePosition;

        int edges_around_point_count = edgesAroundPointsMap[lowestHCostNode].size();
        for (int i = 0; i < edges_around_point_count; i++)
        {
            int edgeIndex = edgesAroundPoint[i];
            int halfEdgeIndex = allEdges[edgeIndex].index;

            if (hullEdgeTriangulationEdgeToObstacleIndices[halfEdgeIndex] != -1 && edgesWalkability[halfEdgeIndex])
            {
                int p = allEdges[edgeIndex].p;
                int q = allEdges[edgeIndex].q;
                Float2 nearestEdgePoint = VectorUtils::FindNearestPointOnLineSegment(allPoints[p], allPoints[q], target);

                float smallestDistanceSqr = (target - nearestEdgePoint).length_squared();

                if (smallestDistanceSqr < smallestFinalDistanceSqr)
                {
                    smallestFinalDistanceSqr = smallestDistanceSqr;
                    finalPosition = nearestEdgePoint;
                }
            }
        }

        return finalPosition;
    }

    bool NavMesh::CanPointsBeReachedInStraightLine(Float2 &a, Float2 &b)
    {
        Float2 direction = (b - a).normalized() * 0.001f;
        Float2 a1 = a + direction;

        direction = (a - b).normalized() * 0.001f;
        Float2 b1 = b + direction;

        vector<int> currentlyVisitedTriangles;
        int triangleToVisit = FindTriangleForPoint(a1);

        Float2 lastIntersection = a1;

        while (triangleToVisit != -1)
        {
            int triangle = triangleToVisit;
            visitedTriangles[triangle] = true;
            currentlyVisitedTriangles.push_back(triangle);
            triangleToVisit = -1;

            if (trianglesWalkability[triangle] != -1)
            {
                int currently_visited_triangles_count = currentlyVisitedTriangles.size();
                for (int i = 0; i < currently_visited_triangles_count; i++)
                {
                    visitedTriangles[currentlyVisitedTriangles[i]] = false;
                }
                return false;
            }

            float shortestDistanceSqr = (lastIntersection - b1).length_squared();

            for (int i = 0; i < 3; i++)
            {
                int e = 3 * triangle + i;
                int opposite = delaunator.halfedges[e];

                if (opposite >= 0)
                {
                    int nextTriangle = Delaunator::TriangleOfEdge(opposite);
                    if (!visitedTriangles[nextTriangle])
                    {
                        int p = delaunator.triangles[e];
                        int q = delaunator.triangles[Delaunator::NextHalfedge(e)];

                        LineSegmentsIntersectionResult intersectionResult = VectorUtils::LineSegmentsIntersection(
                            b1,
                            a1,
                            allPoints[p],
                            allPoints[q]);

                        if (intersectionResult.intersects)
                        {
                            float distanceSqr = (intersectionResult.intersection - b1).length_squared();

                            if (distanceSqr < shortestDistanceSqr)
                            {
                                lastIntersection = intersectionResult.intersection;
                                triangleToVisit = nextTriangle;
                                shortestDistanceSqr = distanceSqr;
                            }
                        }
                    }
                }
            }
        }

        int currently_visited_triangles_count = currentlyVisitedTriangles.size();
        for (int i = 0; i < currently_visited_triangles_count; i++)
        {
            visitedTriangles[currentlyVisitedTriangles[i]] = false;
        }
        return true;
    }
}
