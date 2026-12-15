#include "nav_mesh.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/vector_utils.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    NavMesh::NavMesh()
    {
        smallestHullEdgeSize = 0.0f;
        totalNumberOfWorldBoundCorners = 0;
        build_version = 0;
        builder_mode = NavMeshBuilderMode::LEGACY;
        unwalkable_components_count = 0;
        random.seed = 8;
    }

    void NavMesh::Create(vector<Obstacle> &obstacles, float worldSize, const string &reason)
    {
        float halfWorldSize = 0.5f * worldSize;
        Aabb bounds{
            .minX = -halfWorldSize,
            .maxX = halfWorldSize,
            .minY = -halfWorldSize,
            .maxY = halfWorldSize};
        Create(obstacles, bounds, reason);
    }

    void NavMesh::Create(vector<Obstacle> &obstacles, Aabb &bounds, const string &reason)
    {
        worldBounds = bounds;
        if (builder_mode == NavMeshBuilderMode::FIXED_POINT_GRID)
        {
            totalNumberOfWorldBoundCorners = 0;
            fixed_point_builder.BuildArrangement(obstacles, bounds, allPoints, last_constraint_edges, totalNumberOfWorldBoundCorners);

            delaunator.Create(allPoints);
            delaunator.ClearTemporaryLists();

            constrainautor.Create(delaunator, last_constraint_edges, reason);

            delaunator.GetTriangles(allTriangles);
            delaunator.GetEdges(allEdges);

            CalculateTriangleBounds();
            CalculateTriangleCentroidsArrayOnly();
            CalculateEdgesAroundPointsMap();

            unwalkable_components_count = fixed_point_builder.ResolveWalkabilityAndComponents(
                delaunator,
                constrainautor.consd,
                allPoints,
                trianglesWalkability,
                edgesWalkability,
                triangle_walkable_region_ids);
            constrainautor.ClearTemporaryLists();

            obstacleIntersections.resize(unwalkable_components_count);
            for (int c = 0; c < unwalkable_components_count; c++)
            {
                obstacleIntersections[c].clear();
            }

            FindWalkableTriangles(obstacles);
            ResolveObstacleHullEdgesForComponentCount(unwalkable_components_count);
            CalculateHullEdgeTriangulationEdgeToObstacleIndices();
            CalculateSizeOfSmallestHullEdge();
            CreateTriangulationSearch();
            CreateVisitedTriangles();
            build_version++;
            return;
        }

        triangle_walkable_region_ids.clear();
        unwalkable_components_count = obstacles.size();
        last_constraint_edges.clear();
        legacy_builder.BuildArrangement(
            obstacles,
            bounds,
            allPoints,
            last_constraint_edges,
            obstacleIntersections,
            totalNumberOfWorldBoundCorners);

        delaunator.Create(allPoints);
        delaunator.ClearTemporaryLists();

        constrainautor.Create(delaunator, last_constraint_edges, reason);
        constrainautor.ClearTemporaryLists();

        delaunator.GetTriangles(allTriangles);
        delaunator.GetEdges(allEdges);

        CalculateTriangleBounds();

        legacy_builder.CalculateTriangleCentroids(delaunator, allPoints, allTriangles, allTriangleCentroids);
        CalculateEdgesAroundPointsMap();
        legacy_builder.FindWalkableEdges(
            obstacles,
            worldBounds,
            delaunator,
            allPoints,
            allTriangles,
            allEdges,
            allTriangleCentroids,
            totalNumberOfWorldBoundCorners,
            trianglesWalkability,
            edgesWalkability);
        FindWalkableTriangles(obstacles);

        ResolveObstacleHullEdgesForComponentCount(unwalkable_components_count);

        CalculateHullEdgeTriangulationEdgeToObstacleIndices();
        CalculateSizeOfSmallestHullEdge();
        CreateTriangulationSearch();
        CreateVisitedTriangles();
        build_version++;
    }

    void NavMesh::FindWalkableTriangles(vector<Obstacle> &obstacles)
    {
        unwalkableTriangles.clear();
        walkableTriangles.clear();
        unwalkableTrianglesObstacleIndices.clear();

        int all_triangles_count = allTriangles.size();
        allToUnwalkableTriangleIndices.resize(all_triangles_count);

        for (int i = 0; i < all_triangles_count; i++)
        {
            int obstacle_index = trianglesWalkability[i];

            if (obstacle_index != -1)
            {
                allToUnwalkableTriangleIndices[i] = unwalkableTriangles.size();
                unwalkableTriangles.push_back(i);
                unwalkableTrianglesObstacleIndices.push_back(obstacle_index);
            }
            else
            {
                allToUnwalkableTriangleIndices[i] = -1;
                walkableTriangles.push_back(i);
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

    void NavMesh::CalculateTriangleCentroidsArrayOnly()
    {
        int all_triangles_count = allTriangles.size();
        allTriangleCentroids.resize(all_triangles_count);
        float one_third = 1.0f / 3.0f;
        for (int i = 0; i < all_triangles_count; i++)
        {
            int e0 = 3 * i;
            Float2 p1 = allPoints[delaunator.triangles[e0]];
            Float2 p2 = allPoints[delaunator.triangles[e0 + 1]];
            Float2 p3 = allPoints[delaunator.triangles[e0 + 2]];
            allTriangleCentroids[i] = (p1 + p2 + p3) * one_third;
        }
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

            if (minX == maxX && minY == maxY)
            {
                int ik = minX * resolution + minY;
                allTriangulationGridSearch.AddTriangleCell(ik, i);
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
                        }
                    }
                }
            }
        }

        allTriangulationGridSearch.FinishCreate();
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

    void NavMesh::CalculateHullEdgeTriangulationEdgeToObstacleIndices()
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

    void NavMesh::ResolveObstacleHullEdges(vector<Obstacle> &obstacles)
    {
        ResolveObstacleHullEdgesForComponentCount(obstacles.size());
    }

    void NavMesh::ResolveObstacleHullEdgesForComponentCount(int components_count)
    {
        obstacleHullEdges.clear();
        obstacleHullEdgesByObstacles.resize(components_count);
        obstacleHullEdgeObstacleIndices.clear();

        for (int i = 0; i < components_count; i++)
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

                if (trianglesWalkability[triangle] >= 0 && trianglesWalkability[nextTriangle] == -1)
                {
                    int obstacleIndex = trianglesWalkability[triangle];
                    if (obstacleIndex < components_count)
                    {
                        obstacleHullEdges.push_back(i);
                        obstacleHullEdgesByObstacles[obstacleIndex].push_back(i);
                        obstacleHullEdgeObstacleIndices.push_back(obstacleIndex);
                    }
                }
                else if (trianglesWalkability[triangle] == -1 && trianglesWalkability[nextTriangle] >= 0)
                {
                    int obstacleIndex = trianglesWalkability[nextTriangle];
                    if (obstacleIndex < components_count)
                    {
                        obstacleHullEdges.push_back(i);
                        obstacleHullEdgesByObstacles[obstacleIndex].push_back(i);
                        obstacleHullEdgeObstacleIndices.push_back(obstacleIndex);
                    }
                }
            }
        }
    }

    int NavMesh::FindTriangleForPoint(Float2 point)
    {
        return allTriangulationGridSearch.FindTriangleForPoint(point, delaunator, allPoints);
    }

    int NavMesh::FindWalkableTriangleForPoint(Float2 point)
    {
        return allTriangulationGridSearch.FindWalkableTriangleForPoint(point, delaunator, allPoints, trianglesWalkability);
    }

    int NavMesh::FindUnwalkableTriangleForPoint(Float2 point)
    {
        return allTriangulationGridSearch.FindUnwalkableTriangleForPoint(point, delaunator, allPoints, trianglesWalkability);
    }

    GetNearestWalkablePositionResult NavMesh::TryMoveToWalkableArea(Float2 p_position)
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

    bool NavMesh::IsPointStrictlyInsideTriangle(Float2 p, int triangle)
    {
        int e0 = 3 * triangle;
        Float2 p0 = allPoints[delaunator.triangles[e0]];
        Float2 p1 = allPoints[delaunator.triangles[e0 + 1]];
        Float2 p2 = allPoints[delaunator.triangles[e0 + 2]];

        float d0 = (p1.x - p0.x) * (p.y - p0.y) - (p1.y - p0.y) * (p.x - p0.x);
        float d1 = (p2.x - p1.x) * (p.y - p1.y) - (p2.y - p1.y) * (p.x - p1.x);
        float d2 = (p0.x - p2.x) * (p.y - p2.y) - (p0.y - p2.y) * (p.x - p2.x);

        return (d0 > 0.0f && d1 > 0.0f && d2 > 0.0f) || (d0 < 0.0f && d1 < 0.0f && d2 < 0.0f);
    }

    GetNearestWalkablePositionResult NavMesh::TryMoveToWalkableAreaCached(Float2 p_position, int &cached_triangle)
    {
        float epsilon = 0.001f;
        bool inside_world_bounds =
            p_position.x >= worldBounds.minX + epsilon &&
            p_position.x <= worldBounds.maxX - epsilon &&
            p_position.y >= worldBounds.minY + epsilon &&
            p_position.y <= worldBounds.maxY - epsilon;

        if (inside_world_bounds)
        {
            int triangles_count = trianglesWalkability.size();
            int halfedges_count = delaunator.halfedges.size();
            int delaunator_triangles_count = delaunator.triangles.size();

            if (cached_triangle >= 0 &&
                cached_triangle < triangles_count &&
                trianglesWalkability[cached_triangle] == -1 &&
                (3 * cached_triangle + 2) < delaunator_triangles_count)
            {
                if (IsPointStrictlyInsideTriangle(p_position, cached_triangle))
                {
                    return GetNearestWalkablePositionResult{
                        .wasMoved = false,
                        .position = p_position};
                }

                int edge_base = 3 * cached_triangle;
                if (edge_base + 2 < halfedges_count)
                {
                    for (int k = 0; k < 3; k++)
                    {
                        int opposite = delaunator.halfedges[edge_base + k];
                        if (opposite >= 0)
                        {
                            int adjacent_triangle = Delaunator::TriangleOfEdge(opposite);
                            if (adjacent_triangle >= 0 &&
                                adjacent_triangle < triangles_count &&
                                trianglesWalkability[adjacent_triangle] == -1 &&
                                (3 * adjacent_triangle + 2) < delaunator_triangles_count &&
                                IsPointStrictlyInsideTriangle(p_position, adjacent_triangle))
                            {
                                cached_triangle = adjacent_triangle;
                                return GetNearestWalkablePositionResult{
                                    .wasMoved = false,
                                    .position = p_position};
                            }
                        }
                    }
                }
            }
        }

        GetNearestWalkablePositionResult result = TryMoveToWalkableArea(p_position);
        cached_triangle = FindWalkableTriangleForPoint(result.position);
        return result;
    }

    GetNearestWalkablePositionResult NavMesh::GetNearestWalkablePosition(Float2 position, float epsilon)
    {
        int triangle = FindUnwalkableTriangleForPoint(position);

        if (triangle != -1)
        {
            int unwalkableTriangleIndex = allToUnwalkableTriangleIndices[triangle];
            if (unwalkableTriangleIndex != -1)
            {
                int obstacleIndex = unwalkableTrianglesObstacleIndices[unwalkableTriangleIndex];

                int nearestHullEdge = -1;
                float nearestHullEdgeDistanceSqr = MathUtils::FLOAT_MAX_VALUE;
                Float2 nearestHullEdgePoint = position;

                if (obstacleIndex >= 0)
                {
                    int obstacle_intersections_count = obstacleIntersections[obstacleIndex].size();
                    int obstacleIndicesToConsiderCount = obstacle_intersections_count + 1;
                    reusable_obstacle_indices_to_consider.resize(obstacleIndicesToConsiderCount);
                    reusable_obstacle_indices_to_consider[0] = obstacleIndex;

                    for (int i = 0; i < obstacle_intersections_count; i++)
                    {
                        reusable_obstacle_indices_to_consider[i + 1] = obstacleIntersections[obstacleIndex][i];
                    }

                    for (int i = 0; i < obstacleIndicesToConsiderCount; i++)
                    {
                        int nextObstacleIndex = reusable_obstacle_indices_to_consider[i];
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

    Float2 NavMesh::FindNearestObstacleHullEdgePointToTarget(int lowestHCostNode, Float2 lowestHCostNodePosition, Float2 target)
    {
        float smallestFinalDistanceSqr = (target - lowestHCostNodePosition).length_squared();
        Float2 finalPosition = lowestHCostNodePosition;

        int edges_around_point_count = edgesAroundPointsMap[lowestHCostNode].size();
        for (int i = 0; i < edges_around_point_count; i++)
        {
            int edgeIndex = edgesAroundPointsMap[lowestHCostNode][i];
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

    bool NavMesh::CanPointsBeReachedInStraightLine(Float2 a, Float2 b)
    {
        Float2 segment = b - a;
        float segmentLengthSqr = segment.length_squared();
        if (segmentLengthSqr <= 1e-8f)
        {
            return FindWalkableTriangleForPoint(a) != -1;
        }

        float segmentLength = MathUtils::sqrt(segmentLengthSqr);
        float inset = MathUtils::min(0.001f, 0.25f * segmentLength);
        Float2 direction = segment * (inset / segmentLength);
        Float2 a1 = a + direction;
        Float2 b1 = b - direction;

        int triangleToVisit = FindTriangleForPoint(a1);
        int targetTriangle = FindTriangleForPoint(b1);

        if (triangleToVisit == -1 || targetTriangle == -1)
        {
            return false;
        }

        if (trianglesWalkability[triangleToVisit] != -1 || trianglesWalkability[targetTriangle] != -1)
        {
            return false;
        }

        reusable_currently_visited_triangles.clear();
        Float2 lastIntersection = a1;
        bool reachedTarget = false;
        int max_steps = (int)trianglesWalkability.size() + 1;
        int steps = 0;

        while (triangleToVisit != -1)
        {
            if (steps >= max_steps)
            {
                Debug::log("NavMesh CanPointsBeReachedInStraightLine loop limit reached");
                break;
            }
            steps++;
            int triangle = triangleToVisit;
            visitedTriangles[triangle] = true;
            reusable_currently_visited_triangles.push_back(triangle);
            triangleToVisit = -1;

            if (trianglesWalkability[triangle] != -1)
            {
                break;
            }

            if (triangle == targetTriangle)
            {
                reachedTarget = true;
                break;
            }

            int triBase = 3 * triangle;
            Float2 triP0 = allPoints[delaunator.triangles[triBase]];
            Float2 triP1 = allPoints[delaunator.triangles[triBase + 1]];
            Float2 triP2 = allPoints[delaunator.triangles[triBase + 2]];
            if (VectorUtils::PointInTriangle(b1, triP0, triP1, triP2))
            {
                reachedTarget = true;
                break;
            }

            float shortestDistanceSqr = (lastIntersection - b1).length_squared();

            for (int i = 0; i < 3; i++)
            {
                int e = triBase + i;
                int opposite = delaunator.halfedges[e];

                if (opposite >= 0)
                {
                    int nextTriangle = Delaunator::TriangleOfEdge(opposite);
                    if (!visitedTriangles[nextTriangle])
                    {
                        int p = delaunator.triangles[e];
                        int q = delaunator.triangles[Delaunator::NextHalfedge(e)];
                        Float2 ptP = allPoints[p];
                        Float2 ptQ = allPoints[q];

                        LineSegmentsIntersectionResult intersectionResult = VectorUtils::LineSegmentsIntersection(
                            b1,
                            a1,
                            ptP,
                            ptQ);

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

        int currently_visited_triangles_count = reusable_currently_visited_triangles.size();
        for (int i = 0; i < currently_visited_triangles_count; i++)
        {
            visitedTriangles[reusable_currently_visited_triangles[i]] = false;
        }
        return reachedTarget;
    }
}
