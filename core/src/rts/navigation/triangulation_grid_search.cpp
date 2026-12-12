#include "triangulation_grid_search.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/vector_utils.hpp"

namespace rts
{
    void TriangulationGridSearch::BeginCreate(Aabb &p_triangulationBounds, int p_resolution)
    {
        resolution = p_resolution;
        triangulationBounds = p_triangulationBounds;

        nodeDiameterX = (triangulationBounds.maxX - triangulationBounds.minX) / resolution;
        nodeDiameterY = (triangulationBounds.maxY - triangulationBounds.minY) / resolution;

        int resolutionSqr = resolution * resolution;
        trianglesCount.resize(resolutionSqr);
        for (int i = 0; i < resolutionSqr; i++)
        {
            trianglesCount[i] = 0;
        }

        temp_cell_indices.clear();
        temp_triangle_indices.clear();
    }

    void TriangulationGridSearch::AddTriangleCell(int cell_index, int triangle_index)
    {
        trianglesCount[cell_index]++;
        temp_cell_indices.push_back(cell_index);
        temp_triangle_indices.push_back(triangle_index);
    }

    void TriangulationGridSearch::FinishCreate()
    {
        int resolutionSqr = resolution * resolution;
        trianglesStart.resize(resolutionSqr);
        temp_write_offsets.resize(resolutionSqr);

        int total_entries = 0;
        for (int i = 0; i < resolutionSqr; i++)
        {
            trianglesStart[i] = total_entries;
            temp_write_offsets[i] = total_entries;
            total_entries += trianglesCount[i];
        }

        trianglesByCells.resize(total_entries);

        int entries_count = temp_cell_indices.size();
        for (int k = 0; k < entries_count; k++)
        {
            int cell = temp_cell_indices[k];
            trianglesByCells[temp_write_offsets[cell]] = temp_triangle_indices[k];
            temp_write_offsets[cell]++;
        }
    }

    bool TriangulationGridSearch::DoesTriangleOverlapCell(
        Float2 &p1,
        Float2 &p2,
        Float2 &p3,
        float cell_min_x,
        float cell_max_x,
        float cell_min_y,
        float cell_max_y)
    {
        float area2 = (p2.x - p1.x) * (p3.y - p1.y) - (p2.y - p1.y) * (p3.x - p1.x);
        if (area2 == 0.0f)
        {
            return true;
        }

        Float2 a = p1;
        Float2 b = p2;
        Float2 c = p3;
        if (area2 < 0.0f)
        {
            b = p3;
            c = p2;
        }

        float nx1 = -(b.y - a.y);
        float ny1 = b.x - a.x;
        float px1 = nx1 >= 0.0f ? cell_max_x : cell_min_x;
        float py1 = ny1 >= 0.0f ? cell_max_y : cell_min_y;
        if (nx1 * (px1 - a.x) + ny1 * (py1 - a.y) < 0.0f)
        {
            return false;
        }

        float nx2 = -(c.y - b.y);
        float ny2 = c.x - b.x;
        float px2 = nx2 >= 0.0f ? cell_max_x : cell_min_x;
        float py2 = ny2 >= 0.0f ? cell_max_y : cell_min_y;
        if (nx2 * (px2 - b.x) + ny2 * (py2 - b.y) < 0.0f)
        {
            return false;
        }

        float nx3 = -(a.y - c.y);
        float ny3 = a.x - c.x;
        float px3 = nx3 >= 0.0f ? cell_max_x : cell_min_x;
        float py3 = ny3 >= 0.0f ? cell_max_y : cell_min_y;
        if (nx3 * (px3 - c.x) + ny3 * (py3 - c.y) < 0.0f)
        {
            return false;
        }

        return true;
    }

    void TriangulationGridSearch::Create(
        Aabb &p_triangulationBounds,
        int p_resolution,
        Delaunator &p_delaunator,
        vector<Float2> &p_delaunatorPoints,
        int p_trianglesCount,
        vector<bool> &p_trianglesMask)
    {
        BeginCreate(p_triangulationBounds, p_resolution);

        for (int i = 0; i < p_trianglesCount; i++)
        {
            if (p_trianglesMask[i])
            {
                int e0 = 3 * i;
                int tp1 = p_delaunator.triangles[e0];
                int tp2 = p_delaunator.triangles[e0 + 1];
                int tp3 = p_delaunator.triangles[e0 + 2];

                Float2 p1 = p_delaunatorPoints[tp1];
                Float2 p2 = p_delaunatorPoints[tp2];
                Float2 p3 = p_delaunatorPoints[tp3];

                int ip1x = GetGridIndexX(p1);
                int ip2x = GetGridIndexX(p2);
                int ip3x = GetGridIndexX(p3);

                int ip1y = GetGridIndexY(p1);
                int ip2y = GetGridIndexY(p2);
                int ip3y = GetGridIndexY(p3);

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
                    AddTriangleCell(minX * resolution + minY, i);
                }
                else
                {
                    for (int ix = minX; ix <= maxX; ix++)
                    {
                        float cx0 = nodeDiameterX * ix + triangulationBounds.minX;
                        float cx1 = cx0 + nodeDiameterX;

                        for (int iy = minY; iy <= maxY; iy++)
                        {
                            float cy0 = nodeDiameterY * iy + triangulationBounds.minY;
                            float cy1 = cy0 + nodeDiameterY;

                            if (DoesTriangleOverlapCell(p1, p2, p3, cx0, cx1, cy0, cy1))
                            {
                                AddTriangleCell(ix * resolution + iy, i);
                            }
                        }
                    }
                }
            }
        }

        FinishCreate();
    }

    int TriangulationGridSearch::FindTriangleForPoint(
        Float2 &p_position,
        Delaunator &p_delaunator,
        vector<Float2> &p_delaunatorPoints)
    {
        int ix = GetGridIndexX(p_position);
        int iy = GetGridIndexY(p_position);

        if (ix > -1 && ix < resolution && iy > -1 && iy < resolution)
        {
            int k = ix * resolution + iy;

            int start = trianglesStart[k];
            int count = trianglesCount[k];

            for (int i = 0; i < count; i++)
            {
                int triangle = trianglesByCells[start + i];

                int e0 = 3 * triangle;
                int ip1 = p_delaunator.triangles[e0];
                int ip2 = p_delaunator.triangles[e0 + 1];
                int ip3 = p_delaunator.triangles[e0 + 2];

                if (VectorUtils::PointInTriangle(p_position, p_delaunatorPoints[ip1], p_delaunatorPoints[ip2], p_delaunatorPoints[ip3]))
                {
                    return triangle;
                }
            }
        }

        return -1;
    }

    int TriangulationGridSearch::FindTriangleForPointFiltered(
        Float2 &p_position,
        Delaunator &p_delaunator,
        vector<Float2> &p_delaunatorPoints,
        vector<int> &p_trianglesWalkability,
        bool p_require_walkable)
    {
        int ix = GetGridIndexX(p_position);
        int iy = GetGridIndexY(p_position);

        if (ix > -1 && ix < resolution && iy > -1 && iy < resolution)
        {
            int k = ix * resolution + iy;

            int start = trianglesStart[k];
            int count = trianglesCount[k];

            for (int i = 0; i < count; i++)
            {
                int triangle = trianglesByCells[start + i];
                bool is_walkable = p_trianglesWalkability[triangle] == -1;

                if (is_walkable == p_require_walkable)
                {
                    int e0 = 3 * triangle;
                    int ip1 = p_delaunator.triangles[e0];
                    int ip2 = p_delaunator.triangles[e0 + 1];
                    int ip3 = p_delaunator.triangles[e0 + 2];

                    if (VectorUtils::PointInTriangle(p_position, p_delaunatorPoints[ip1], p_delaunatorPoints[ip2], p_delaunatorPoints[ip3]))
                    {
                        return triangle;
                    }
                }
            }
        }

        return -1;
    }

    int TriangulationGridSearch::FindWalkableTriangleForPoint(
        Float2 &p_position,
        Delaunator &p_delaunator,
        vector<Float2> &p_delaunatorPoints,
        vector<int> &p_trianglesWalkability)
    {
        return FindTriangleForPointFiltered(p_position, p_delaunator, p_delaunatorPoints, p_trianglesWalkability, true);
    }

    int TriangulationGridSearch::FindUnwalkableTriangleForPoint(
        Float2 &p_position,
        Delaunator &p_delaunator,
        vector<Float2> &p_delaunatorPoints,
        vector<int> &p_trianglesWalkability)
    {
        return FindTriangleForPointFiltered(p_position, p_delaunator, p_delaunatorPoints, p_trianglesWalkability, false);
    }

    int TriangulationGridSearch::GetGridIndexX(Float2 &position)
    {
        return (int)((position.x - triangulationBounds.minX) / nodeDiameterX);
    }

    int TriangulationGridSearch::GetGridIndexY(Float2 &position)
    {
        return (int)((position.y - triangulationBounds.minY) / nodeDiameterY);
    }
}
