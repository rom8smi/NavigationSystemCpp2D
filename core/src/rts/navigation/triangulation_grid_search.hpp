#ifndef RTS_TRIANGULATION_GRID_SEARCH_HPP
#define RTS_TRIANGULATION_GRID_SEARCH_HPP

#include <vector>
#include "aabb.hpp"
#include "rts/navigation/delaunator/delaunator.hpp"

using namespace std;

namespace rts
{
    struct TriangulationGridSearch
    {
        Aabb triangulationBounds;
        float nodeDiameterX;
        float nodeDiameterY;
        float inverseNodeDiameterX;
        float inverseNodeDiameterY;
        int resolution;

        vector<int> trianglesStart;
        vector<int> trianglesCount;
        vector<int> trianglesByCells;

        vector<int> temp_cell_indices;
        vector<int> temp_triangle_indices;
        vector<int> temp_write_offsets;

        TriangulationGridSearch();
        void BeginCreate(Aabb &p_triangulationBounds, int p_resolution);
        void AddTriangleCell(int cell_index, int triangle_index);
        void FinishCreate();
        static void ClipRowRangeForEdge(
            float col_base,
            float step_y,
            float inv_step_y,
            float eps,
            int &row_min,
            int &row_max);
        void RasterizeTriangle(
            int triangle_index,
            Float2 p1,
            Float2 p2,
            Float2 p3);
        static bool DoesTriangleOverlapCell(
            Float2 p1,
            Float2 p2,
            Float2 p3,
            float cell_min_x,
            float cell_max_x,
            float cell_min_y,
            float cell_max_y);

        void Create(
            Aabb &p_triangulationBounds,
            int p_resolution,
            Delaunator &p_delaunator,
            vector<Float2> &p_delaunatorPoints,
            int p_trianglesCount,
            vector<bool> &p_trianglesMask);
        int FindTriangleForPoint(
            Float2 p_position,
            Delaunator &p_delaunator,
            vector<Float2> &p_delaunatorPoints);
        int FindTriangleForPointFiltered(
            Float2 p_position,
            Delaunator &p_delaunator,
            vector<Float2> &p_delaunatorPoints,
            vector<int> &p_trianglesWalkability,
            bool p_require_walkable);
        int FindWalkableTriangleForPoint(
            Float2 p_position,
            Delaunator &p_delaunator,
            vector<Float2> &p_delaunatorPoints,
            vector<int> &p_trianglesWalkability);
        int FindUnwalkableTriangleForPoint(
            Float2 p_position,
            Delaunator &p_delaunator,
            vector<Float2> &p_delaunatorPoints,
            vector<int> &p_trianglesWalkability);
        int GetGridIndexX(Float2 position);
        int GetGridIndexY(Float2 position);
    };
}

#endif
