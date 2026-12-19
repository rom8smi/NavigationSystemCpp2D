#ifndef RTS_PATHFINDING_HPP
#define RTS_PATHFINDING_HPP

#include "rts/math/float2.hpp"
#include <vector>
#include "heap.hpp"
#include "nav_mesh.hpp"
#include "path.hpp"

using namespace std;

namespace rts
{
    struct Pathfinding
    {
        Heap openSet;
        vector<int> closedSet;
        vector<PathfindingNode> nodes;
        vector<Float2> nodePositions;
        vector<vector<int>> nodeNeighbours;
        int edge_node_neighbour_stride;
        vector<int> edge_node_neighbours;
        vector<int> edge_node_neighbour_counts;
        vector<int> nodeEdgeRefs;
        vector<int> nodeEdgeRefsInverted;
        vector<Float2> edge_node_point_a;
        vector<Float2> edge_node_point_b;
        vector<Float2> node_entry_points;
        vector<PathfindingNode> edge_search_nodes;
        vector<Float2> edge_search_entries;
        vector<int> edge_search_touched_states;
        vector<float> additionalCosts;
        vector<bool> additionalCostsModified;
        vector<int> addedAdditionalCosts;
        vector<int> reusable_walkable_indices;
        vector<bool> reusable_repetitive;
        vector<int> reusable_node_indices_in_triangle;
        vector<int> reusable_waypoint_indices;
        vector<int> reusable_left_portals;
        vector<int> reusable_right_portals;
        vector<Float2> reusable_simplified_waypoints;
        int nodesCount;
        bool useIterations;
        float costIncrement;
        bool triangleEdgesMode;
        bool has_synced_nav_mesh;
        vector<int> free_edge_node_slots;
        vector<int> node_he_a;
        vector<int> node_he_b;
        vector<int> temp_dirty_tri_marks;
        vector<int> temp_dirty_tris;
        int current_dirty_tri_mark;

        Pathfinding();
        void CreateNodes(NavMesh &navMesh);
        void CreateNodesCorners(NavMesh &navMesh);
        void CreateNodesEdges(NavMesh &navMesh);
        void EnsureEdgeSearchBuffers();
        void AddEdgeNodeNeighbour(int node_a, int node_b);
        void RemoveEdgeNodeNeighbour(int node_a, int node_b);
        int AllocateEdgeNodeSlot();
        void RemoveEdgeNodeForHalfedge(int node);
        void MarkDirtyTriangleForEdgeUpdate(int tri);
        void UpdateNodesEdgesIncremental(NavMesh &navMesh);
        Path FindPath(Float2 startPos, Float2 targetPos, NavMesh &navMesh);
        Path FindPathWithOrWithoutIterations(Float2 startPos, Float2 targetPos, NavMesh &navMesh);
        Path FindPathWithIterations(Float2 startPos, Float2 targetPos, NavMesh &navMesh);
        Path FindPathWithoutIterations(Float2 startPos, Float2 targetPos, NavMesh &navMesh);
        Path FindPathToExactTarget(Float2 startPos, Float2 targetPos, NavMesh &navMesh);
        void ClearPathSearch();
        void ClearAdditionalCosts();
        void RetracePath(
            vector<Float2> &waypoints,
            vector<int> &waypointIndices,
            int startNode,
            int endNode);
        void RetraceEdgeStatePath(
            vector<Float2> &waypoints,
            vector<int> &waypointIndices,
            int startState,
            int endState,
            int startNode,
            int targetNode);
        void SimplifyPathEdges(
            vector<Float2> &waypoints,
            vector<int> &waypointIndices,
            int targetTriangle,
            NavMesh &navMesh);
        void SimplifyPathEdgesInner(
            vector<Float2> &waypoints,
            vector<int> &leftPortalsEdgeIndices,
            vector<int> &rightPortalsEdgeIndices,
            NavMesh &navMesh,
            vector<Float2> &simplifiedWaypoints);
        void GetPortalPosition(
            int index,
            int cornerIndex,
            vector<Float2> &waypoints,
            NavMesh &navMesh,
            Float2 &position);
        float Orient2D(Float2 &a, Float2 &b, Float2 &c);
        void SimplifyPathCorners(
            vector<Float2> &waypoints,
            NavMesh &navMesh);
        bool CanWaypointsBeMerged(
            vector<Float2> &waypoints,
            int i,
            NavMesh &navMesh);
        vector<Float2> ReversePath(vector<Float2> &waypoints);
        void ReversePathInPlace(vector<Float2> &waypoints);
        int UpdatePositionNodeEdges(Float2 &position, NavMesh &navMesh, int nodeIndex);
        int UpdatePositionNodeCorners(Float2 &position, NavMesh &navMesh, int nodeIndex);
        float GetDistance(int nodeA, int nodeB);
        static Float2 ComputePortalCrossingPoint(
            Float2 from_point,
            Float2 segment_a,
            Float2 segment_b,
            Float2 target_point);
        static float DistancePointToSegment(
            Float2 point,
            Float2 segment_a,
            Float2 segment_b);
    };
}

#endif
