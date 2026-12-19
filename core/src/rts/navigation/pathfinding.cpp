#include "pathfinding.hpp"
#include "path_utils.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/vector_utils.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    Pathfinding::Pathfinding()
    {
        edge_node_neighbour_stride = 6;
        nodesCount = 0;
        useIterations = true;
        costIncrement = 1.0f;
        triangleEdgesMode = true;
        has_synced_nav_mesh = false;
        current_dirty_tri_mark = 0;
    }

    void Pathfinding::CreateNodes(NavMesh &navMesh)
    {
        useIterations = true;

        if (triangleEdgesMode)
        {
            if (has_synced_nav_mesh &&
                navMesh.use_halfedge_hull_storage &&
                navMesh.last_update_was_incremental &&
                navMesh.pathfinding_needs_sync &&
                navMesh.pathfinding_can_incremental_sync &&
                nodesCount >= 0 &&
                (int)node_he_a.size() == nodesCount + 2)
            {
                useIterations = false;
                UpdateNodesEdgesIncremental(navMesh);
                navMesh.pathfinding_needs_sync = false;
                navMesh.pathfinding_can_incremental_sync = false;
                return;
            }
            CreateNodesEdges(navMesh);
        }
        else
        {
            CreateNodesCorners(navMesh);
        }
    }

    void Pathfinding::CreateNodesCorners(NavMesh &navMesh)
    {
        navMesh.EnsureLegacyDerivedArrays();
        costIncrement = 1.0f;
        free_edge_node_slots.clear();
        node_he_a.clear();
        node_he_b.clear();
        has_synced_nav_mesh = true;
        navMesh.pathfinding_needs_sync = false;
        navMesh.pathfinding_can_incremental_sync = false;
        openSet.Clear(nodes);
        nodes.clear();
        nodePositions.clear();
        nodeNeighbours.clear();
        edge_node_neighbours.clear();
        edge_node_neighbour_counts.clear();
        additionalCosts.clear();
        additionalCostsModified.clear();
        nodeEdgeRefsInverted.clear();
        nodeEdgeRefs.clear();
        edge_node_point_a.clear();
        edge_node_point_b.clear();
        node_entry_points.clear();
        edge_search_nodes.clear();
        edge_search_entries.clear();
        edge_search_touched_states.clear();

        int all_points_count = navMesh.allPoints.size();
        for (int i = 0; i < all_points_count; i++)
        {
            nodes.push_back(PathfindingNode{
                .gCost = 0,
                .hCost = 0,
                .parent = -1,
                .heapIndex = -1,
                .isInClosedSet = false});

            nodePositions.push_back(navMesh.allPoints[i]);
            nodeNeighbours.push_back(vector<int>());
            additionalCosts.push_back(0.0f);
            additionalCostsModified.push_back(false);
        }

        vector<DelaunatorEdge> edges = navMesh.allEdges;

        int edges_count = edges.size();
        for (int i = 0; i < edges_count; i++)
        {
            int p = edges[i].p;
            int q = edges[i].q;

            if (navMesh.edgesWalkability[edges[i].index])
            {
                nodeNeighbours[p].push_back(q);
                nodeNeighbours[q].push_back(p);
            }
        }

        nodesCount = nodes.size();

        for (int i = 0; i < 2; i++)
        {
            nodes.push_back(PathfindingNode());
            nodePositions.push_back(Float2(0.0f, 0.0f));
            nodeNeighbours.push_back(vector<int>());
            additionalCosts.push_back(0.0f);
            additionalCostsModified.push_back(false);
        }
    }

    void Pathfinding::CreateNodesEdges(NavMesh &navMesh)
    {
        useIterations = false;
        costIncrement = 1.0f;
        edge_node_neighbour_stride = 6;
        openSet.Clear(nodes);
        nodes.clear();
        nodePositions.clear();
        nodeNeighbours.clear();
        edge_node_neighbours.clear();
        edge_node_neighbour_counts.clear();
        additionalCosts.clear();
        additionalCostsModified.clear();
        nodeEdgeRefsInverted.clear();
        edge_node_point_a.clear();
        edge_node_point_b.clear();
        node_entry_points.clear();
        edge_search_touched_states.clear();
        free_edge_node_slots.clear();
        node_he_a.clear();
        node_he_b.clear();

        nodeEdgeRefs.resize(navMesh.delaunator.trianglesLen);

        for (int i = 0; i < navMesh.delaunator.trianglesLen; i++)
        {
            nodeEdgeRefs[i] = -1;
        }

        int trianglesCount = navMesh.delaunator.trianglesLen / 3;

        for (int t = 0; t < trianglesCount; t++)
        {
            if (navMesh.trianglesWalkability[t] != -2)
            {
                reusable_walkable_indices.clear();
                reusable_repetitive.clear();

                for (int i = 0; i < 3; i++)
                {
                    int e = t * 3 + i;
                    int opposite = navMesh.delaunator.halfedges[e];

                    if (opposite != -1)
                    {
                        if (navMesh.trianglesWalkability[Delaunator::TriangleOfEdge(e)] == -1 &&
                            navMesh.trianglesWalkability[Delaunator::TriangleOfEdge(opposite)] == -1)
                        {
                            reusable_walkable_indices.push_back(i);
                            if (e > opposite)
                            {
                                reusable_repetitive.push_back(true);
                            }
                            else
                            {
                                reusable_repetitive.push_back(false);
                            }
                        }
                    }
                }

                int walkableIndicesCount = reusable_walkable_indices.size();
                reusable_node_indices_in_triangle.resize(walkableIndicesCount);

                for (int i = 0; i < walkableIndicesCount; i++)
                {
                    if (reusable_repetitive[i])
                    {
                        int e = t * 3 + reusable_walkable_indices[i];
                        int opposite = navMesh.delaunator.halfedges[e];

                        reusable_node_indices_in_triangle[i] = nodeEdgeRefs[opposite];
                    }
                    else
                    {
                        int e = t * 3 + reusable_walkable_indices[i];
                        int opposite = navMesh.delaunator.halfedges[e];

                        int p = navMesh.delaunator.triangles[e];
                        int q = navMesh.delaunator.triangles[Delaunator::NextHalfedge(e)];

                        Float2 pointP = navMesh.allPoints[p];
                        Float2 pointQ = navMesh.allPoints[q];
                        Float2 center = (pointP + pointQ) * 0.5f;

                        int currentNodesCount = nodes.size();
                        reusable_node_indices_in_triangle[i] = currentNodesCount;

                        nodes.push_back(PathfindingNode{
                            .gCost = 0,
                            .hCost = 0,
                            .parent = -1,
                            .heapIndex = -1,
                            .isInClosedSet = false});
                        nodePositions.push_back(center);
                        edge_node_point_a.push_back(pointP);
                        edge_node_point_b.push_back(pointQ);
                        node_entry_points.push_back(center);
                        edge_node_neighbour_counts.push_back(0);
                        for (int s = 0; s < edge_node_neighbour_stride; s++)
                        {
                            edge_node_neighbours.push_back(-1);
                        }
                        additionalCosts.push_back(0.0f);
                        additionalCostsModified.push_back(false);
                        nodeEdgeRefsInverted.push_back(e);
                        node_he_a.push_back(e);
                        node_he_b.push_back(opposite);
                        nodeEdgeRefs[e] = currentNodesCount;
                        nodeEdgeRefs[opposite] = currentNodesCount;
                    }
                }

                for (int i = 0; i < walkableIndicesCount; i++)
                {
                    for (int j = i + 1; j < walkableIndicesCount; j++)
                    {
                        int nodeA = reusable_node_indices_in_triangle[i];
                        int nodeB = reusable_node_indices_in_triangle[j];
                        AddEdgeNodeNeighbour(nodeA, nodeB);
                        AddEdgeNodeNeighbour(nodeB, nodeA);
                    }
                }
            }
        }

        nodesCount = nodes.size();

        for (int i = 0; i < 2; i++)
        {
            nodes.push_back(PathfindingNode());
            nodePositions.push_back(Float2(0.0f, 0.0f));
            edge_node_point_a.push_back(Float2(0.0f, 0.0f));
            edge_node_point_b.push_back(Float2(0.0f, 0.0f));
            node_entry_points.push_back(Float2(0.0f, 0.0f));
            edge_node_neighbour_counts.push_back(0);
            for (int s = 0; s < edge_node_neighbour_stride; s++)
            {
                edge_node_neighbours.push_back(-1);
            }
            additionalCosts.push_back(0.0f);
            additionalCostsModified.push_back(false);
            nodeEdgeRefsInverted.push_back(-1);
            node_he_a.push_back(-1);
            node_he_b.push_back(-1);
        }

        has_synced_nav_mesh = true;
        navMesh.pathfinding_needs_sync = false;
        navMesh.pathfinding_can_incremental_sync = false;
        EnsureEdgeSearchBuffers();
    }

    void Pathfinding::EnsureEdgeSearchBuffers()
    {
        int required = nodesCount * 2 + 2;
        int current_size = edge_search_nodes.size();
        if (current_size < required)
        {
            edge_search_nodes.resize(required);
            for (int i = current_size; i < required; i++)
            {
                edge_search_nodes[i] = PathfindingNode{
                    .gCost = 0.0f,
                    .hCost = 0.0f,
                    .parent = -1,
                    .heapIndex = -1,
                    .isInClosedSet = false};
            }
            edge_search_entries.resize(required, Float2(0.0f, 0.0f));
        }
    }

    void Pathfinding::AddEdgeNodeNeighbour(int node_a, int node_b)
    {
        int base = node_a * edge_node_neighbour_stride;
        int count = edge_node_neighbour_counts[node_a];
        for (int i = 0; i < count; i++)
        {
            if (edge_node_neighbours[base + i] == node_b)
            {
                return;
            }
        }
        if (count < edge_node_neighbour_stride)
        {
            edge_node_neighbours[base + count] = node_b;
            edge_node_neighbour_counts[node_a] = count + 1;
        }
    }

    void Pathfinding::RemoveEdgeNodeNeighbour(int node_a, int node_b)
    {
        if (node_a < 0 || node_a >= nodesCount)
        {
            return;
        }
        int base = node_a * edge_node_neighbour_stride;
        int count = edge_node_neighbour_counts[node_a];
        for (int i = 0; i < count; i++)
        {
            if (edge_node_neighbours[base + i] == node_b)
            {
                int last_idx = count - 1;
                if (i != last_idx)
                {
                    edge_node_neighbours[base + i] = edge_node_neighbours[base + last_idx];
                }
                edge_node_neighbours[base + last_idx] = -1;
                edge_node_neighbour_counts[node_a] = last_idx;
                return;
            }
        }
    }

    int Pathfinding::AllocateEdgeNodeSlot()
    {
        if (free_edge_node_slots.size() > 0)
        {
            int slot = free_edge_node_slots.back();
            free_edge_node_slots.pop_back();
            nodes[slot] = PathfindingNode{
                .gCost = 0,
                .hCost = 0,
                .parent = -1,
                .heapIndex = -1,
                .isInClosedSet = false};
            edge_node_neighbour_counts[slot] = 0;
            int base = slot * edge_node_neighbour_stride;
            for (int s = 0; s < edge_node_neighbour_stride; s++)
            {
                edge_node_neighbours[base + s] = -1;
            }
            additionalCosts[slot] = 0.0f;
            additionalCostsModified[slot] = false;
            return slot;
        }

        // Preserve 2 sentinel slots at [nodesCount, nodesCount + 1].
        int new_slot = nodesCount;
        int old_s0 = nodesCount;
        int old_s1 = nodesCount + 1;
        nodes.push_back(nodes[old_s1]);
        nodePositions.push_back(nodePositions[old_s1]);
        edge_node_point_a.push_back(edge_node_point_a[old_s1]);
        edge_node_point_b.push_back(edge_node_point_b[old_s1]);
        node_entry_points.push_back(node_entry_points[old_s1]);
        edge_node_neighbour_counts.push_back(0);
        for (int s = 0; s < edge_node_neighbour_stride; s++)
        {
            edge_node_neighbours.push_back(-1);
        }
        additionalCosts.push_back(additionalCosts[old_s1]);
        additionalCostsModified.push_back(additionalCostsModified[old_s1]);
        nodeEdgeRefsInverted.push_back(-1);
        node_he_a.push_back(-1);
        node_he_b.push_back(-1);

        nodes[old_s1] = nodes[old_s0];
        nodePositions[old_s1] = nodePositions[old_s0];
        edge_node_point_a[old_s1] = edge_node_point_a[old_s0];
        edge_node_point_b[old_s1] = edge_node_point_b[old_s0];
        node_entry_points[old_s1] = node_entry_points[old_s0];
        edge_node_neighbour_counts[old_s1] = 0;
        additionalCosts[old_s1] = additionalCosts[old_s0];
        additionalCostsModified[old_s1] = additionalCostsModified[old_s0];
        nodeEdgeRefsInverted[old_s1] = -1;
        node_he_a[old_s1] = -1;
        node_he_b[old_s1] = -1;

        nodes[new_slot] = PathfindingNode{
            .gCost = 0,
            .hCost = 0,
            .parent = -1,
            .heapIndex = -1,
            .isInClosedSet = false};
        edge_node_neighbour_counts[new_slot] = 0;
        int base = new_slot * edge_node_neighbour_stride;
        for (int s = 0; s < edge_node_neighbour_stride; s++)
        {
            edge_node_neighbours[base + s] = -1;
        }
        additionalCosts[new_slot] = 0.0f;
        additionalCostsModified[new_slot] = false;
        nodeEdgeRefsInverted[new_slot] = -1;
        node_he_a[new_slot] = -1;
        node_he_b[new_slot] = -1;

        nodesCount++;
        EnsureEdgeSearchBuffers();
        return new_slot;
    }

    void Pathfinding::MarkDirtyTriangleForEdgeUpdate(int tri)
    {
        if (tri >= 0)
        {
            if (tri >= (int)temp_dirty_tri_marks.size())
            {
                temp_dirty_tri_marks.resize(tri + 1, 0);
            }
            if (temp_dirty_tri_marks[tri] != current_dirty_tri_mark)
            {
                temp_dirty_tri_marks[tri] = current_dirty_tri_mark;
                temp_dirty_tris.push_back(tri);
            }
        }
    }

    void Pathfinding::RemoveEdgeNodeForHalfedge(int node)
    {
        if (node < 0 || node >= nodesCount)
        {
            return;
        }
        int ha = node_he_a[node];
        int hb = node_he_b[node];
        if (ha == -1 && hb == -1)
        {
            return;
        }
        int base = node * edge_node_neighbour_stride;
        int count = edge_node_neighbour_counts[node];
        for (int i = 0; i < count; i++)
        {
            int nb = edge_node_neighbours[base + i];
            if (nb >= 0)
            {
                RemoveEdgeNodeNeighbour(nb, node);
            }
            edge_node_neighbours[base + i] = -1;
        }
        edge_node_neighbour_counts[node] = 0;
        if (ha >= 0)
        {
            if (ha < (int)nodeEdgeRefs.size() && nodeEdgeRefs[ha] == node)
            {
                nodeEdgeRefs[ha] = -1;
            }
            MarkDirtyTriangleForEdgeUpdate(ha / 3);
        }
        if (hb >= 0)
        {
            if (hb < (int)nodeEdgeRefs.size() && nodeEdgeRefs[hb] == node)
            {
                nodeEdgeRefs[hb] = -1;
            }
            MarkDirtyTriangleForEdgeUpdate(hb / 3);
        }
        nodeEdgeRefsInverted[node] = -1;
        node_he_a[node] = -1;
        node_he_b[node] = -1;
        free_edge_node_slots.push_back(node);
    }

    void Pathfinding::UpdateNodesEdgesIncremental(NavMesh &navMesh)
    {
        if (triangleEdgesMode)
        {
            openSet.Clear(edge_search_nodes);
            int touched_count = edge_search_touched_states.size();
            for (int i = 0; i < touched_count; i++)
            {
                int state_idx = edge_search_touched_states[i];
                if (state_idx >= 0 && state_idx < (int)edge_search_nodes.size())
                {
                    edge_search_nodes[state_idx].gCost = 0.0f;
                    edge_search_nodes[state_idx].hCost = 0.0f;
                    edge_search_nodes[state_idx].parent = -1;
                    edge_search_nodes[state_idx].heapIndex = -1;
                    edge_search_nodes[state_idx].isInClosedSet = false;
                }
            }
            edge_search_touched_states.clear();
        }
        else
        {
            openSet.Clear(nodes);
        }
        ClearAdditionalCosts();

        int he_count = navMesh.delaunator.trianglesLen;
        if ((int)nodeEdgeRefs.size() < he_count)
        {
            nodeEdgeRefs.resize(he_count, -1);
        }

        temp_dirty_tris.clear();
        current_dirty_tri_mark++;
        if (current_dirty_tri_mark <= 0 || current_dirty_tri_mark > 2000000000)
        {
            current_dirty_tri_mark = 1;
            int m_count = temp_dirty_tri_marks.size();
            for (int i = 0; i < m_count; i++)
            {
                temp_dirty_tri_marks[i] = 0;
            }
        }

        int rem_count = navMesh.tiled_fixed_point_builder.last_removed_triangles.size();
        for (int i = 0; i < rem_count; i++)
        {
            MarkDirtyTriangleForEdgeUpdate(navMesh.tiled_fixed_point_builder.last_removed_triangles[i]);
        }
        int add_count = navMesh.tiled_fixed_point_builder.last_added_triangles.size();
        for (int i = 0; i < add_count; i++)
        {
            MarkDirtyTriangleForEdgeUpdate(navMesh.tiled_fixed_point_builder.last_added_triangles[i]);
        }

        int i_dirty = 0;
        int max_dirty_steps = navMesh.trianglesWalkability.size() + 64;
        while (i_dirty < (int)temp_dirty_tris.size() && i_dirty < max_dirty_steps)
        {
            int tri = temp_dirty_tris[i_dirty];
            int e0 = tri * 3;
            for (int k = 0; k < 3; k++)
            {
                int e = e0 + k;
                if (e >= 0 && e < (int)nodeEdgeRefs.size())
                {
                    int existing = nodeEdgeRefs[e];
                    if (existing != -1)
                    {
                        RemoveEdgeNodeForHalfedge(existing);
                    }
                }
            }
            i_dirty++;
        }
        if (i_dirty >= max_dirty_steps)
        {
            Debug::log("Pathfinding UpdateNodesEdgesIncremental dirty loop limit reached");
        }

        int tri_cap = navMesh.trianglesWalkability.size();
        int dirty_count = temp_dirty_tris.size();
        for (int i = 0; i < dirty_count; i++)
        {
            int tri = temp_dirty_tris[i];
            if (tri >= 0 && tri < tri_cap && navMesh.trianglesWalkability[tri] == -1)
            {
                reusable_node_indices_in_triangle.clear();
                int e0 = tri * 3;
                for (int k = 0; k < 3; k++)
                {
                    int e = e0 + k;
                    int opp = navMesh.delaunator.halfedges[e];
                    if (opp >= 0 && navMesh.trianglesWalkability[opp / 3] == -1)
                    {
                        int node = nodeEdgeRefs[e];
                        if (node == -1)
                        {
                            int p = navMesh.delaunator.triangles[e];
                            int q = navMesh.delaunator.triangles[Delaunator::NextHalfedge(e)];
                            Float2 pointP = navMesh.allPoints[p];
                            Float2 pointQ = navMesh.allPoints[q];
                            Float2 center = (pointP + pointQ) * 0.5f;
                            node = AllocateEdgeNodeSlot();
                            nodePositions[node] = center;
                            edge_node_point_a[node] = pointP;
                            edge_node_point_b[node] = pointQ;
                            node_entry_points[node] = center;
                            nodeEdgeRefsInverted[node] = e;
                            node_he_a[node] = e;
                            node_he_b[node] = opp;
                            nodeEdgeRefs[e] = node;
                            nodeEdgeRefs[opp] = node;
                        }
                        reusable_node_indices_in_triangle.push_back(node);
                    }
                }

                int nodes_in_tri = reusable_node_indices_in_triangle.size();
                for (int a = 0; a < nodes_in_tri; a++)
                {
                    for (int b = a + 1; b < nodes_in_tri; b++)
                    {
                        int nodeA = reusable_node_indices_in_triangle[a];
                        int nodeB = reusable_node_indices_in_triangle[b];
                        AddEdgeNodeNeighbour(nodeA, nodeB);
                        AddEdgeNodeNeighbour(nodeB, nodeA);
                    }
                }
            }
        }

        has_synced_nav_mesh = true;
        navMesh.pathfinding_needs_sync = false;
        navMesh.pathfinding_can_incremental_sync = false;
        EnsureEdgeSearchBuffers();
    }

    Path Pathfinding::FindPath(Float2 startPos, Float2 targetPos, NavMesh &navMesh)
    {
        Path path = FindPathWithOrWithoutIterations(startPos, targetPos, navMesh);

        if (!path.success && path.lowestHCostNode < nodesCount)
        {
            int lowestCostNode = path.lowestHCostNode;
            Float2 newTargetPos = nodePositions[lowestCostNode];

            if (triangleEdgesMode)
            {
                int e = nodeEdgeRefsInverted[lowestCostNode];
                if (e != -1)
                {
                    int p = navMesh.delaunator.triangles[e];
                    int q = navMesh.delaunator.triangles[Delaunator::NextHalfedge(e)];

                    Float2 newTargetPosP = navMesh.FindNearestObstacleHullEdgePointToTarget(p, newTargetPos, targetPos);
                    Float2 newTargetPosQ = navMesh.FindNearestObstacleHullEdgePointToTarget(q, newTargetPos, targetPos);

                    float distanceSqrP = (newTargetPosP - targetPos).length_squared();
                    float distanceSqrQ = (newTargetPosQ - targetPos).length_squared();

                    if (distanceSqrP < distanceSqrQ)
                    {
                        newTargetPos = newTargetPosP;
                        lowestCostNode = p;
                    }
                    else
                    {
                        newTargetPos = newTargetPosQ;
                        lowestCostNode = q;
                    }
                }
            }

            newTargetPos = navMesh.FindNearestObstacleHullEdgePointToTarget(lowestCostNode, newTargetPos, targetPos);
            if (navMesh.FindWalkableTriangleForPoint(newTargetPos) == -1)
            {
                Float2 inwardReference = nodePositions[path.lowestHCostNode];
                Float2 toInward = inwardReference - newTargetPos;
                float toInwardLength = toInward.length();
                if (toInwardLength > 1e-5f)
                {
                    float nudge = MathUtils::min(0.05f, toInwardLength * 0.5f);
                    newTargetPos = newTargetPos + toInward * (nudge / toInwardLength);
                }
            }
            path = FindPathWithOrWithoutIterations(startPos, newTargetPos, navMesh);
        }

        return path;
    }

    Path Pathfinding::FindPathWithOrWithoutIterations(Float2 startPos, Float2 targetPos, NavMesh &navMesh)
    {
        if (useIterations)
        {
            return FindPathWithIterations(startPos, targetPos, navMesh);
        }
        return FindPathWithoutIterations(startPos, targetPos, navMesh);
    }

    Path Pathfinding::FindPathWithIterations(Float2 startPos, Float2 targetPos, NavMesh &navMesh)
    {
        if (navMesh.FindWalkableTriangleForPoint(startPos) == -1)
        {
            startPos = navMesh.TryMoveToWalkableArea(startPos).position;
        }
        for (int i = 0; i < 2; i++)
        {
            targetPos = navMesh.TryMoveToWalkableArea(targetPos).position;
        }

        if (!triangleEdgesMode && nodesCount != navMesh.allPoints.size())
        {
            Debug::log("Pathfinding nodes and triangulation points count does not match: " + to_string(nodesCount) + " " + to_string(navMesh.allPoints.size()));
        }

        vector<Path> paths;
        for (int i = 0; i < 2; i++)
        {
            Path path = FindPathToExactTarget(startPos, targetPos, navMesh);

            if (!path.success || path.waypoints.size() < 2)
            {
                ClearPathSearch();
                ClearAdditionalCosts();
                return path;
            }

            int closed_set_count = closedSet.size();
            for (int j = 0; j < closed_set_count; j++)
            {
                int nodeIndex = closedSet[j];
                additionalCosts[nodeIndex] += costIncrement;

                if (!additionalCostsModified[nodeIndex])
                {
                    addedAdditionalCosts.push_back(nodeIndex);
                    additionalCostsModified[nodeIndex] = true;
                }
            }

            ClearPathSearch();
            paths.push_back(path);
        }

        ClearAdditionalCosts();

        float largestLength = MathUtils::FLOAT_MAX_VALUE;
        Path shortestPath;

        int paths_count = paths.size();
        for (int i = 0; i < paths_count; i++)
        {
            float currentLength = PathUtils::CalculateTotalPathLength(paths[i].waypoints);
            if (currentLength < largestLength)
            {
                largestLength = currentLength;
                shortestPath = paths[i];
            }
        }

        return shortestPath;
    }

    Path Pathfinding::FindPathWithoutIterations(Float2 startPos, Float2 targetPos, NavMesh &navMesh)
    {
        if (navMesh.FindWalkableTriangleForPoint(startPos) == -1)
        {
            startPos = navMesh.TryMoveToWalkableArea(startPos).position;
        }
        for (int i = 0; i < 2; i++)
        {
            targetPos = navMesh.TryMoveToWalkableArea(targetPos).position;
        }

        if (!triangleEdgesMode && nodesCount != navMesh.allPoints.size())
        {
            Debug::log("Pathfinding nodes and triangulation points count does not match: " + to_string(nodesCount) + " " + to_string(navMesh.allPoints.size()));
        }
        Path path = FindPathToExactTarget(startPos, targetPos, navMesh);
        ClearPathSearch();
        return path;
    }

    Path Pathfinding::FindPathToExactTarget(Float2 startPos, Float2 targetPos, NavMesh &navMesh)
    {
        int startNode = nodesCount;
        int targetNode = nodesCount + 1;

        int startTriangle;
        int targetTriangle;

        if (triangleEdgesMode)
        {
            startTriangle = UpdatePositionNodeEdges(startPos, navMesh, startNode);
            targetTriangle = UpdatePositionNodeEdges(targetPos, navMesh, targetNode);
            node_entry_points[startNode] = startPos;
            node_entry_points[targetNode] = targetPos;
        }
        else
        {
            startTriangle = UpdatePositionNodeCorners(startPos, navMesh, startNode);
            targetTriangle = UpdatePositionNodeCorners(targetPos, navMesh, targetNode);
        }

        bool pathSuccess = false;
        float lowestHCost = MathUtils::FLOAT_MAX_VALUE;
        PathfindingNode node;

        int lowestHCostNode = startNode;

        if (startTriangle != -1 && targetTriangle != -1)
        {
            if (startTriangle == targetTriangle || navMesh.CanPointsBeReachedInStraightLine(startPos, targetPos))
            {
                if (triangleEdgesMode)
                {
                    openSet.Clear(edge_search_nodes);
                }
                else
                {
                    openSet.Clear(nodes);
                }
                closedSet.clear();

                return Path{
                    .waypoints = vector<Float2>{targetPos},
                    .success = true,
                    .lowestHCostNode = lowestHCostNode};
            }

            if (triangleEdgesMode)
            {
                EnsureEdgeSearchBuffers();
                int startState = nodesCount * 2;
                int targetState = nodesCount * 2 + 1;
                edge_search_touched_states.clear();

                edge_search_nodes[startState] = PathfindingNode{
                    .gCost = 0.0f,
                    .hCost = 0.0f,
                    .parent = -1,
                    .heapIndex = -1,
                    .isInClosedSet = false};
                edge_search_entries[startState] = startPos;
                edge_search_entries[targetState] = targetPos;
                edge_search_touched_states.push_back(startState);
                openSet.Add(startState, edge_search_nodes);

                int max_astar_iterations = (nodesCount * 2 + 2) * 4 + 64;
                int astar_iterations = 0;

                while (openSet.count > 0)
                {
                    if (astar_iterations >= max_astar_iterations)
                    {
                        Debug::log("Pathfinding A* loop limit reached");
                        break;
                    }
                    astar_iterations++;

                    int curState = openSet.RemoveFirst(edge_search_nodes);
                    edge_search_nodes[curState].isInClosedSet = true;

                    if (curState == targetState)
                    {
                        pathSuccess = true;
                        break;
                    }

                    int curEdge = (curState == startState) ? startNode : (curState >> 1);
                    Float2 curEntry = edge_search_entries[curState];
                    if (curEdge < nodesCount)
                    {
                        closedSet.push_back(curEdge);
                    }

                    int parentEdge = -1;
                    if (curState != startState)
                    {
                        int curParent = edge_search_nodes[curState].parent;
                        if (curParent >= 0 && curParent != startState)
                        {
                            parentEdge = curParent >> 1;
                        }
                    }

                    int neighboursCount = edge_node_neighbour_counts[curEdge];
                    int edgeNeighboursOffset = curEdge * edge_node_neighbour_stride;

                    for (int i = 0; i < neighboursCount; i++)
                    {
                        int nbEdge = edge_node_neighbours[edgeNeighboursOffset + i];
                        if (nbEdge != startNode && nbEdge != parentEdge)
                        {
                            if (nbEdge == targetNode)
                            {
                                if (!edge_search_nodes[targetState].isInClosedSet)
                                {
                                    float newG = edge_search_nodes[curState].gCost + (targetPos - curEntry).length();
                                    if (edge_search_nodes[targetState].heapIndex == -1 ||
                                        newG < edge_search_nodes[targetState].gCost)
                                    {
                                        if (edge_search_nodes[targetState].heapIndex == -1)
                                        {
                                            edge_search_touched_states.push_back(targetState);
                                        }
                                        edge_search_nodes[targetState].gCost = newG;
                                        edge_search_nodes[targetState].hCost = 0.0f;
                                        edge_search_nodes[targetState].parent = curState;

                                        if (edge_search_nodes[targetState].heapIndex == -1)
                                        {
                                            openSet.Add(targetState, edge_search_nodes);
                                        }
                                        else
                                        {
                                            openSet.UpdateItem(targetState, edge_search_nodes);
                                        }
                                    }
                                }
                            }
                            else
                            {
                                Float2 segA = edge_node_point_a[nbEdge];
                                Float2 segB = edge_node_point_b[nbEdge];
                                Float2 cand0 = segA;
                                Float2 cand1 = segB;
                                if ((targetPos - curEntry).length_squared() > 1e-8f)
                                {
                                    LineSegmentsIntersectionResult intersectionResult = VectorUtils::LineSegmentsIntersection(
                                        curEntry,
                                        targetPos,
                                        segA,
                                        segB);
                                    if (intersectionResult.intersects)
                                    {
                                        float distSqrA = (intersectionResult.intersection - segA).length_squared();
                                        float distSqrB = (intersectionResult.intersection - segB).length_squared();
                                        if (distSqrA <= distSqrB)
                                        {
                                            cand0 = intersectionResult.intersection;
                                        }
                                        else
                                        {
                                            cand1 = intersectionResult.intersection;
                                        }
                                    }
                                }

                                for (int side = 0; side < 2; side++)
                                {
                                    Float2 cand = (side == 0) ? cand0 : cand1;
                                    int nbState = (nbEdge << 1) | side;
                                    if (!edge_search_nodes[nbState].isInClosedSet)
                                    {
                                        float stepCost = (cand - curEntry).length() + 1e-4f;
                                        float newG = edge_search_nodes[curState].gCost + stepCost;
                                        float newH = (targetPos - cand).length();
                                        float newF = newG + newH;
                                        float oldF = edge_search_nodes[nbState].gCost + edge_search_nodes[nbState].hCost;

                                        if (edge_search_nodes[nbState].heapIndex == -1 ||
                                            newF + additionalCosts[curEdge] < oldF)
                                        {
                                            if (edge_search_nodes[nbState].heapIndex == -1)
                                            {
                                                edge_search_touched_states.push_back(nbState);
                                            }
                                            edge_search_nodes[nbState].gCost = newG;
                                            edge_search_nodes[nbState].hCost = newH;
                                            edge_search_nodes[nbState].parent = curState;
                                            edge_search_entries[nbState] = cand;

                                            if (newH < lowestHCost)
                                            {
                                                lowestHCost = newH;
                                                lowestHCostNode = nbEdge;
                                            }

                                            if (edge_search_nodes[nbState].heapIndex == -1)
                                            {
                                                openSet.Add(nbState, edge_search_nodes);
                                            }
                                            else
                                            {
                                                openSet.UpdateItem(nbState, edge_search_nodes);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            else
            {
                openSet.Add(startNode, nodes);

                int max_astar_iterations = (int)nodes.size() * 4 + 64;
                int astar_iterations = 0;

                while (openSet.count > 0)
                {
                    if (astar_iterations >= max_astar_iterations)
                    {
                        Debug::log("Pathfinding A* loop limit reached");
                        break;
                    }
                    astar_iterations++;

                    int currentNode = openSet.RemoveFirst(nodes);

                    node = nodes[currentNode];
                    node.isInClosedSet = true;
                    nodes[currentNode] = node;

                    closedSet.push_back(currentNode);

                    if (currentNode == targetNode)
                    {
                        pathSuccess = true;
                        break;
                    }

                    int neighboursCount = nodeNeighbours[currentNode].size();

                    for (int i = 0; i < neighboursCount; i++)
                    {
                        int neighbour = nodeNeighbours[currentNode][i];

                        if (!nodes[neighbour].isInClosedSet)
                        {
                            float stepCost = GetDistance(currentNode, neighbour);
                            float newMovementCostToNeighbour = nodes[currentNode].gCost + stepCost;
                            if (newMovementCostToNeighbour + additionalCosts[currentNode] < nodes[neighbour].gCost || nodes[neighbour].heapIndex == -1)
                            {
                                node = nodes[neighbour];
                                node.gCost = newMovementCostToNeighbour;
                                nodes[neighbour] = node;

                                float hCost = GetDistance(neighbour, targetNode);

                                if (hCost < lowestHCost)
                                {
                                    lowestHCostNode = neighbour;
                                    lowestHCost = hCost;
                                }

                                node = nodes[neighbour];
                                node.hCost = hCost;
                                node.parent = currentNode;
                                nodes[neighbour] = node;

                                if (nodes[neighbour].heapIndex == -1)
                                {
                                    openSet.Add(neighbour, nodes);
                                }
                                else
                                {
                                    openSet.UpdateItem(neighbour, nodes);
                                }
                            }
                        }
                    }
                }
            }
        }

        vector<Float2> waypoints;

        if (pathSuccess)
        {
            reusable_waypoint_indices.clear();
            if (triangleEdgesMode)
            {
                RetraceEdgeStatePath(
                    waypoints,
                    reusable_waypoint_indices,
                    nodesCount * 2,
                    nodesCount * 2 + 1,
                    startNode,
                    targetNode);
                SimplifyPathEdges(waypoints, reusable_waypoint_indices, targetTriangle, navMesh);
            }
            else
            {
                RetracePath(waypoints, reusable_waypoint_indices, startNode, targetNode);
                SimplifyPathCorners(waypoints, navMesh);
            }

            waypoints.erase(waypoints.begin() + waypoints.size() - 1);
            ReversePathInPlace(waypoints);
        }

        return Path{
            .waypoints = waypoints,
            .success = pathSuccess,
            .lowestHCostNode = lowestHCostNode};
    }

    void Pathfinding::ClearPathSearch()
    {
        if (triangleEdgesMode)
        {
            openSet.Clear(edge_search_nodes);
            int touched_count = edge_search_touched_states.size();
            for (int i = 0; i < touched_count; i++)
            {
                int state_idx = edge_search_touched_states[i];
                if (state_idx >= 0 && state_idx < (int)edge_search_nodes.size())
                {
                    edge_search_nodes[state_idx].gCost = 0.0f;
                    edge_search_nodes[state_idx].hCost = 0.0f;
                    edge_search_nodes[state_idx].parent = -1;
                    edge_search_nodes[state_idx].heapIndex = -1;
                    edge_search_nodes[state_idx].isInClosedSet = false;
                }
            }
            edge_search_touched_states.clear();
            closedSet.clear();
        }
        else
        {
            PathfindingNode node;
            int closed_set_count = closedSet.size();
            for (int i = 0; i < closed_set_count; i++)
            {
                int nodeIndex = closedSet[i];

                node = nodes[nodeIndex];
                node.gCost = 0;
                node.hCost = 0;
                node.parent = -1;
                node.heapIndex = -1;
                node.isInClosedSet = false;
                nodes[nodeIndex] = node;
            }

            openSet.Clear(nodes);
            closedSet.clear();
        }

        if (triangleEdgesMode)
        {
            for (int i = nodesCount; i < nodesCount + 2; i++)
            {
                int offset = i * edge_node_neighbour_stride;
                int current_node_neighbours_count = edge_node_neighbour_counts[i];
                for (int j = 0; j < current_node_neighbours_count; j++)
                {
                    int p = edge_node_neighbours[offset + j];
                    if (edge_node_neighbour_counts[p] > 0)
                    {
                        edge_node_neighbour_counts[p]--;
                    }
                }
                edge_node_neighbour_counts[i] = 0;
            }
        }
        else
        {
            for (int i = nodesCount; i < nodesCount + 2; i++)
            {
                int current_node_neighbours_count = nodeNeighbours[i].size();
                for (int j = 0; j < current_node_neighbours_count; j++)
                {
                    int p = nodeNeighbours[i][j];
                    int lastNeighbourNode = nodeNeighbours[p].size() - 1;
                    nodeNeighbours[p].erase(nodeNeighbours[p].begin() + lastNeighbourNode);
                }
                nodeNeighbours[i].clear();
            }
        }
    }

    void Pathfinding::ClearAdditionalCosts()
    {
        int added_additional_costs_count = addedAdditionalCosts.size();
        for (int i = 0; i < added_additional_costs_count; i++)
        {
            int nodeIndex = addedAdditionalCosts[i];
            additionalCosts[nodeIndex] = 0.0f;
            additionalCostsModified[nodeIndex] = false;
        }

        addedAdditionalCosts.clear();
    }

    void Pathfinding::RetracePath(
        vector<Float2> &waypoints,
        vector<int> &waypointIndices,
        int startNode,
        int endNode)
    {
        int currentNode = endNode;
        Float2 waypointPosition;
        int nodes_count = (int)nodes.size();
        int max_steps = nodes_count + 1;
        int steps = 0;

        while (currentNode != startNode)
        {
            if (currentNode < 0 || currentNode >= nodes_count || steps >= max_steps)
            {
                Debug::log("Pathfinding RetracePath loop limit or invalid parent reached");
                break;
            }
            steps++;
            waypointPosition = nodePositions[currentNode];
            waypoints.push_back(waypointPosition);
            waypointIndices.push_back(currentNode);
            currentNode = nodes[currentNode].parent;
        }

        waypointPosition = nodePositions[startNode];
        waypoints.push_back(waypointPosition);
        waypointIndices.push_back(startNode);
    }

    void Pathfinding::RetraceEdgeStatePath(
        vector<Float2> &waypoints,
        vector<int> &waypointIndices,
        int startState,
        int endState,
        int startNode,
        int targetNode)
    {
        int currentState = endState;
        int states_count = edge_search_nodes.size();
        int max_steps = states_count + 1;
        int steps = 0;
        int last_edge_node = -1;

        while (currentState != startState)
        {
            if (currentState < 0 || currentState >= states_count || steps >= max_steps)
            {
                Debug::log("Pathfinding RetraceEdgeStatePath loop limit or invalid parent reached");
                break;
            }
            steps++;
            int edgeNode = (currentState == endState) ? targetNode : (currentState >> 1);
            if (edgeNode != last_edge_node)
            {
                waypoints.push_back(nodePositions[edgeNode]);
                waypointIndices.push_back(edgeNode);
                last_edge_node = edgeNode;
            }
            currentState = edge_search_nodes[currentState].parent;
        }

        waypoints.push_back(nodePositions[startNode]);
        waypointIndices.push_back(startNode);
    }

    void Pathfinding::SimplifyPathEdges(
        vector<Float2> &waypoints,
        vector<int> &waypointIndices,
        int targetTriangle,
        NavMesh &navMesh)
    {
        int waypointIndicesCount = waypointIndices.size();
        if (waypointIndicesCount < 3)
        {
            return;
        }

        reusable_left_portals.resize(waypointIndicesCount);
        reusable_right_portals.resize(waypointIndicesCount);

        reusable_left_portals[0] = -1;
        reusable_right_portals[0] = -1;

        reusable_left_portals[waypointIndicesCount - 1] = -1;
        reusable_right_portals[waypointIndicesCount - 1] = -1;

        int currentTriangle = targetTriangle;

        for (int i = 0; i < waypointIndicesCount - 2; i++)
        {
            int previousWaypointIndex = waypointIndices[i];
            int currentWaypointIndex = waypointIndices[i + 1];
            int nextWaypointIndex = waypointIndices[i + 2];

            int edgeIndex = nodeEdgeRefsInverted[currentWaypointIndex];
            int oppositeIndex = navMesh.delaunator.halfedges[edgeIndex];
            int triEdge = Delaunator::TriangleOfEdge(edgeIndex);
            int triOpp = oppositeIndex >= 0 ? Delaunator::TriangleOfEdge(oppositeIndex) : -1;

            int exitHalfedge = -1;
            if (triEdge == currentTriangle)
            {
                exitHalfedge = edgeIndex;
            }
            else if (triOpp == currentTriangle)
            {
                exitHalfedge = oppositeIndex;
            }

            if (exitHalfedge != -1)
            {
                int nextHalf = Delaunator::NextHalfedge(exitHalfedge);
                int thirdHalf = Delaunator::NextHalfedge(nextHalf);
                int p = navMesh.delaunator.triangles[exitHalfedge];
                int q = navMesh.delaunator.triangles[nextHalf];
                int third = navMesh.delaunator.triangles[thirdHalf];

                Float2 pointP = navMesh.allPoints[p];
                Float2 pointQ = navMesh.allPoints[q];
                Float2 pointThird = navMesh.allPoints[third];

                if ((pointP - pointThird).cross(pointQ - pointThird) > 0.0f)
                {
                    reusable_left_portals[i + 1] = p;
                    reusable_right_portals[i + 1] = q;
                }
                else
                {
                    reusable_left_portals[i + 1] = q;
                    reusable_right_portals[i + 1] = p;
                }

                int nextOppositeHalf = navMesh.delaunator.halfedges[exitHalfedge];
                currentTriangle = nextOppositeHalf >= 0 ? Delaunator::TriangleOfEdge(nextOppositeHalf) : -1;
            }
            else
            {
                Float2 pathDirectionA = (nodePositions[currentWaypointIndex] - nodePositions[previousWaypointIndex]).normalized();
                Float2 pathDirectionB = (nodePositions[nextWaypointIndex] - nodePositions[currentWaypointIndex]).normalized();

                Float2 pathDirection = (pathDirectionA + pathDirectionB) * 0.5f;

                int p = navMesh.delaunator.triangles[edgeIndex];
                int q = navMesh.delaunator.triangles[Delaunator::NextHalfedge(edgeIndex)];

                Float2 perpendicularDirection = navMesh.allPoints[p] - nodePositions[currentWaypointIndex];

                if (pathDirection.cross(perpendicularDirection) < 0.0f)
                {
                    reusable_left_portals[i + 1] = p;
                    reusable_right_portals[i + 1] = q;
                }
                else
                {
                    reusable_left_portals[i + 1] = q;
                    reusable_right_portals[i + 1] = p;
                }

                currentTriangle = -1;
            }
        }

        reusable_simplified_waypoints.clear();

        SimplifyPathEdgesInner(
            waypoints,
            reusable_left_portals,
            reusable_right_portals,
            navMesh,
            reusable_simplified_waypoints);

        waypoints.clear();
        int simplified_waypoints_count = reusable_simplified_waypoints.size();
        for (int i = 0; i < simplified_waypoints_count; i++)
        {
            waypoints.push_back(reusable_simplified_waypoints[i]);
        }
    }

    void Pathfinding::SimplifyPathEdgesInner(
        vector<Float2> &waypoints,
        vector<int> &leftPortalsEdgeIndices,
        vector<int> &rightPortalsEdgeIndices,
        NavMesh &navMesh,
        vector<Float2> &simplifiedWaypoints)
    {
        int totalPoints = waypoints.size();
        Float2 apexPosition = waypoints[0];

        simplifiedWaypoints.push_back(apexPosition);

        int apexIndex = 0;
        int leftIndex = 0;
        int rightIndex = 0;

        int apexCornerIndex = -1;
        int lastAddedCornerIndex = -1;

        for (int i = 1; i < totalPoints; i++)
        {
            bool apex_updated = false;
            int currentLeftCornerIndex = leftPortalsEdgeIndices[i];
            int currentRightCornerIndex = rightPortalsEdgeIndices[i];

            int activeLeftCornerIndex = leftPortalsEdgeIndices[leftIndex];
            int activeRightCornerIndex = rightPortalsEdgeIndices[rightIndex];

            Float2 currentRightPosition;
            GetPortalPosition(i, currentRightCornerIndex, waypoints, navMesh, currentRightPosition);

            Float2 activeRightPosition;
            GetPortalPosition(rightIndex, activeRightCornerIndex, waypoints, navMesh, activeRightPosition);

            bool isRightTightening = (rightIndex == apexIndex) ||
                                     (Orient2D(apexPosition, activeRightPosition, currentRightPosition) <= 0.0f);

            if (isRightTightening)
            {
                bool sameAsLeft = (currentRightCornerIndex != -1 && currentRightCornerIndex == activeLeftCornerIndex);
                bool sameAsApex = (currentRightCornerIndex != -1 && apexCornerIndex != -1 && currentRightCornerIndex == apexCornerIndex);

                Float2 activeLeftPosition;
                GetPortalPosition(leftIndex, activeLeftCornerIndex, waypoints, navMesh, activeLeftPosition);

                if (rightIndex == apexIndex || sameAsLeft || sameAsApex ||
                    Orient2D(apexPosition, activeLeftPosition, currentRightPosition) >= 0.0f)
                {
                    rightIndex = i;
                }
                else
                {
                    int leftCornerIndex = activeLeftCornerIndex;

                    if (leftCornerIndex < 0 || leftCornerIndex != lastAddedCornerIndex)
                    {
                        simplifiedWaypoints.push_back(activeLeftPosition);
                        lastAddedCornerIndex = leftCornerIndex;
                    }

                    apexPosition = activeLeftPosition;
                    apexIndex = leftIndex;
                    apexCornerIndex = leftCornerIndex;

                    leftIndex = apexIndex;
                    rightIndex = apexIndex;

                    i = apexIndex;
                    apex_updated = true;
                }
            }

            if (!apex_updated)
            {
                Float2 currentLeftPosition;
                GetPortalPosition(i, currentLeftCornerIndex, waypoints, navMesh, currentLeftPosition);

                Float2 activeLeftPositionCurrent;
                GetPortalPosition(leftIndex, activeLeftCornerIndex, waypoints, navMesh, activeLeftPositionCurrent);

                bool isLeftTightening = (leftIndex == apexIndex) ||
                                        (Orient2D(apexPosition, activeLeftPositionCurrent, currentLeftPosition) >= 0.0f);

                if (isLeftTightening)
                {
                    bool sameAsRight = (currentLeftCornerIndex != -1 && currentLeftCornerIndex == activeRightCornerIndex);
                    bool sameAsApex = (currentLeftCornerIndex != -1 && apexCornerIndex != -1 && currentLeftCornerIndex == apexCornerIndex);

                    Float2 activeRightPositionCurrent;
                    GetPortalPosition(rightIndex, activeRightCornerIndex, waypoints, navMesh, activeRightPositionCurrent);

                    if (leftIndex == apexIndex || sameAsRight || sameAsApex ||
                        Orient2D(apexPosition, activeRightPositionCurrent, currentLeftPosition) <= 0.0f)
                    {
                        leftIndex = i;
                    }
                    else
                    {
                        int rightCornerIndex = activeRightCornerIndex;

                        if (rightCornerIndex < 0 || rightCornerIndex != lastAddedCornerIndex)
                        {
                            simplifiedWaypoints.push_back(activeRightPositionCurrent);
                            lastAddedCornerIndex = rightCornerIndex;
                        }

                        apexPosition = activeRightPositionCurrent;
                        apexIndex = rightIndex;
                        apexCornerIndex = rightCornerIndex;

                        leftIndex = apexIndex;
                        rightIndex = apexIndex;

                        i = apexIndex;
                    }
                }
            }
        }

        if (apexIndex < totalPoints - 1)
        {
            simplifiedWaypoints.push_back(waypoints[totalPoints - 1]);
        }
    }

    void Pathfinding::GetPortalPosition(
        int index,
        int cornerIndex,
        vector<Float2> &waypoints,
        NavMesh &navMesh,
        Float2 &position)
    {
        position = cornerIndex >= 0 ? navMesh.allPoints[cornerIndex] : waypoints[index];
    }

    float Pathfinding::Orient2D(Float2 &a, Float2 &b, Float2 &c)
    {
        Float2 ba = b - a;
        Float2 ca = c - a;
        return ba.cross(ca);
    }

    void Pathfinding::SimplifyPathCorners(
        vector<Float2> &waypoints,
        NavMesh &navMesh)
    {
        vector<bool> mergeConsidered;
        vector<float> straightLineDistancesSqr;

        int merge_considered_count = waypoints.size() - 2;
        mergeConsidered.resize(merge_considered_count);
        straightLineDistancesSqr.resize(merge_considered_count);

        for (int i = 0; i < merge_considered_count; i++)
        {
            mergeConsidered[i] = false;
            straightLineDistancesSqr[i] = (waypoints[i] - waypoints[i + 2]).length_squared();
        }

        bool mergeFound = true;
        int max_merge_iterations = (int)waypoints.size() * 8 + 64;
        int merge_iterations = 0;

        while (mergeFound)
        {
            if (merge_iterations >= max_merge_iterations)
            {
                Debug::log("Pathfinding SimplifyPathCorners loop limit reached");
                break;
            }
            merge_iterations++;
            mergeFound = false;
            float largestDistanceSqr = 0.0f;
            int largestDistanceSqrIndex = -1;

            int straight_line_distances_sqr_count = straightLineDistancesSqr.size();
            for (int i = 0; i < straight_line_distances_sqr_count; i++)
            {
                if (!mergeConsidered[i])
                {
                    if (straightLineDistancesSqr[i] > largestDistanceSqr)
                    {
                        largestDistanceSqr = straightLineDistancesSqr[i];
                        largestDistanceSqrIndex = i;
                        mergeFound = true;
                    }
                }
            }

            if (mergeFound)
            {
                mergeConsidered[largestDistanceSqrIndex] = true;
                if (CanWaypointsBeMerged(waypoints, largestDistanceSqrIndex, navMesh))
                {
                    int removalIndex = largestDistanceSqrIndex + 1;

                    waypoints.erase(waypoints.begin() + removalIndex);

                    mergeConsidered.erase(mergeConsidered.begin() + largestDistanceSqrIndex);
                    straightLineDistancesSqr.erase(straightLineDistancesSqr.begin() + largestDistanceSqrIndex);

                    int waypointsSize = waypoints.size();
                    if (removalIndex - 1 >= 0 && removalIndex + 1 < waypointsSize)
                    {
                        straightLineDistancesSqr[largestDistanceSqrIndex] = (waypoints[removalIndex - 1] - waypoints[removalIndex + 1]).length_squared();
                        mergeConsidered[largestDistanceSqrIndex] = false;
                    }
                    if (removalIndex - 2 >= 0 && removalIndex < waypointsSize)
                    {
                        straightLineDistancesSqr[largestDistanceSqrIndex - 1] = (waypoints[removalIndex - 2] - waypoints[removalIndex]).length_squared();
                        mergeConsidered[largestDistanceSqrIndex - 1] = false;
                    }
                }
            }
        }
    }

    bool Pathfinding::CanWaypointsBeMerged(
        vector<Float2> &waypoints,
        int i,
        NavMesh &navMesh)
    {
        if (i + 2 >= waypoints.size())
        {
            return false;
        }

        Float2 p1 = waypoints[i];
        Float2 p3 = waypoints[i + 2];

        if (navMesh.CanPointsBeReachedInStraightLine(p1, p3))
        {
            return true;
        }

        return false;
    }

    vector<Float2> Pathfinding::ReversePath(vector<Float2> &waypoints)
    {
        vector<Float2> reversedWaypoints;
        int waypointsCount = waypoints.size();

        for (int i = waypointsCount - 1; i >= 0; i--)
        {
            reversedWaypoints.push_back(waypoints[i]);
        }

        return reversedWaypoints;
    }

    void Pathfinding::ReversePathInPlace(vector<Float2> &waypoints)
    {
        int left = 0;
        int right = (int)waypoints.size() - 1;
        while (left < right)
        {
            Float2 temp = waypoints[left];
            waypoints[left] = waypoints[right];
            waypoints[right] = temp;
            left++;
            right--;
        }
    }

    int Pathfinding::UpdatePositionNodeEdges(Float2 &position, NavMesh &navMesh, int nodeIndex)
    {
        int triangle = navMesh.FindWalkableTriangleForPoint(position);

        if (triangle != -1 && navMesh.trianglesWalkability[triangle] != -1)
        {
            triangle = -1;
        }

        PathfindingNode node = PathfindingNode{
            .gCost = 0,
            .hCost = 0,
            .parent = -1,
            .heapIndex = -1,
            .isInClosedSet = false};

        nodes[nodeIndex] = node;
        nodePositions[nodeIndex] = position;
        edge_node_neighbour_counts[nodeIndex] = 0;

        if (triangle != -1)
        {
            for (int i = 0; i < 3; i++)
            {
                int e = 3 * triangle + i;
                int opposite = navMesh.delaunator.halfedges[e];

                if (opposite != -1)
                {
                    if (navMesh.trianglesWalkability[Delaunator::TriangleOfEdge(e)] == -1 &&
                        navMesh.trianglesWalkability[Delaunator::TriangleOfEdge(opposite)] == -1)
                    {
                        int edgeNode = nodeEdgeRefs[e];
                        AddEdgeNodeNeighbour(nodeIndex, edgeNode);
                        AddEdgeNodeNeighbour(edgeNode, nodeIndex);
                    }
                }
            }
        }

        return triangle;
    }

    int Pathfinding::UpdatePositionNodeCorners(Float2 &position, NavMesh &navMesh, int nodeIndex)
    {
        int triangle = navMesh.FindWalkableTriangleForPoint(position);

        if (triangle != -1 && navMesh.trianglesWalkability[triangle] != -1)
        {
            triangle = -1;
        }

        PathfindingNode node = PathfindingNode{
            .gCost = 0,
            .hCost = 0,
            .parent = -1,
            .heapIndex = -1,
            .isInClosedSet = false};
        vector<int> neighbours;

        if (triangle != -1)
        {
            int e0 = 3 * triangle;
            for (int i = 0; i < 3; i++)
            {
                int p = navMesh.delaunator.triangles[e0 + i];

                neighbours.push_back(p);
                nodeNeighbours[p].push_back(nodeIndex);
            }
        }

        nodes[nodeIndex] = node;
        nodePositions[nodeIndex] = position;
        nodeNeighbours[nodeIndex] = neighbours;
        return triangle;
    }

    float Pathfinding::GetDistance(int nodeA, int nodeB)
    {
        Float2 centerA = nodePositions[nodeA];
        Float2 centerB = nodePositions[nodeB];

        return (centerA - centerB).length();
    }

    Float2 Pathfinding::ComputePortalCrossingPoint(
        Float2 from_point,
        Float2 segment_a,
        Float2 segment_b,
        Float2 target_point)
    {
        if ((target_point - from_point).length_squared() > 1e-8f)
        {
            LineSegmentsIntersectionResult intersectionResult = VectorUtils::LineSegmentsIntersection(
                from_point,
                target_point,
                segment_a,
                segment_b);
            if (intersectionResult.intersects)
            {
                return intersectionResult.intersection;
            }
        }

        float distA = (segment_a - from_point).length() + (target_point - segment_a).length();
        float distB = (segment_b - from_point).length() + (target_point - segment_b).length();
        if (distA <= distB)
        {
            return segment_a;
        }
        return segment_b;
    }

    float Pathfinding::DistancePointToSegment(
        Float2 point,
        Float2 segment_a,
        Float2 segment_b)
    {
        Float2 ab = segment_b - segment_a;
        float abLenSqr = ab.length_squared();
        if (abLenSqr <= 1e-12f)
        {
            return (point - segment_a).length();
        }
        float t = MathUtils::clamp((point - segment_a).dot(ab) / abLenSqr, 0.0f, 1.0f);
        Float2 projection = segment_a + ab * t;
        return (point - projection).length();
    }
}
