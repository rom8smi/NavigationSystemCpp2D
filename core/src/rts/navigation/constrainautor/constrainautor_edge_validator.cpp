#include "constrainautor_edge_validator.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    int ConstrainautorEdgeValidator::edges_constrained_test(const string &key, Delaunator &delaunator, vector<ConstraintEdge> &constraint_edges)
    {
        int points_count = delaunator.coords.size() / 2;
        vector<vector<int>> points_connections_map;
        points_connections_map.resize(points_count);

        int triangles_count = delaunator.triangles.size();
        for (int e = 0; e < triangles_count; e++)
        {
            int next = Delaunator::NextHalfedge(e);
            int p = delaunator.triangles[e];
            int q = delaunator.triangles[next];

            if (p >= 0 && q >= 0 && p < points_count && q < points_count)
            {
                points_connections_map[p].push_back(q);
                points_connections_map[q].push_back(p);
            }
        }

        int count1 = 0;
        int constraint_edges_count = constraint_edges.size();
        for (int i = 0; i < constraint_edges_count; i++)
        {
            int p = constraint_edges[i].p;
            int q = constraint_edges[i].q;

            bool found = false;
            if (p >= 0 && p < points_count && q >= 0 && q < points_count)
            {
                int point_connections_count = points_connections_map[p].size();
                for (int j = 0; j < point_connections_count; j++)
                {
                    if (points_connections_map[p][j] == q)
                    {
                        found = true;
                        break;
                    }
                }
            }

            if (!found)
            {
                count1++;
            }
        }

        if (count1 > 0)
        {
            Debug::log(key + " " + to_string(count1));
        }

        return count1;
    }
}
