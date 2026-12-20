#include "delaunator.hpp"
#include "rts/debug/debug.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/heap_sort.hpp"

// Ported and based on https://github.com/nol1fe/delaunator-sharp

namespace rts
{
    Delaunator::Delaunator()
    {
        EPSILON = MathUtils::pow(2.0f, -52.0f);
        EDGE_STACK.resize(512);

        int edge_stack_count = EDGE_STACK.size();
        for (int i = 0; i < edge_stack_count; i++)
        {
            EDGE_STACK[i] = 0;
        }
    }

    void Delaunator::ShiftOrigin(Float2 delta)
    {
        if (delta.x == 0.0f && delta.y == 0.0f)
        {
            return;
        }
        double dx = (double)delta.x;
        double dy = (double)delta.y;
        int coords_count = coords.size();
        for (int i = 0; i + 1 < coords_count; i += 2)
        {
            coords[i] += dx;
            coords[i + 1] += dy;
        }
        cx_final += dx;
        cy_final += dy;
    }

    void Delaunator::Create(vector<Float2> &p_points)
    {
        int n = p_points.size();

        if (n < 3)
        {
            Debug::log("Need at least 3 points");
            return;
        }

        coords.resize(n * 2);

        for (int i = 0; i < n; i++)
        {
            Float2 p = p_points[i];
            coords[2 * i] = p.x;
            coords[2 * i + 1] = p.y;
        }

        int maxTriangles = 2 * n - 5;

        int trianglesHalfedgesCount = maxTriangles * 3;

        triangles.resize(trianglesHalfedgesCount);
        halfedges.resize(trianglesHalfedgesCount);

        for (int i = 0; i < trianglesHalfedgesCount; i++)
        {
            halfedges[i] = -1;
        }

        hashSize = MathUtils::ceil(MathUtils::sqrt((double)n));

        hullPrev.resize(n);
        hullNext.resize(n);
        hullTri.resize(n);
        hullHash.resize(hashSize);

        for (int i = 0; i < n; i++)
        {
            hullPrev[i] = 0;
            hullNext[i] = 0;
            hullTri[i] = 0;
        }

        for (int i = 0; i < hashSize; i++)
        {
            hullHash[i] = 0;
        }

        ids.resize(n);

        double minX = MathUtils::DOUBLE_MAX_VALUE;
        double minY = MathUtils::DOUBLE_MAX_VALUE;
        double maxX = -MathUtils::DOUBLE_MAX_VALUE;
        double maxY = -MathUtils::DOUBLE_MAX_VALUE;

        for (int i = 0; i < n; i++)
        {
            double x = coords[2 * i];
            double y = coords[2 * i + 1];
            if (x < minX)
                minX = x;
            if (y < minY)
                minY = y;
            if (x > maxX)
                maxX = x;
            if (y > maxY)
                maxY = y;
            ids[i] = i;
        }

        double cx = (minX + maxX) / 2;
        double cy = (minY + maxY) / 2;

        double minDist = MathUtils::DOUBLE_MAX_VALUE;
        int i0 = 0;
        int i1 = 0;
        int i2 = 0;

        // pick a seed point close to the center
        for (int i = 0; i < n; i++)
        {
            double d = Dist(cx, cy, coords[2 * i], coords[2 * i + 1]);
            if (d < minDist)
            {
                i0 = i;
                minDist = d;
            }
        }
        double i0x = coords[2 * i0];
        double i0y = coords[2 * i0 + 1];

        minDist = MathUtils::DOUBLE_MAX_VALUE;

        // find the point closest to the seed
        for (int i = 0; i < n; i++)
        {
            if (i != i0)
            {
                double d = Dist(i0x, i0y, coords[2 * i], coords[2 * i + 1]);
                if (d < minDist && d > 0)
                {
                    i1 = i;
                    minDist = d;
                }
            }
        }

        double i1x = coords[2 * i1];
        double i1y = coords[2 * i1 + 1];

        double minRadius = MathUtils::DOUBLE_MAX_VALUE;

        // find the third point which forms the smallest circumcircle with the first two
        for (int i = 0; i < n; i++)
        {
            if (i != i0 && i != i1)
            {
                double r = Circumradius(i0x, i0y, i1x, i1y, coords[2 * i], coords[2 * i + 1]);
                if (r < minRadius)
                {
                    i2 = i;
                    minRadius = r;
                }
            }
        }
        double i2x = coords[2 * i2];
        double i2y = coords[2 * i2 + 1];

        if (minRadius == MathUtils::DOUBLE_MAX_VALUE)
        {
            Debug::log("No Delaunay triangulation exists for this input.");
            return;
        }

        if (Orient(i0x, i0y, i1x, i1y, i2x, i2y))
        {
            int i = i1;
            double x = i1x;
            double y = i1y;
            i1 = i2;
            i1x = i2x;
            i1y = i2y;
            i2 = i;
            i2x = x;
            i2y = y;
        }

        double centerX;
        double centerY;
        Circumcenter(i0x, i0y, i1x, i1y, i2x, i2y, centerX, centerY);
        cx_final = centerX;
        cy_final = centerY;

        dists.resize(n);

        for (int i = 0; i < n; i++)
        {
            dists[i] = Dist(coords[2 * i], coords[2 * i + 1], centerX, centerY);
        }

        // sort the points by distance from the seed triangle circumcenter
        HeapSort::Sort(ids, dists);

        // set up the seed triangle as the starting hull
        hullStart = i0;
        hullSize = 3;

        hullNext[i0] = hullPrev[i2] = i1;
        hullNext[i1] = hullPrev[i0] = i2;
        hullNext[i2] = hullPrev[i1] = i0;

        hullTri[i0] = 0;
        hullTri[i1] = 1;
        hullTri[i2] = 2;

        hullHash[HashKey(i0x, i0y)] = i0;
        hullHash[HashKey(i1x, i1y)] = i1;
        hullHash[HashKey(i2x, i2y)] = i2;

        trianglesLen = 0;
        AddTriangle(i0, i1, i2, -1, -1, -1);

        double xp = 0;
        double yp = 0;

        for (int k = 0; k < n; k++)
        {
            int i = ids[k];
            double x = coords[2 * i];
            double y = coords[2 * i + 1];

            // skip near-duplicate points
            bool is_duplicate_point = (k > 0 && MathUtils::abs(x - xp) <= EPSILON && MathUtils::abs(y - yp) <= EPSILON);
            if (!is_duplicate_point)
            {
                xp = x;
                yp = y;

                // skip seed triangle points
                if (i != i0 && i != i1 && i != i2)
                {
                    // find a visible edge on the convex hull using edge hash
                    int start = 0;
                    for (int j = 0; j < hashSize; j++)
                    {
                        int key = HashKey(x, y);
                        start = hullHash[(key + j) % hashSize];
                        if (start != -1 && start != hullNext[start])
                            break;
                    }

                    start = hullPrev[start];
                    int e = start;
                    int q = hullNext[e];

                    int hull_steps = 0;
                    int max_hull_steps = n + 1;

                    while (!Orient(x, y, coords[2 * e], coords[2 * e + 1], coords[2 * q], coords[2 * q + 1]))
                    {
                        if (hull_steps >= max_hull_steps)
                        {
                            Debug::log("Delaunator hull search loop limit reached");
                            e = (std::numeric_limits<int>::max)();
                            break;
                        }
                        hull_steps++;
                        e = q;
                        if (e == start)
                        {
                            e = (std::numeric_limits<int>::max)();
                            break;
                        }

                        q = hullNext[e];
                    }

                    if (e != (std::numeric_limits<int>::max)())
                    {
                        // add the first triangle from the point
                        int t = AddTriangle(e, i, hullNext[e], -1, -1, hullTri[e]);

                        // recursively flip triangles from the point until they satisfy the Delaunay condition
                        hullTri[i] = Legalize(t + 2);
                        hullTri[e] = t; // keep track of boundary triangles on the hull
                        hullSize++;

                        // walk forward through the hull, adding more triangles and flipping recursively
                        int next = hullNext[e];
                        q = hullNext[next];
                        int forward_steps = 0;
                        int max_forward_steps = n + 1;

                        while (Orient(x, y, coords[2 * next], coords[2 * next + 1], coords[2 * q], coords[2 * q + 1]))
                        {
                            if (forward_steps >= max_forward_steps || q == next)
                            {
                                if (forward_steps >= max_forward_steps)
                                {
                                    Debug::log("Delaunator forward hull walk loop limit reached");
                                }
                                break;
                            }
                            forward_steps++;
                            t = AddTriangle(next, i, q, hullTri[i], -1, hullTri[next]);
                            hullTri[i] = Legalize(t + 2);
                            hullNext[next] = next; // mark as removed
                            hullSize--;
                            next = q;

                            q = hullNext[next];
                        }

                        // walk backward from the other side, adding more triangles and flipping
                        if (e == start)
                        {
                            q = hullPrev[e];
                            int backward_steps = 0;
                            int max_backward_steps = n + 1;

                            while (Orient(x, y, coords[2 * q], coords[2 * q + 1], coords[2 * e], coords[2 * e + 1]))
                            {
                                if (backward_steps >= max_backward_steps || q == e)
                                {
                                    if (backward_steps >= max_backward_steps)
                                    {
                                        Debug::log("Delaunator backward hull walk loop limit reached");
                                    }
                                    break;
                                }
                                backward_steps++;
                                t = AddTriangle(q, i, e, -1, hullTri[e], hullTri[q]);
                                Legalize(t + 2);
                                hullTri[q] = t;
                                hullNext[e] = e; // mark as removed
                                hullSize--;
                                e = q;

                                q = hullPrev[e];
                            }
                        }

                        // update the hull indices
                        hullStart = hullPrev[i] = e;
                        hullNext[e] = hullPrev[next] = i;
                        hullNext[i] = next;

                        // save the two new edges in the hash table
                        hullHash[HashKey(x, y)] = i;
                        hullHash[HashKey(coords[2 * e], coords[2 * e + 1])] = e;
                    }
                }
            }
        }
    }

    void Delaunator::ClearTemporaryLists()
    {
        triangles.resize(trianglesLen);
        halfedges.resize(trianglesLen);

        hullPrev.clear();
        hullNext.clear();
        hullTri.clear();

        ids.clear();
        dists.clear();
    }

    int Delaunator::Legalize(int a)
    {
        int i = 0;
        int ar;
        int legalize_steps = 0;
        int max_legalize_steps = (int)halfedges.size() * 4 + 64;

        // recursion eliminated with a fixed-size stack
        while (true)
        {
            if (legalize_steps >= max_legalize_steps)
            {
                Debug::log("Delaunator Legalize loop limit reached");
                break;
            }
            legalize_steps++;

            int b = halfedges[a];

            /* if the pair of triangles doesn't satisfy the Delaunay condition
             * (p1 is inside the circumcircle of [p0, pl, pr]), flip them,
             * then do the same check/flip recursively for the new pair of triangles
             *
             *           pl                    pl
             *          /||\                  /  \
             *       al/ || \bl            al/    \a
             *        /  ||  \              /      \
             *       /  a||b  \    flip    /___ar___\
             *     p0\   ||   /p1   =>   p0\---bl---/p1
             *        \  ||  /              \      /
             *       ar\ || /br             b\    /br
             *          \||/                  \  /
             *           pr                    pr
             */
            int a0 = a - a % 3;
            ar = a0 + (a + 2) % 3;

            if (b == -1)
            { // convex hull edge
                if (i == 0)
                    break;
                a = EDGE_STACK[--i];
            }
            else
            {
                int b0 = b - b % 3;
                int al = a0 + (a + 1) % 3;
                int bl = b0 + (b + 2) % 3;

                int p0 = triangles[ar];
                int pr = triangles[a];
                int pl = triangles[al];
                int p1 = triangles[bl];

                bool illegal = InCircle(
                    coords[2 * p0], coords[2 * p0 + 1],
                    coords[2 * pr], coords[2 * pr + 1],
                    coords[2 * pl], coords[2 * pl + 1],
                    coords[2 * p1], coords[2 * p1 + 1]);

                if (illegal)
                {
                    triangles[a] = p1;
                    triangles[b] = p0;

                    int hbl = halfedges[bl];

                    // edge swapped on the other side of the hull (rare); fix the halfedge reference
                    if (hbl == -1)
                    {
                        int e = hullStart;
                        int hull_fix_steps = 0;
                        int max_hull_fix_steps = (int)hullPrev.size() + 1;
                        do
                        {
                            if (hull_fix_steps >= max_hull_fix_steps)
                            {
                                Debug::log("Delaunator Legalize hull fix loop limit reached");
                                break;
                            }
                            hull_fix_steps++;
                            if (hullTri[e] == bl)
                            {
                                hullTri[e] = a;
                                break;
                            }
                            e = hullPrev[e];
                        } while (e != hullStart);
                    }
                    Link(a, hbl);
                    Link(b, halfedges[ar]);
                    Link(ar, bl);

                    int br = b0 + (b + 1) % 3;

                    // don't worry about hitting the cap: it can only happen on extremely degenerate input
                    if (i < EDGE_STACK.size())
                    {
                        EDGE_STACK[i++] = br;
                    }
                }
                else
                {
                    if (i == 0)
                        break;
                    a = EDGE_STACK[--i];
                }
            }
        }

        return ar;
    }

    bool Delaunator::InCircle(double ax, double ay, double bx, double by, double cx, double cy, double px, double py)
    {
        double dx = ax - px;
        double dy = ay - py;
        double ex = bx - px;
        double ey = by - py;
        double fx = cx - px;
        double fy = cy - py;

        double ap = dx * dx + dy * dy;
        double bp = ex * ex + ey * ey;
        double cp = fx * fx + fy * fy;

        return dx * (ey * cp - bp * fy) -
                   dy * (ex * cp - bp * fx) +
                   ap * (ex * fy - ey * fx) <
               0;
    }

    int Delaunator::AddTriangle(int i0, int i1, int i2, int a, int b, int c)
    {
        int t = trianglesLen;

        triangles[t] = i0;
        triangles[t + 1] = i1;
        triangles[t + 2] = i2;

        Link(t, a);
        Link(t + 1, b);
        Link(t + 2, c);

        trianglesLen += 3;
        return t;
    }

    void Delaunator::Link(int a, int b)
    {
        halfedges[a] = b;
        if (b != -1)
            halfedges[b] = a;
    }

    int Delaunator::HashKey(double x, double y)
    {
        return (int)(MathUtils::floor(PseudoAngle(x - cx_final, y - cy_final) * hashSize) % hashSize);
    }

    double Delaunator::PseudoAngle(double dx, double dy)
    {
        double p = dx / (MathUtils::abs(dx) + MathUtils::abs(dy));
        return (dy > 0 ? 3 - p : 1 + p) / 4; // [0..1]
    }

    bool Delaunator::Orient(double px, double py, double qx, double qy, double rx, double ry)
    {
        return (qy - py) * (rx - qx) - (qx - px) * (ry - qy) < 0;
    }

    double Delaunator::Circumradius(double ax, double ay, double bx, double by, double cx, double cy)
    {
        double dx = bx - ax;
        double dy = by - ay;
        double ex = cx - ax;
        double ey = cy - ay;
        double bl = dx * dx + dy * dy;
        double cl = ex * ex + ey * ey;
        double d = 0.5f / (dx * ey - dy * ex);
        double x = (ey * bl - dy * cl) * d;
        double y = (dx * cl - ex * bl) * d;
        return x * x + y * y;
    }

    void Delaunator::Circumcenter(double ax, double ay, double bx, double by, double cx, double cy, double &x, double &y)
    {
        double dx = bx - ax;
        double dy = by - ay;
        double ex = cx - ax;
        double ey = cy - ay;
        double bl = dx * dx + dy * dy;
        double cl = ex * ex + ey * ey;
        double d = 0.5f / (dx * ey - dy * ex);
        x = ax + (ey * bl - dy * cl) * d;
        y = ay + (dx * cl - ex * bl) * d;
    }

    double Delaunator::Dist(double ax, double ay, double bx, double by)
    {
        double dx = ax - bx;
        double dy = ay - by;
        return dx * dx + dy * dy;
    }

    vector<DelaunatorTriangle> Delaunator::GetTriangles()
    {
        vector<DelaunatorTriangle> result_triangles;
        GetTriangles(result_triangles);
        return result_triangles;
    }

    void Delaunator::GetTriangles(vector<DelaunatorTriangle> &out_triangles)
    {
        int triangles_count = trianglesLen / 3;
        out_triangles.clear();
        out_triangles.reserve(triangles_count);
        for (int t = 0; t < triangles_count; t++)
        {
            int e0 = 3 * t;
            int p0 = triangles[e0];
            if (p0 >= 0)
            {
                out_triangles.push_back(DelaunatorTriangle{
                    .index = t,
                    .p0 = p0,
                    .p1 = triangles[e0 + 1],
                    .p2 = triangles[e0 + 2]});
            }
        }
    }

    vector<DelaunatorEdge> Delaunator::GetEdges()
    {
        vector<DelaunatorEdge> result_edges;
        GetEdges(result_edges);
        return result_edges;
    }

    void Delaunator::GetEdges(vector<DelaunatorEdge> &out_edges)
    {
        out_edges.clear();
        for (int e = 0; e < trianglesLen; e++)
        {
            if (triangles[e] >= 0)
            {
                if (e > halfedges[e])
                {
                    int p = triangles[e];
                    int q = triangles[NextHalfedge(e)];
                    if (q >= 0)
                    {
                        out_edges.push_back(DelaunatorEdge{
                            .index = e,
                            .p = p,
                            .q = q});
                    }
                }
            }
        }
    }

    int Delaunator::NextHalfedge(int e)
    {
        return (e % 3 == 2) ? e - 2 : e + 1;
    }

    /// <summary>
    /// Returns the triangle id of a given half-edge.
    /// </summary>
    int Delaunator::TriangleOfEdge(int e)
    {
        return e / 3;
    }
}
