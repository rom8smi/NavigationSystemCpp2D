#include "kd_tree_2d.hpp"

namespace rts
{
    KdTree2D::KdTree2D()
    {
        size = 0;
        query_buffer.resize(2);
    }

    void KdTree2D::make_from_points(vector<Float2> &p_points)
    {
        kd_tree.make_from_points_2d(p_points);
        size = kd_tree.size;
    }

    void KdTree2D::make_from_points()
    {
        kd_tree.make_from_points_2d(points);
        size = kd_tree.size;
    }

    KdTreeNeighbourResult KdTree2D::find_nearest(Float2 &query)
    {
        query_buffer[0] = query.x;
        query_buffer[1] = query.y;
        return kd_tree.find_nearest(query_buffer);
    }

    void KdTree2D::find_nearests_k(Float2 &pt, int k, vector<int> &neighbours)
    {
        query_buffer[0] = pt.x;
        query_buffer[1] = pt.y;
        kd_tree.find_nearests_k(query_buffer, k, neighbours);
    }

    void KdTree2D::find_nearests_ball(Float2 &query, float r, vector<int> &neighbours)
    {
        query_buffer[0] = query.x;
        query_buffer[1] = query.y;
        kd_tree.find_nearests_ball(query_buffer, r, neighbours);
    }

    void KdTree2D::find_nearests_ball_sort(Float2 &query, float r, vector<int> &neighbours)
    {
        query_buffer[0] = query.x;
        query_buffer[1] = query.y;
        kd_tree.find_nearests_ball_sort(query_buffer, r, neighbours);
    }

    void KdTree2D::clear()
    {
        size = 0;
        points.clear();
        kd_tree.clear();
    }
}
