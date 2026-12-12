#ifndef RTS_KD_TREE_2D_HPP
#define RTS_KD_TREE_2D_HPP

#include <vector>
#include "float2.hpp"
#include "kd_tree.hpp"
#include "kd_tree_neighbour_result.hpp"

using namespace std;

namespace rts
{
    struct KdTree2D
    {
        vector<Float2> points;
        int size;
        KdTree kd_tree;
        vector<float> query_buffer;

        KdTree2D();
        void make_from_points(vector<Float2> &p_points);
        void make_from_points();
        KdTreeNeighbourResult find_nearest(Float2 &query);
        void find_nearests_k(Float2 &pt, int k, vector<int> &neighbours);
        void find_nearests_ball(Float2 &query, float r, vector<int> &neighbours);
        void find_nearests_ball_sort(Float2 &query, float r, vector<int> &neighbours);
        void clear();
    };
}

#endif
