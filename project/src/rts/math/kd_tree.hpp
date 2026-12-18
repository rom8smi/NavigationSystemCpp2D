#ifndef RTS_KD_TREE_HPP
#define RTS_KD_TREE_HPP

#include <vector>
#include "float2.hpp"
#include "float3.hpp"
#include "kd_tree_node.hpp"

using namespace std;

namespace rts
{
    struct KdTree
    {
        int dimensions;
        int size;
        int leaf_size;

        vector<KdTreeNode> nodes;
        vector<float> leaf_coordinates;
        vector<int> leaf_indices;

        vector<int> work_indices;
        vector<float> input_coordinates;
        vector<float> min_bounds_buffer;
        vector<float> max_bounds_buffer;

        KdTree();
        void make_from_coordinates(const vector<float> &coordinates, int point_dimensions);
        void make_from_points_2d(const vector<Float2> &points);
        void make_from_points_3d(const vector<Float3> &points);
        int build_node(const vector<float> &coordinates, int start_index, int end_index, int depth);
        int find_widest_axis(const vector<float> &coordinates, int start_index, int end_index);
        bool try_find_nearest(const Float2 &query, int &neighbour_index) const;
        bool try_find_nearest(const Float2 &query, int &neighbour_index, float &squared_distance) const;
        bool try_find_nearest(const Float3 &query, int &neighbour_index) const;
        bool try_find_nearest(const Float3 &query, int &neighbour_index, float &squared_distance) const;
        bool try_find_nearest(const vector<float> &query_coordinates, int &neighbour_index) const;
        bool try_find_nearest(const vector<float> &query_coordinates, int &neighbour_index, float &squared_distance) const;
        void find_nearests_k(const Float2 &query, int k, vector<int> &neighbours) const;
        void find_nearests_k(const Float3 &query, int k, vector<int> &neighbours) const;
        void find_nearests_k(const vector<float> &query_coordinates, int k, vector<int> &neighbours) const;
        void find_nearests_ball(const Float2 &query, float radius, vector<int> &neighbours) const;
        void find_nearests_ball(const Float3 &query, float radius, vector<int> &neighbours) const;
        void find_nearests_ball(const vector<float> &query_coordinates, float radius, vector<int> &neighbours) const;
        void find_nearests_ball_sort(const Float2 &query, float radius, vector<int> &neighbours) const;
        void find_nearests_ball_sort(const Float3 &query, float radius, vector<int> &neighbours) const;
        void find_nearests_ball_sort(const vector<float> &query_coordinates, float radius, vector<int> &neighbours) const;
        void find_nearests_ball_inner(
            const vector<float> &query_coordinates,
            float radius,
            bool collect_squared_distances,
            vector<int> &neighbours,
            vector<float> &squared_distances) const;
        void clear();
    };
}

#endif
