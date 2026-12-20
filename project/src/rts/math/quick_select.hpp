#ifndef RTS_QUICK_SELECT_HPP
#define RTS_QUICK_SELECT_HPP

#include <vector>

using namespace std;

namespace rts
{
    struct QuickSelect
    {
        static void nth_element_by_axis(
            vector<int> &indices,
            const vector<float> &coordinates,
            int dimensions,
            int axis,
            int start_index,
            int nth_index,
            int end_index);

        static void insertion_sort_by_axis(
            vector<int> &indices,
            const vector<float> &coordinates,
            int dimensions,
            int axis,
            int start_index,
            int end_index);

        static void heap_sort_by_axis(
            vector<int> &indices,
            const vector<float> &coordinates,
            int dimensions,
            int axis,
            int start_index,
            int end_index);

        static void sift_down_by_axis(
            vector<int> &indices,
            const vector<float> &coordinates,
            int dimensions,
            int axis,
            int base_index,
            int heap_size,
            int root_offset);

        static int median_of_three_index(
            const vector<int> &indices,
            const vector<float> &coordinates,
            int dimensions,
            int axis,
            int left_index,
            int mid_index,
            int right_index);
    };
}

#endif
