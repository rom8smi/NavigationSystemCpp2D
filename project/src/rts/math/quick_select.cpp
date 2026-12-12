#include "quick_select.hpp"

namespace rts
{
    void QuickSelect::nth_element_by_axis(
        vector<int> &indices,
        const vector<float> &coordinates,
        int dimensions,
        int axis,
        int start_index,
        int nth_index,
        int end_index)
    {
        if (start_index >= end_index || nth_index < start_index || nth_index > end_index)
        {
            return;
        }

        int range_size = end_index - start_index + 1;
        int log_size = 0;
        int temp_size = range_size;
        while (temp_size > 1)
        {
            temp_size = temp_size >> 1;
            log_size++;
        }

        int depth_limit = 2 * log_size + 2;
        int left = start_index;
        int right = end_index;

        while (left < right)
        {
            if (right - left <= 16)
            {
                insertion_sort_by_axis(indices, coordinates, dimensions, axis, left, right);
                return;
            }

            if (depth_limit == 0)
            {
                heap_sort_by_axis(indices, coordinates, dimensions, axis, left, right);
                return;
            }

            depth_limit--;

            int mid = left + (right - left) / 2;
            int pivot_slot = median_of_three_index(indices, coordinates, dimensions, axis, left, mid, right);
            float pivot_value = coordinates[indices[pivot_slot] * dimensions + axis];

            int lower_bound = left;
            int scan_index = left;
            int upper_bound = right;

            while (scan_index <= upper_bound)
            {
                float current_value = coordinates[indices[scan_index] * dimensions + axis];
                if (current_value < pivot_value)
                {
                    int temp_index = indices[lower_bound];
                    indices[lower_bound] = indices[scan_index];
                    indices[scan_index] = temp_index;
                    lower_bound++;
                    scan_index++;
                }
                else if (current_value > pivot_value)
                {
                    int temp_index = indices[scan_index];
                    indices[scan_index] = indices[upper_bound];
                    indices[upper_bound] = temp_index;
                    upper_bound--;
                }
                else
                {
                    scan_index++;
                }
            }

            if (nth_index < lower_bound)
            {
                right = lower_bound - 1;
            }
            else if (nth_index > upper_bound)
            {
                left = upper_bound + 1;
            }
            else
            {
                return;
            }
        }
    }

    void QuickSelect::insertion_sort_by_axis(
        vector<int> &indices,
        const vector<float> &coordinates,
        int dimensions,
        int axis,
        int start_index,
        int end_index)
    {
        for (int i = start_index + 1; i <= end_index; i++)
        {
            int key_index = indices[i];
            float key_value = coordinates[key_index * dimensions + axis];
            int j = i - 1;

            while (j >= start_index && coordinates[indices[j] * dimensions + axis] > key_value)
            {
                indices[j + 1] = indices[j];
                j--;
            }

            indices[j + 1] = key_index;
        }
    }

    void QuickSelect::heap_sort_by_axis(
        vector<int> &indices,
        const vector<float> &coordinates,
        int dimensions,
        int axis,
        int start_index,
        int end_index)
    {
        int count = end_index - start_index + 1;
        if (count <= 1)
        {
            return;
        }

        for (int offset = count / 2 - 1; offset >= 0; offset--)
        {
            sift_down_by_axis(indices, coordinates, dimensions, axis, start_index, count, offset);
        }

        for (int current_size = count - 1; current_size > 0; current_size--)
        {
            int temp_index = indices[start_index];
            indices[start_index] = indices[start_index + current_size];
            indices[start_index + current_size] = temp_index;
            sift_down_by_axis(indices, coordinates, dimensions, axis, start_index, current_size, 0);
        }
    }

    void QuickSelect::sift_down_by_axis(
        vector<int> &indices,
        const vector<float> &coordinates,
        int dimensions,
        int axis,
        int base_index,
        int heap_size,
        int root_offset)
    {
        if (root_offset < 0 || heap_size <= 1)
        {
            return;
        }

        int current_offset = root_offset;
        int max_parent_offset = (heap_size - 2) / 2;

        while (current_offset <= max_parent_offset)
        {
            int left_offset = 2 * current_offset + 1;

            int largest_offset = current_offset;
            float largest_value = coordinates[indices[base_index + largest_offset] * dimensions + axis];

            float left_value = coordinates[indices[base_index + left_offset] * dimensions + axis];
            if (left_value > largest_value)
            {
                largest_offset = left_offset;
                largest_value = left_value;
            }

            int right_offset = left_offset + 1;
            if (right_offset < heap_size)
            {
                float right_value = coordinates[indices[base_index + right_offset] * dimensions + axis];
                if (right_value > largest_value)
                {
                    largest_offset = right_offset;
                }
            }

            if (largest_offset == current_offset)
            {
                return;
            }

            int temp_index = indices[base_index + current_offset];
            indices[base_index + current_offset] = indices[base_index + largest_offset];
            indices[base_index + largest_offset] = temp_index;
            current_offset = largest_offset;
        }
    }

    int QuickSelect::median_of_three_index(
        const vector<int> &indices,
        const vector<float> &coordinates,
        int dimensions,
        int axis,
        int left_index,
        int mid_index,
        int right_index)
    {
        float left_value = coordinates[indices[left_index] * dimensions + axis];
        float mid_value = coordinates[indices[mid_index] * dimensions + axis];
        float right_value = coordinates[indices[right_index] * dimensions + axis];

        if (left_value > mid_value)
        {
            if (mid_value > right_value)
            {
                return mid_index;
            }

            if (left_value > right_value)
            {
                return right_index;
            }

            return left_index;
        }
        else
        {
            if (left_value > right_value)
            {
                return left_index;
            }

            if (mid_value > right_value)
            {
                return right_index;
            }

            return mid_index;
        }
    }
}
