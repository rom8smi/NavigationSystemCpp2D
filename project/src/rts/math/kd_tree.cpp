#include "kd_tree.hpp"
#include "quick_select.hpp"
#include "math_utils.hpp"
#include "heap_sort.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    KdTree::KdTree()
    {
        dimensions = 0;
        size = 0;
        leaf_size = 16;
    }

    void KdTree::make_from_points_2d(const vector<Float2> &points)
    {
        int points_count = points.size();
        input_coordinates.resize(points_count * 2);

        for (int i = 0; i < points_count; i++)
        {
            int coordinate_offset = i * 2;
            input_coordinates[coordinate_offset] = points[i].x;
            input_coordinates[coordinate_offset + 1] = points[i].y;
        }

        make_from_coordinates(input_coordinates, 2);
    }

    void KdTree::make_from_points_3d(const vector<Float3> &points)
    {
        int points_count = points.size();
        input_coordinates.resize(points_count * 3);

        for (int i = 0; i < points_count; i++)
        {
            int coordinate_offset = i * 3;
            input_coordinates[coordinate_offset] = points[i].x;
            input_coordinates[coordinate_offset + 1] = points[i].y;
            input_coordinates[coordinate_offset + 2] = points[i].z;
        }

        make_from_coordinates(input_coordinates, 3);
    }

    void KdTree::make_from_coordinates(const vector<float> &coordinates, int point_dimensions)
    {
        dimensions = point_dimensions;
        nodes.clear();
        leaf_coordinates.clear();
        leaf_indices.clear();

        if (point_dimensions <= 0 || coordinates.size() == 0)
        {
            size = 0;
            return;
        }

        int coordinates_count = coordinates.size();
        size = coordinates_count / point_dimensions;
        if (size == 0)
        {
            return;
        }

        work_indices.resize(size);
        for (int i = 0; i < size; i++)
        {
            work_indices[i] = i;
        }

        min_bounds_buffer.resize(dimensions);
        max_bounds_buffer.resize(dimensions);

        leaf_indices.reserve(size);
        leaf_coordinates.reserve(size * dimensions);
        nodes.reserve((size / leaf_size) * 4 + 8);

        build_node(coordinates, 0, size - 1, 0);
    }

    int KdTree::find_widest_axis(const vector<float> &coordinates, int start_index, int end_index)
    {
        if (dimensions == 2)
        {
            int first_offset = work_indices[start_index] * 2;
            float min_x = coordinates[first_offset];
            float max_x = min_x;
            float min_y = coordinates[first_offset + 1];
            float max_y = min_y;

            for (int i = start_index + 1; i <= end_index; i++)
            {
                int offset = work_indices[i] * 2;
                float x = coordinates[offset];
                float y = coordinates[offset + 1];

                if (x < min_x)
                {
                    min_x = x;
                }
                else if (x > max_x)
                {
                    max_x = x;
                }

                if (y < min_y)
                {
                    min_y = y;
                }
                else if (y > max_y)
                {
                    max_y = y;
                }
            }

            return (max_y - min_y) > (max_x - min_x) ? 1 : 0;
        }
        else if (dimensions == 3)
        {
            int first_offset = work_indices[start_index] * 3;
            float min_x = coordinates[first_offset];
            float max_x = min_x;
            float min_y = coordinates[first_offset + 1];
            float max_y = min_y;
            float min_z = coordinates[first_offset + 2];
            float max_z = min_z;

            for (int i = start_index + 1; i <= end_index; i++)
            {
                int offset = work_indices[i] * 3;
                float x = coordinates[offset];
                float y = coordinates[offset + 1];
                float z = coordinates[offset + 2];

                if (x < min_x)
                {
                    min_x = x;
                }
                else if (x > max_x)
                {
                    max_x = x;
                }

                if (y < min_y)
                {
                    min_y = y;
                }
                else if (y > max_y)
                {
                    max_y = y;
                }

                if (z < min_z)
                {
                    min_z = z;
                }
                else if (z > max_z)
                {
                    max_z = z;
                }
            }

            float span_x = max_x - min_x;
            float span_y = max_y - min_y;
            float span_z = max_z - min_z;

            int best_axis = 0;
            float best_span = span_x;
            if (span_y > best_span)
            {
                best_axis = 1;
                best_span = span_y;
            }
            if (span_z > best_span)
            {
                best_axis = 2;
            }
            return best_axis;
        }
        else
        {
            int first_offset = work_indices[start_index] * dimensions;
            for (int dimension_index = 0; dimension_index < dimensions; dimension_index++)
            {
                float value = coordinates[first_offset + dimension_index];
                min_bounds_buffer[dimension_index] = value;
                max_bounds_buffer[dimension_index] = value;
            }

            for (int i = start_index + 1; i <= end_index; i++)
            {
                int offset = work_indices[i] * dimensions;
                for (int dimension_index = 0; dimension_index < dimensions; dimension_index++)
                {
                    float value = coordinates[offset + dimension_index];
                    if (value < min_bounds_buffer[dimension_index])
                    {
                        min_bounds_buffer[dimension_index] = value;
                    }
                    else if (value > max_bounds_buffer[dimension_index])
                    {
                        max_bounds_buffer[dimension_index] = value;
                    }
                }
            }

            int best_axis = 0;
            float best_span = max_bounds_buffer[0] - min_bounds_buffer[0];
            for (int dimension_index = 1; dimension_index < dimensions; dimension_index++)
            {
                float span = max_bounds_buffer[dimension_index] - min_bounds_buffer[dimension_index];
                if (span > best_span)
                {
                    best_span = span;
                    best_axis = dimension_index;
                }
            }
            return best_axis;
        }
    }

    int KdTree::build_node(const vector<float> &coordinates, int start_index, int end_index, int depth)
    {
        int count = end_index - start_index + 1;

        if (count <= leaf_size || depth >= 63)
        {
            int leaf_start = leaf_indices.size();

            if (dimensions == 2)
            {
                for (int i = start_index; i <= end_index; i++)
                {
                    int original_index = work_indices[i];
                    int source_offset = original_index * 2;
                    leaf_indices.push_back(original_index);
                    leaf_coordinates.push_back(coordinates[source_offset]);
                    leaf_coordinates.push_back(coordinates[source_offset + 1]);
                }
            }
            else if (dimensions == 3)
            {
                for (int i = start_index; i <= end_index; i++)
                {
                    int original_index = work_indices[i];
                    int source_offset = original_index * 3;
                    leaf_indices.push_back(original_index);
                    leaf_coordinates.push_back(coordinates[source_offset]);
                    leaf_coordinates.push_back(coordinates[source_offset + 1]);
                    leaf_coordinates.push_back(coordinates[source_offset + 2]);
                }
            }
            else
            {
                for (int i = start_index; i <= end_index; i++)
                {
                    int original_index = work_indices[i];
                    int source_offset = original_index * dimensions;
                    leaf_indices.push_back(original_index);
                    for (int dimension_index = 0; dimension_index < dimensions; dimension_index++)
                    {
                        leaf_coordinates.push_back(coordinates[source_offset + dimension_index]);
                    }
                }
            }

            int node_index = nodes.size();
            nodes.push_back(KdTreeNode{
                .split_value = 0.0f,
                .axis = -1,
                .start_or_right_child = leaf_start,
                .count = count});
            return node_index;
        }

        int best_axis = find_widest_axis(coordinates, start_index, end_index);
        int mid = start_index + (end_index - start_index) / 2;
        QuickSelect::nth_element_by_axis(work_indices, coordinates, dimensions, best_axis, start_index, mid, end_index);

        float split_value = coordinates[work_indices[mid] * dimensions + best_axis];
        int node_index = nodes.size();
        nodes.push_back(KdTreeNode{
            .split_value = split_value,
            .axis = best_axis,
            .start_or_right_child = -1,
            .count = 0});

        build_node(coordinates, start_index, mid, depth + 1);
        int right_child_index = build_node(coordinates, mid + 1, end_index, depth + 1);
        nodes[node_index].start_or_right_child = right_child_index;

        return node_index;
    }

    KdTreeNeighbourResult KdTree::find_nearest(const Float2 &query) const
    {
        float query_values[2] = { query.x, query.y };
        return find_nearest_raw(query_values, 2);
    }

    KdTreeNeighbourResult KdTree::find_nearest(const Float3 &query) const
    {
        float query_values[3] = { query.x, query.y, query.z };
        return find_nearest_raw(query_values, 3);
    }

    KdTreeNeighbourResult KdTree::find_nearest(const vector<float> &query_coordinates) const
    {
        return find_nearest_raw(
            query_coordinates.size() > 0 ? query_coordinates.data() : nullptr,
            (int)query_coordinates.size());
    }

    KdTreeNeighbourResult KdTree::find_nearest_raw(const float *query_coordinates, int query_dimensions) const
    {
        float best_squared_distance = MathUtils::FLOAT_MAX_VALUE;
        int best_index = -1;

        if (size == 0 || nodes.size() == 0 || query_coordinates == nullptr || query_dimensions < dimensions)
        {
            return KdTreeNeighbourResult{
                .index = best_index,
                .sq_distance = best_squared_distance};
        }

        int stack_nodes[64];
        float stack_squared_plane_distances[64];
        int stack_size = 0;

        int node_index = 0;
        float current_minimum_squared_distance = 0.0f;
        bool has_node = true;
        int nodes_count = (int)nodes.size();
        int max_iterations = nodes_count * 2 + 16;
        int iterations = 0;

        while (has_node)
        {
            if (iterations >= max_iterations || node_index < 0 || node_index >= nodes_count)
            {
                Debug::log("KdTree::find_nearest_raw traversal loop limit reached");
                break;
            }
            iterations++;

            if (current_minimum_squared_distance >= best_squared_distance)
            {
                if (stack_size > 0)
                {
                    stack_size--;
                    node_index = stack_nodes[stack_size];
                    current_minimum_squared_distance = stack_squared_plane_distances[stack_size];
                }
                else
                {
                    has_node = false;
                }
            }
            else
            {
                KdTreeNode node = nodes[node_index];
                if (node.count > 0)
                {
                    int start = node.start_or_right_child;
                    int end = start + node.count;

                    if (dimensions == 2)
                    {
                        float query_x = query_coordinates[0];
                        float query_y = query_coordinates[1];

                        for (int i = start; i < end; i++)
                        {
                            int coordinate_offset = i * 2;
                            float dx = leaf_coordinates[coordinate_offset] - query_x;
                            float dy = leaf_coordinates[coordinate_offset + 1] - query_y;
                            float squared_distance = dx * dx + dy * dy;

                            if (squared_distance < best_squared_distance)
                            {
                                best_squared_distance = squared_distance;
                                best_index = leaf_indices[i];
                            }
                        }
                    }
                    else if (dimensions == 3)
                    {
                        float query_x = query_coordinates[0];
                        float query_y = query_coordinates[1];
                        float query_z = query_coordinates[2];

                        for (int i = start; i < end; i++)
                        {
                            int coordinate_offset = i * 3;
                            float dx = leaf_coordinates[coordinate_offset] - query_x;
                            float dy = leaf_coordinates[coordinate_offset + 1] - query_y;
                            float dz = leaf_coordinates[coordinate_offset + 2] - query_z;
                            float squared_distance = dx * dx + dy * dy + dz * dz;

                            if (squared_distance < best_squared_distance)
                            {
                                best_squared_distance = squared_distance;
                                best_index = leaf_indices[i];
                            }
                        }
                    }
                    else
                    {
                        for (int i = start; i < end; i++)
                        {
                            int coordinate_offset = i * dimensions;
                            float squared_distance = 0.0f;

                            for (int dimension_index = 0; dimension_index < dimensions; dimension_index++)
                            {
                                float difference = leaf_coordinates[coordinate_offset + dimension_index] - query_coordinates[dimension_index];
                                squared_distance += difference * difference;
                            }

                            if (squared_distance < best_squared_distance)
                            {
                                best_squared_distance = squared_distance;
                                best_index = leaf_indices[i];
                            }
                        }
                    }

                    if (stack_size > 0)
                    {
                        stack_size--;
                        node_index = stack_nodes[stack_size];
                        current_minimum_squared_distance = stack_squared_plane_distances[stack_size];
                    }
                    else
                    {
                        has_node = false;
                    }
                }
                else
                {
                    float plane_distance = query_coordinates[node.axis] - node.split_value;
                    float squared_plane_distance = plane_distance * plane_distance;

                    int near_child = node_index + 1;
                    int far_child = node.start_or_right_child;
                    if (plane_distance > 0.0f)
                    {
                        near_child = node.start_or_right_child;
                        far_child = node_index + 1;
                    }

                    if (squared_plane_distance < best_squared_distance)
                    {
                        if (stack_size < 64)
                        {
                            stack_nodes[stack_size] = far_child;
                            stack_squared_plane_distances[stack_size] = squared_plane_distance;
                            stack_size++;
                        }
                        else
                        {
                            Debug::log("KdTree::find_nearest_raw traversal stack limit reached");
                        }
                    }

                    node_index = near_child;
                    current_minimum_squared_distance = 0.0f;
                }
            }
        }

        return KdTreeNeighbourResult{
            .index = best_index,
            .sq_distance = best_squared_distance};
    }

    void KdTree::find_nearests_k(const Float2 &query, int k, vector<int> &neighbours) const
    {
        float query_values[2] = { query.x, query.y };
        find_nearests_k_raw(query_values, 2, k, neighbours);
    }

    void KdTree::find_nearests_k(const Float3 &query, int k, vector<int> &neighbours) const
    {
        float query_values[3] = { query.x, query.y, query.z };
        find_nearests_k_raw(query_values, 3, k, neighbours);
    }

    void KdTree::find_nearests_k(const vector<float> &query_coordinates, int k, vector<int> &neighbours) const
    {
        find_nearests_k_raw(
            query_coordinates.size() > 0 ? query_coordinates.data() : nullptr,
            (int)query_coordinates.size(),
            k,
            neighbours);
    }

    void KdTree::find_nearests_k_raw(const float *query_coordinates, int query_dimensions, int k, vector<int> &neighbours) const
    {
        if (k <= 0 || size == 0 || nodes.size() == 0 || query_coordinates == nullptr || query_dimensions < dimensions)
        {
            return;
        }

        if (k > size)
        {
            k = size;
        }

        vector<float> best_squared_distances;
        vector<int> best_indices;
        best_squared_distances.reserve(k);
        best_indices.reserve(k);

        int stack_nodes[64];
        float stack_squared_plane_distances[64];
        int stack_size = 0;

        int node_index = 0;
        float current_minimum_squared_distance = 0.0f;
        bool has_node = true;
        int nodes_count = (int)nodes.size();
        int max_iterations = nodes_count * 2 + 16;
        int iterations = 0;

        while (has_node)
        {
            if (iterations >= max_iterations || node_index < 0 || node_index >= nodes_count)
            {
                Debug::log("KdTree::find_nearests_k_raw traversal loop limit reached");
                break;
            }
            iterations++;

            int current_best_count = best_squared_distances.size();
            if (current_best_count == k && current_minimum_squared_distance >= best_squared_distances[k - 1])
            {
                if (stack_size > 0)
                {
                    stack_size--;
                    node_index = stack_nodes[stack_size];
                    current_minimum_squared_distance = stack_squared_plane_distances[stack_size];
                }
                else
                {
                    has_node = false;
                }
            }
            else
            {
                KdTreeNode node = nodes[node_index];
                if (node.count > 0)
                {
                    int start = node.start_or_right_child;
                    int end = start + node.count;

                    for (int i = start; i < end; i++)
                    {
                        float squared_distance = 0.0f;
                        if (dimensions == 2)
                        {
                            int coordinate_offset = i * 2;
                            float dx = leaf_coordinates[coordinate_offset] - query_coordinates[0];
                            float dy = leaf_coordinates[coordinate_offset + 1] - query_coordinates[1];
                            squared_distance = dx * dx + dy * dy;
                        }
                        else if (dimensions == 3)
                        {
                            int coordinate_offset = i * 3;
                            float dx = leaf_coordinates[coordinate_offset] - query_coordinates[0];
                            float dy = leaf_coordinates[coordinate_offset + 1] - query_coordinates[1];
                            float dz = leaf_coordinates[coordinate_offset + 2] - query_coordinates[2];
                            squared_distance = dx * dx + dy * dy + dz * dz;
                        }
                        else
                        {
                            int coordinate_offset = i * dimensions;
                            for (int dimension_index = 0; dimension_index < dimensions; dimension_index++)
                            {
                                float difference = leaf_coordinates[coordinate_offset + dimension_index] - query_coordinates[dimension_index];
                                squared_distance += difference * difference;
                            }
                        }

                        int best_count = best_squared_distances.size();
                        int insert_index = -1;

                        if (best_count < k)
                        {
                            best_indices.push_back(leaf_indices[i]);
                            best_squared_distances.push_back(squared_distance);
                            insert_index = best_count;
                        }
                        else if (squared_distance < best_squared_distances[k - 1])
                        {
                            insert_index = k - 1;
                        }

                        if (insert_index > -1)
                        {
                            int candidate_index = leaf_indices[i];
                            while (insert_index > 0 && best_squared_distances[insert_index - 1] > squared_distance)
                            {
                                best_squared_distances[insert_index] = best_squared_distances[insert_index - 1];
                                best_indices[insert_index] = best_indices[insert_index - 1];
                                insert_index--;
                            }

                            best_squared_distances[insert_index] = squared_distance;
                            best_indices[insert_index] = candidate_index;
                        }
                    }

                    if (stack_size > 0)
                    {
                        stack_size--;
                        node_index = stack_nodes[stack_size];
                        current_minimum_squared_distance = stack_squared_plane_distances[stack_size];
                    }
                    else
                    {
                        has_node = false;
                    }
                }
                else
                {
                    float plane_distance = query_coordinates[node.axis] - node.split_value;
                    float squared_plane_distance = plane_distance * plane_distance;

                    int near_child = node_index + 1;
                    int far_child = node.start_or_right_child;
                    if (plane_distance > 0.0f)
                    {
                        near_child = node.start_or_right_child;
                        far_child = node_index + 1;
                    }

                    int updated_count = best_squared_distances.size();
                    if (updated_count < k || squared_plane_distance < best_squared_distances[k - 1])
                    {
                        if (stack_size < 64)
                        {
                            stack_nodes[stack_size] = far_child;
                            stack_squared_plane_distances[stack_size] = squared_plane_distance;
                            stack_size++;
                        }
                        else
                        {
                            Debug::log("KdTree::find_nearests_k_raw traversal stack limit reached");
                        }
                    }

                    node_index = near_child;
                    current_minimum_squared_distance = 0.0f;
                }
            }
        }

        int final_count = best_indices.size();
        for (int i = 0; i < final_count; i++)
        {
            neighbours.push_back(best_indices[i]);
        }
    }

    void KdTree::find_nearests_ball(const Float2 &query, float radius, vector<int> &neighbours) const
    {
        float query_values[2] = { query.x, query.y };
        vector<float> unused_squared_distances;
        find_nearests_ball_inner(query_values, 2, radius, false, neighbours, unused_squared_distances);
    }

    void KdTree::find_nearests_ball(const Float3 &query, float radius, vector<int> &neighbours) const
    {
        float query_values[3] = { query.x, query.y, query.z };
        vector<float> unused_squared_distances;
        find_nearests_ball_inner(query_values, 3, radius, false, neighbours, unused_squared_distances);
    }

    void KdTree::find_nearests_ball(const vector<float> &query_coordinates, float radius, vector<int> &neighbours) const
    {
        vector<float> unused_squared_distances;
        find_nearests_ball_inner(
            query_coordinates.size() > 0 ? query_coordinates.data() : nullptr,
            (int)query_coordinates.size(),
            radius,
            false,
            neighbours,
            unused_squared_distances);
    }

    void KdTree::find_nearests_ball_sort(const Float2 &query, float radius, vector<int> &neighbours) const
    {
        float query_values[2] = { query.x, query.y };
        find_nearests_ball_sort_raw(query_values, 2, radius, neighbours);
    }

    void KdTree::find_nearests_ball_sort(const Float3 &query, float radius, vector<int> &neighbours) const
    {
        float query_values[3] = { query.x, query.y, query.z };
        find_nearests_ball_sort_raw(query_values, 3, radius, neighbours);
    }

    void KdTree::find_nearests_ball_sort(const vector<float> &query_coordinates, float radius, vector<int> &neighbours) const
    {
        find_nearests_ball_sort_raw(
            query_coordinates.size() > 0 ? query_coordinates.data() : nullptr,
            (int)query_coordinates.size(),
            radius,
            neighbours);
    }

    void KdTree::find_nearests_ball_sort_raw(const float *query_coordinates, int query_dimensions, float radius, vector<int> &neighbours) const
    {
        int start_count = neighbours.size();
        vector<float> squared_distances;
        find_nearests_ball_inner(query_coordinates, query_dimensions, radius, true, neighbours, squared_distances);
        int added_count = static_cast<int>(neighbours.size()) - start_count;
        if (added_count > 1)
        {
            if (start_count == 0)
            {
                HeapSort::Sort(neighbours, squared_distances);
            }
            else
            {
                vector<int> added_neighbours;
                added_neighbours.resize(added_count);
                for (int i = 0; i < added_count; i++)
                {
                    added_neighbours[i] = neighbours[start_count + i];
                }
                HeapSort::Sort(added_neighbours, squared_distances);
                for (int i = 0; i < added_count; i++)
                {
                    neighbours[start_count + i] = added_neighbours[i];
                }
            }
        }
    }

    void KdTree::find_nearests_ball_inner(
        const float *query_coordinates,
        int query_dimensions,
        float radius,
        bool collect_squared_distances,
        vector<int> &neighbours,
        vector<float> &squared_distances) const
    {
        if (size == 0 || nodes.size() == 0 || radius < 0.0f || query_coordinates == nullptr || query_dimensions < dimensions)
        {
            return;
        }

        float radius_squared = radius * radius;
        int stack_nodes[64];
        int stack_size = 0;

        int node_index = 0;
        bool has_node = true;
        int nodes_count = (int)nodes.size();
        int max_iterations = nodes_count * 2 + 16;
        int iterations = 0;

        while (has_node)
        {
            if (iterations >= max_iterations || node_index < 0 || node_index >= nodes_count)
            {
                Debug::log("KdTree::find_nearests_ball_inner traversal loop limit reached");
                break;
            }
            iterations++;

            KdTreeNode node = nodes[node_index];
            if (node.count > 0)
            {
                int start = node.start_or_right_child;
                int end = start + node.count;

                if (dimensions == 2)
                {
                    float query_x = query_coordinates[0];
                    float query_y = query_coordinates[1];

                    for (int i = start; i < end; i++)
                    {
                        int coordinate_offset = i * 2;
                        float dx = leaf_coordinates[coordinate_offset] - query_x;
                        float dy = leaf_coordinates[coordinate_offset + 1] - query_y;
                        float squared_distance = dx * dx + dy * dy;

                        if (squared_distance <= radius_squared)
                        {
                            neighbours.push_back(leaf_indices[i]);
                            if (collect_squared_distances)
                            {
                                squared_distances.push_back(squared_distance);
                            }
                        }
                    }
                }
                else if (dimensions == 3)
                {
                    float query_x = query_coordinates[0];
                    float query_y = query_coordinates[1];
                    float query_z = query_coordinates[2];

                    for (int i = start; i < end; i++)
                    {
                        int coordinate_offset = i * 3;
                        float dx = leaf_coordinates[coordinate_offset] - query_x;
                        float dy = leaf_coordinates[coordinate_offset + 1] - query_y;
                        float dz = leaf_coordinates[coordinate_offset + 2] - query_z;
                        float squared_distance = dx * dx + dy * dy + dz * dz;

                        if (squared_distance <= radius_squared)
                        {
                            neighbours.push_back(leaf_indices[i]);
                            if (collect_squared_distances)
                            {
                                squared_distances.push_back(squared_distance);
                            }
                        }
                    }
                }
                else
                {
                    for (int i = start; i < end; i++)
                    {
                        int coordinate_offset = i * dimensions;
                        float squared_distance = 0.0f;

                        for (int dimension_index = 0; dimension_index < dimensions; dimension_index++)
                        {
                            float difference = leaf_coordinates[coordinate_offset + dimension_index] - query_coordinates[dimension_index];
                            squared_distance += difference * difference;
                        }

                        if (squared_distance <= radius_squared)
                        {
                            neighbours.push_back(leaf_indices[i]);
                            if (collect_squared_distances)
                            {
                                squared_distances.push_back(squared_distance);
                            }
                        }
                    }
                }

                if (stack_size > 0)
                {
                    stack_size--;
                    node_index = stack_nodes[stack_size];
                }
                else
                {
                    has_node = false;
                }
            }
            else
            {
                float plane_distance = query_coordinates[node.axis] - node.split_value;
                float squared_plane_distance = plane_distance * plane_distance;

                int near_child = node_index + 1;
                int far_child = node.start_or_right_child;
                if (plane_distance > 0.0f)
                {
                    near_child = node.start_or_right_child;
                    far_child = node_index + 1;
                }

                if (squared_plane_distance <= radius_squared)
                {
                    if (stack_size < 64)
                    {
                        stack_nodes[stack_size] = far_child;
                        stack_size++;
                    }
                    else
                    {
                        Debug::log("KdTree::find_nearests_ball_inner traversal stack limit reached");
                    }
                }

                node_index = near_child;
            }
        }
    }

    void KdTree::clear()
    {
        size = 0;
        nodes.clear();
        leaf_coordinates.clear();
        leaf_indices.clear();
    }
}
