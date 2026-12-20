#include "spatial_particle_utils.hpp"
#include "heap_sort.hpp"
#include "math_utils.hpp"

namespace rts
{
    uint32_t SpatialParticleUtils::spread_bits_16(uint32_t value)
    {
        value = value & 0x0000ffffu;
        value = (value | (value << 8)) & 0x00ff00ffu;
        value = (value | (value << 4)) & 0x0f0f0f0fu;
        value = (value | (value << 2)) & 0x33333333u;
        value = (value | (value << 1)) & 0x55555555u;
        return value;
    }

    uint32_t SpatialParticleUtils::compute_morton_code_2d(uint32_t quantized_x, uint32_t quantized_y)
    {
        return spread_bits_16(quantized_x) | (spread_bits_16(quantized_y) << 1);
    }

    void SpatialParticleUtils::sort_indices_by_morton_2d(const vector<Float2> &positions, vector<int> &indices)
    {
        int count = indices.size();
        if (count <= 1)
        {
            return;
        }

        int first_index = indices[0];
        float min_x = positions[first_index].x;
        float max_x = min_x;
        float min_y = positions[first_index].y;
        float max_y = min_y;

        for (int i = 1; i < count; i++)
        {
            Float2 pos = positions[indices[i]];
            min_x = MathUtils::min(min_x, pos.x);
            max_x = MathUtils::max(max_x, pos.x);
            min_y = MathUtils::min(min_y, pos.y);
            max_y = MathUtils::max(max_y, pos.y);
        }

        float span_x = MathUtils::max(0.0001f, max_x - min_x);
        float span_y = MathUtils::max(0.0001f, max_y - min_y);

        vector<double> morton_keys;
        morton_keys.resize(count);
        for (int i = 0; i < count; i++)
        {
            Float2 pos = positions[indices[i]];
            float norm_x = MathUtils::clamp01((pos.x - min_x) / span_x);
            float norm_y = MathUtils::clamp01((pos.y - min_y) / span_y);
            uint32_t qx = (uint32_t)MathUtils::clamp(MathUtils::round_to_int(norm_x * 65535.0f), 0, 65535);
            uint32_t qy = (uint32_t)MathUtils::clamp(MathUtils::round_to_int(norm_y * 65535.0f), 0, 65535);
            morton_keys[i] = (double)compute_morton_code_2d(qx, qy);
        }

        HeapSort::Sort(indices, morton_keys);
    }

    void SpatialParticleUtils::build_count_merge_clusters(
        const vector<Float2> &positions,
        vector<int> &indices,
        int target_count,
        vector<SpatialParticleCluster> &out_clusters)
    {
        out_clusters.clear();
        int current_count = indices.size();
        if (current_count == 0 || target_count <= 0)
        {
            return;
        }

        int clamped_target = MathUtils::min(target_count, current_count);
        sort_indices_by_morton_2d(positions, indices);

        int base_chunk = current_count / clamped_target;
        int extra_chunk = current_count % clamped_target;
        int extra_accum = 0;
        int cursor = 0;

        out_clusters.reserve(clamped_target);
        for (int m = 0; m < clamped_target; m++)
        {
            int chunk_size = base_chunk;
            extra_accum += extra_chunk;
            if (extra_accum >= clamped_target)
            {
                chunk_size++;
                extra_accum -= clamped_target;
            }
            if (cursor + chunk_size > current_count)
            {
                chunk_size = current_count - cursor;
            }

            if (chunk_size > 0)
            {
                Float2 sum_pos = Float2(0.0f, 0.0f);
                for (int c = 0; c < chunk_size; c++)
                {
                    sum_pos = sum_pos + positions[indices[cursor + c]];
                }
                Float2 centroid = sum_pos * (1.0f / (float)chunk_size);
                float max_dist_sqr = 0.0f;
                for (int c = 0; c < chunk_size; c++)
                {
                    float dist_sqr = (positions[indices[cursor + c]] - centroid).length_squared();
                    if (dist_sqr > max_dist_sqr)
                    {
                        max_dist_sqr = dist_sqr;
                    }
                }

                out_clusters.push_back(SpatialParticleCluster{
                    .member_start = cursor,
                    .member_count = chunk_size,
                    .centroid = centroid,
                    .bounding_radius = MathUtils::sqrt(max_dist_sqr)});
                cursor += chunk_size;
            }
        }
    }

    void SpatialParticleUtils::build_subdivision_counts(
        int source_count,
        int target_count,
        vector<int> &out_copies_per_source)
    {
        out_copies_per_source.clear();
        if (source_count <= 0 || target_count <= 0)
        {
            return;
        }

        out_copies_per_source.resize(source_count);
        int base_copies = target_count / source_count;
        int extra_copies = target_count % source_count;
        int extra_accum = 0;

        for (int i = 0; i < source_count; i++)
        {
            int copies = base_copies;
            extra_accum += extra_copies;
            if (extra_accum >= source_count)
            {
                copies++;
                extra_accum -= source_count;
            }
            out_copies_per_source[i] = copies;
        }
    }

    Float2 SpatialParticleUtils::compute_subdivision_offset(
        int source_index,
        int child_index,
        int total_children,
        float spacing_radius)
    {
        if (total_children <= 1)
        {
            return Float2(0.0f, 0.0f);
        }

        const float golden_angle = 2.39996323f;
        float base_angle = (float)source_index * golden_angle;

        if (total_children == 2)
        {
            float sign = (child_index == 0) ? 1.0f : -1.0f;
            return Float2(MathUtils::cos(base_angle), MathUtils::sin(base_angle)) * (spacing_radius * 0.85f * sign);
        }

        if (child_index == 0)
        {
            return Float2(0.0f, 0.0f);
        }

        float angle = base_angle + (float)child_index * golden_angle;
        float dist = spacing_radius * 1.1f * MathUtils::sqrt((float)child_index);
        return Float2(MathUtils::cos(angle), MathUtils::sin(angle)) * dist;
    }

    void SpatialParticleUtils::build_spatial_clusters(
        const vector<Float2> &positions,
        const vector<Float2> &headings,
        const vector<Float2> &destinations,
        vector<int> &indices,
        int max_cluster_size,
        float max_cluster_radius,
        float min_heading_dot,
        float max_destination_distance,
        vector<SpatialParticleCluster> &out_clusters)
    {
        out_clusters.clear();
        int count = indices.size();
        if (count == 0)
        {
            return;
        }

        int effective_max_size = MathUtils::max(1, max_cluster_size);
        float max_radius_sqr = max_cluster_radius * max_cluster_radius;
        float max_dest_dist_sqr = max_destination_distance * max_destination_distance;
        bool check_headings = (headings.size() == positions.size() && min_heading_dot > -1.0f);
        bool check_destinations = (destinations.size() == positions.size() && max_destination_distance > 0.0f);

        if (!check_headings && !check_destinations)
        {
            sort_indices_by_morton_2d(positions, indices);
        }
        else
        {
            int first_index = indices[0];
            float min_px = positions[first_index].x;
            float max_px = min_px;
            float min_py = positions[first_index].y;
            float max_py = min_py;

            float min_dx = 0.0f;
            float max_dx = 0.0f;
            float min_dy = 0.0f;
            float max_dy = 0.0f;
            if (check_destinations)
            {
                min_dx = destinations[first_index].x;
                max_dx = min_dx;
                min_dy = destinations[first_index].y;
                max_dy = min_dy;
            }

            for (int i = 1; i < count; i++)
            {
                int idx = indices[i];
                Float2 pos = positions[idx];
                min_px = MathUtils::min(min_px, pos.x);
                max_px = MathUtils::max(max_px, pos.x);
                min_py = MathUtils::min(min_py, pos.y);
                max_py = MathUtils::max(max_py, pos.y);

                if (check_destinations)
                {
                    Float2 dest = destinations[idx];
                    min_dx = MathUtils::min(min_dx, dest.x);
                    max_dx = MathUtils::max(max_dx, dest.x);
                    min_dy = MathUtils::min(min_dy, dest.y);
                    max_dy = MathUtils::max(max_dy, dest.y);
                }
            }

            float span_px = MathUtils::max(0.0001f, max_px - min_px);
            float span_py = MathUtils::max(0.0001f, max_py - min_py);
            float dest_cell = MathUtils::max(1.0f, max_destination_distance * 1.5f);
            float span_dx = MathUtils::max(dest_cell * 31.0f, max_dx - min_dx);
            float span_dy = MathUtils::max(dest_cell * 31.0f, max_dy - min_dy);

            vector<double> composite_keys;
            composite_keys.resize(count);
            for (int i = 0; i < count; i++)
            {
                int idx = indices[i];

                uint32_t heading_bin = 0u;
                if (check_headings)
                {
                    Float2 h = headings[idx];
                    if (h.length_squared() > 1e-6f)
                    {
                        float angle = MathUtils::atan2(h.y, h.x);
                        float shifted = angle + MathUtils::PI + MathUtils::PI * 0.125f;
                        int raw_bin = MathUtils::floor(shifted / (MathUtils::PI * 0.25f));
                        heading_bin = (uint32_t)(((raw_bin % 8) + 8) % 8);
                    }
                }

                uint32_t dest_morton = 0u;
                if (check_destinations)
                {
                    Float2 dest = destinations[idx];
                    float norm_dx = MathUtils::clamp01((dest.x - min_dx) / span_dx);
                    float norm_dy = MathUtils::clamp01((dest.y - min_dy) / span_dy);
                    uint32_t qdx = (uint32_t)MathUtils::clamp(MathUtils::round_to_int(norm_dx * 31.0f), 0, 31);
                    uint32_t qdy = (uint32_t)MathUtils::clamp(MathUtils::round_to_int(norm_dy * 31.0f), 0, 31);
                    dest_morton = compute_morton_code_2d(qdx, qdy);
                }

                Float2 pos = positions[idx];
                float norm_px = MathUtils::clamp01((pos.x - min_px) / span_px);
                float norm_py = MathUtils::clamp01((pos.y - min_py) / span_py);
                uint32_t qpx = (uint32_t)MathUtils::clamp(MathUtils::round_to_int(norm_px * 32767.0f), 0, 32767);
                uint32_t qpy = (uint32_t)MathUtils::clamp(MathUtils::round_to_int(norm_py * 32767.0f), 0, 32767);
                uint32_t pos_morton = compute_morton_code_2d(qpx, qpy);

                uint64_t composite =
                    ((uint64_t)heading_bin << 40) |
                    ((uint64_t)dest_morton << 30) |
                    (uint64_t)pos_morton;
                composite_keys[i] = (double)composite;
            }

            HeapSort::Sort(indices, composite_keys);
        }

        int cluster_start = 0;
        int cluster_count = 1;
        int seed_idx = indices[0];
        Float2 seed_pos = positions[seed_idx];
        Float2 seed_heading = check_headings ? headings[seed_idx] : Float2(0.0f, 0.0f);
        Float2 seed_dest = check_destinations ? destinations[seed_idx] : Float2(0.0f, 0.0f);
        Float2 sum_pos = seed_pos;

        for (int i = 1; i < count; i++)
        {
            int cur_idx = indices[i];
            Float2 cur_pos = positions[cur_idx];
            bool break_cluster = false;

            if (cluster_count >= effective_max_size)
            {
                break_cluster = true;
            }
            if (!break_cluster && max_cluster_radius > 0.0f)
            {
                if ((cur_pos - seed_pos).length_squared() > max_radius_sqr)
                {
                    break_cluster = true;
                }
            }
            if (!break_cluster && check_headings)
            {
                Float2 cur_heading = headings[cur_idx];
                float dot = cur_heading.x * seed_heading.x + cur_heading.y * seed_heading.y;
                if (dot < min_heading_dot)
                {
                    break_cluster = true;
                }
            }
            if (!break_cluster && check_destinations)
            {
                if ((destinations[cur_idx] - seed_dest).length_squared() > max_dest_dist_sqr)
                {
                    break_cluster = true;
                }
            }

            if (break_cluster)
            {
                Float2 centroid = sum_pos * (1.0f / (float)cluster_count);
                float max_dist_sqr = 0.0f;
                for (int k = 0; k < cluster_count; k++)
                {
                    float d_sqr = (positions[indices[cluster_start + k]] - centroid).length_squared();
                    if (d_sqr > max_dist_sqr)
                    {
                        max_dist_sqr = d_sqr;
                    }
                }
                out_clusters.push_back(SpatialParticleCluster{
                    .member_start = cluster_start,
                    .member_count = cluster_count,
                    .centroid = centroid,
                    .bounding_radius = MathUtils::sqrt(max_dist_sqr)});

                cluster_start = i;
                cluster_count = 1;
                seed_idx = cur_idx;
                seed_pos = cur_pos;
                seed_heading = check_headings ? headings[cur_idx] : Float2(0.0f, 0.0f);
                seed_dest = check_destinations ? destinations[cur_idx] : Float2(0.0f, 0.0f);
                sum_pos = cur_pos;
            }
            else
            {
                cluster_count++;
                sum_pos = sum_pos + cur_pos;
            }
        }

        Float2 centroid = sum_pos * (1.0f / (float)cluster_count);
        float max_dist_sqr = 0.0f;
        for (int k = 0; k < cluster_count; k++)
        {
            float d_sqr = (positions[indices[cluster_start + k]] - centroid).length_squared();
            if (d_sqr > max_dist_sqr)
            {
                max_dist_sqr = d_sqr;
            }
        }
        out_clusters.push_back(SpatialParticleCluster{
            .member_start = cluster_start,
            .member_count = cluster_count,
            .centroid = centroid,
            .bounding_radius = MathUtils::sqrt(max_dist_sqr)});
    }
}
