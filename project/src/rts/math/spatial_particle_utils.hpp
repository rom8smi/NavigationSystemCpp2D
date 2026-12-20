#ifndef RTS_SPATIAL_PARTICLE_UTILS_HPP
#define RTS_SPATIAL_PARTICLE_UTILS_HPP

#include <cstdint>
#include <vector>
#include "float2.hpp"
#include "spatial_particle_cluster.hpp"

using namespace std;

namespace rts
{
    struct SpatialParticleUtils
    {
        static uint32_t spread_bits_16(uint32_t value);
        static uint32_t compute_morton_code_2d(uint32_t quantized_x, uint32_t quantized_y);
        static void sort_indices_by_morton_2d(const vector<Float2> &positions, vector<int> &indices);
        static void build_count_merge_clusters(
            const vector<Float2> &positions,
            vector<int> &indices,
            int target_count,
            vector<SpatialParticleCluster> &out_clusters);
        static void build_subdivision_counts(
            int source_count,
            int target_count,
            vector<int> &out_copies_per_source);
        static Float2 compute_subdivision_offset(
            int source_index,
            int child_index,
            int total_children,
            float spacing_radius);
        static void build_spatial_clusters(
            const vector<Float2> &positions,
            const vector<Float2> &headings,
            const vector<Float2> &destinations,
            vector<int> &indices,
            int max_cluster_size,
            float max_cluster_radius,
            float min_heading_dot,
            float max_destination_distance,
            vector<SpatialParticleCluster> &out_clusters);
    };
}

#endif
