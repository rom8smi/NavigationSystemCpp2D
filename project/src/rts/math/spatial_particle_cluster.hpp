#ifndef RTS_SPATIAL_PARTICLE_CLUSTER_HPP
#define RTS_SPATIAL_PARTICLE_CLUSTER_HPP

#include "float2.hpp"

namespace rts
{
    struct SpatialParticleCluster
    {
        int member_start;
        int member_count;
        Float2 centroid;
        float bounding_radius;
    };
}

#endif
