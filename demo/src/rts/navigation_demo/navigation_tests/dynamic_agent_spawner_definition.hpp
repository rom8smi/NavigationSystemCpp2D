#ifndef DYNAMIC_AGENT_SPAWNER_DEFINITION_HPP
#define DYNAMIC_AGENT_SPAWNER_DEFINITION_HPP

#include "rts/navigation/aabb.hpp"
#include "rts/math/rgba.hpp"
#include <cstdint>

namespace rts
{
    struct DynamicAgentSpawnerDefinition
    {
        Rgba color;
        int agent_type;
        float speed;
        int number_to_spawn;
        uint64_t seed;
        Aabb spawn_bounds;
        bool use_spawn_grid_cells;
        int spawn_grid_cols;
        int spawn_grid_rows;
        float spawn_cell_wall_half_thickness;
        bool require_walkable_spawn;
        Aabb destination_bounds;
        bool use_removal_zone;
        Aabb removal_zone_bounds;
        float removal_arrival_distance;
        float remove_probability;
        float wait_min_seconds;
        float wait_max_seconds;
        float respawn_delay_min_seconds;
        float respawn_delay_max_seconds;
    };
}

#endif
