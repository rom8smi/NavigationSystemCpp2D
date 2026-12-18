#include "nav_mesh_tile.hpp"

namespace rts
{
    NavMeshTile::NavMeshTile()
    {
        tile_x = 0;
        tile_y = 0;
        bounds = Aabb{
            .minX = 0.0f,
            .maxX = 0.0f,
            .minY = 0.0f,
            .maxY = 0.0f};
        fixed_origin_x = 0;
        fixed_origin_y = 0;
        fixed_width = 1;
        fixed_height = 1;
        has_built = false;
        last_static_obstacles_count = -1;
        last_static_obstacles_version = -1;
        world_bound_corners_count = 0;
        unwalkable_components_count = 0;
        walkable_regions_count = 0;
        world_tile_x = 0;
        world_tile_y = 0;
        is_inserted_in_slots = false;
    }
}
