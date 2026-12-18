#ifndef RTS_NAV_MESH_TILE_HPP
#define RTS_NAV_MESH_TILE_HPP

#include <cstdint>
#include <vector>
#include "../aabb.hpp"
#include "../delaunator/delaunator.hpp"
#include "../constrainautor/constrainautor.hpp"
#include "fixed_point_grid_nav_mesh_builder.hpp"
#include "nav_mesh_tile_border_edge.hpp"
#include "../triangulation_grid_search.hpp"

using namespace std;

namespace rts
{
    struct NavMeshTile
    {
        int tile_x;
        int tile_y;
        Aabb bounds;
        int64_t fixed_origin_x;
        int64_t fixed_origin_y;
        int64_t fixed_width;
        int64_t fixed_height;
        bool has_built;
        int last_static_obstacles_count;
        int last_static_obstacles_version;

        vector<uint64_t> last_geom_hashes;
        vector<unsigned char> last_walk_states;

        FixedPointGridNavMeshBuilder builder;
        Delaunator delaunator;
        Constrainautor constrainautor;

        vector<Float2> points;
        vector<int64_t> fixed_x;
        vector<int64_t> fixed_y;
        vector<ConstraintEdge> constraint_edges;
        int world_bound_corners_count;

        vector<int> triangles_walkability;
        vector<bool> edges_walkability;
        vector<int> triangle_walkable_region_ids;
        int unwalkable_components_count;
        int walkable_regions_count;

        vector<NavMeshTileBorderEdge> border_left;
        vector<NavMeshTileBorderEdge> border_right;
        vector<NavMeshTileBorderEdge> border_bottom;
        vector<NavMeshTileBorderEdge> border_top;

        int world_tile_x;
        int world_tile_y;
        vector<uint64_t> last_sorted_geom_hashes;
        vector<unsigned char> last_sorted_walk_states;
        TriangulationGridSearch triangulation_grid_search;

        bool is_inserted_in_slots;
        vector<int> global_vertex_ids;
        vector<int> global_triangle_ids;
        vector<int> extra_split_triangle_ids;
        vector<int> extra_split_local_walk;
        vector<int> extra_split_local_reg;
        vector<int> mapped_unwalkable_ids;
        vector<int> mapped_walkable_ids;

        NavMeshTile();
    };
}

#endif
