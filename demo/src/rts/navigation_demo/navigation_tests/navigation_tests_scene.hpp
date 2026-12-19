#ifndef NAVIGATION_TESTS_SCENE_HPP
#define NAVIGATION_TESTS_SCENE_HPP

#include "manual_obstacle_spawner.hpp"
#include "dynamic_gate_spawner.hpp"
#include "chained_obstacle_spawner.hpp"
#include "random_dynamic_obstacles_spawner.hpp"
#include "random_obstacles_spawner.hpp"
#include "manual_agent_spawner.hpp"
#include "manual_agent_rectangular_spawner.hpp"
#include "manual_agent_circular_spawner.hpp"
#include "random_dynamic_agents_spawner.hpp"
#include "random_dynamic_obstacle.hpp"
#include "random_dynamic_agent.hpp"
#include "maze_agent_group_definition.hpp"
#include "rts/navigation/obstacle.hpp"
#include "rts/navigation/aabb.hpp"
#include <cstdint>
#include <vector>

using namespace std;

namespace rts
{
    struct NavigationTestsScene
    {
        vector<ManualObstacleSpawner> manual_obstacle_spawners;
        vector<DynamicGateSpawner> dynamic_gate_spawners;
        vector<ChainedObstacleSpawner> chained_obstacle_spawners;
        vector<RandomDynamicObstaclesSpawner> random_dynamic_obstacle_spawners;
        vector<RandomObstaclesSpawner> random_obstacle_spawners;
        vector<ManualAgentSpawner> manual_agent_spawners;
        vector<ManualAgentRectangularSpawner> manual_agent_rectangular_spawners;
        vector<ManualAgentCircularSpawner> manual_agent_circular_spawners;
        vector<RandomDynamicAgentsSpawner> random_dynamic_agent_spawners;
        vector<RandomDynamicObstacle> random_dynamic_obstacles;
        vector<RandomDynamicAgent> random_dynamic_agents;
        vector<Obstacle> manual_obstacles;
        bool random_dynamic_obstacles_visible;
        bool has_manual_world_bounds;
        Aabb manual_world_bounds;
        bool starts_paused;
        bool default_show_paths;
        bool default_show_obstacles;
        bool has_manual_target;
        Float2 manual_target_position;
        bool streaming_enabled;
        float streaming_tile_size;
        int streaming_tile_cols;
        int streaming_tile_rows;
        Float2 streaming_pan_velocity;
        Float2 streaming_initial_center;
        uint64_t streaming_obstacle_seed;
        int streaming_obstacles_per_tile;
        float streaming_obstacle_min_size;
        float streaming_obstacle_max_size;
        Float2 streaming_spawn_keepout_center;
        Float2 streaming_spawn_keepout_half_size;
        Float2 streaming_target_keepout_center;
        Float2 streaming_target_keepout_half_size;
        bool maze_enabled;
        uint64_t maze_seed;
        int maze_cols;
        int maze_rows;
        float maze_cell_pitch;
        float maze_wall_thickness;
        Aabb maze_bounds;
        Aabb maze_left_escape_bounds;
        Aabb maze_right_escape_bounds;
        float maze_wait_min_seconds;
        float maze_wait_max_seconds;
        float maze_respawn_delay_min_seconds;
        float maze_respawn_delay_max_seconds;
        vector<MazeAgentGroupDefinition> maze_agent_groups;

        NavigationTestsScene();
        void create_scene_properties(int current_scene_index);
        void apply_scene_scale(float scene_scale);
        void create_blocked_destination_scene();
        void create_blocked_destination_with_bridge_scene();
        void create_central_passage_scene();
        void create_chained_obstacles_scene();
        void create_circles_scene();
        void create_rectangle_spawners_scene();
        void create_rectangle_spawners_circle_obstacles_scene();
        void create_rectangle_spawners_with_obstacles_scene();
        void create_random_dynamic_obstacles_scene();
        void create_random_obstacles_scene();
        void create_random_rotated_obstacles_scene();
        void create_spiral_scene();
        void create_manual_agent_controller_scene();
        void create_paths_rendering_scene();
        void create_file_load();
        void create_head_on_pair_scene();
        void create_opposing_corridor_scene();
        void create_building_detour_scene();
        void create_dense_crowd_crossing_scene();
        void create_large_scale_10k_scene();
        void create_large_scale_20k_scene();
        void create_large_scale_dynamic_obstacles_scene();
        void create_streaming_terrain_scene();
        void create_multi_pass_battlefield_scene();
        void create_dynamic_town_and_gates_scene();
        void create_mixed_radius_rally_scene();
        void create_interactive_large_scale_battlefield_scene();
        void create_maze_scene();
        void create_large_scale_battlefield_scene(
            float world_half_extent,
            int zone_grid_cols,
            int zone_grid_rows,
            int agents_per_army,
            int scattered_obstacle_count,
            uint64_t obstacle_seed);
        static bool does_rect_overlap_with_margin(
            const Float2 &center_a,
            float half_w_a,
            float half_h_a,
            const Float2 &center_b,
            float half_w_b,
            float half_h_b,
            float margin);
        void reset();
    };
}

#endif
