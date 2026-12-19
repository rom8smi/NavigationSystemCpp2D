#include "navigation_tests_scene.hpp"
#include "navigation_tests_scene_indices.hpp"
#include "rts/navigation/navigation_file_export.hpp"
#include "rts/navigation/obstacle_utils.hpp"
#include "rts/math/random.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    NavigationTestsScene::NavigationTestsScene()
    {
        random_dynamic_obstacles_visible = false;
        has_manual_world_bounds = false;
        starts_paused = false;
        default_show_paths = false;
        default_show_obstacles = true;
        has_manual_target = false;
        manual_target_position = Float2(0.0f, 0.0f);
        streaming_enabled = false;
        streaming_tile_size = 200.0f;
        streaming_tile_cols = 5;
        streaming_tile_rows = 5;
        streaming_pan_velocity = Float2(0.0f, 0.0f);
        streaming_initial_center = Float2(0.0f, 0.0f);
        streaming_obstacle_seed = 99001ULL;
        streaming_obstacles_per_tile = 16;
        streaming_obstacle_min_size = 12.0f;
        streaming_obstacle_max_size = 36.0f;
        streaming_spawn_keepout_center = Float2(0.0f, 0.0f);
        streaming_spawn_keepout_half_size = Float2(0.0f, 0.0f);
        streaming_target_keepout_center = Float2(0.0f, 0.0f);
        streaming_target_keepout_half_size = Float2(0.0f, 0.0f);
        maze_enabled = false;
        maze_seed = 424242ULL;
        maze_cols = 11;
        maze_rows = 11;
        maze_cell_pitch = 14.0f;
        maze_wall_thickness = 2.0f;
        maze_bounds = Aabb{.minX = 0.0f, .maxX = 0.0f, .minY = 0.0f, .maxY = 0.0f};
        maze_left_escape_bounds = Aabb{.minX = 0.0f, .maxX = 0.0f, .minY = 0.0f, .maxY = 0.0f};
        maze_right_escape_bounds = Aabb{.minX = 0.0f, .maxX = 0.0f, .minY = 0.0f, .maxY = 0.0f};
        maze_wait_min_seconds = 2.5f;
        maze_wait_max_seconds = 5.0f;
        maze_respawn_delay_min_seconds = 0.4f;
        maze_respawn_delay_max_seconds = 1.2f;
    }

    void NavigationTestsScene::create_scene_properties(int current_scene_index)
    {
        has_manual_world_bounds = false;
        starts_paused = false;
        default_show_paths = false;
        default_show_obstacles = true;
        has_manual_target = false;
        manual_target_position = Float2(0.0f, 0.0f);
        streaming_enabled = false;
        streaming_tile_size = 200.0f;
        streaming_tile_cols = 5;
        streaming_tile_rows = 5;
        streaming_pan_velocity = Float2(0.0f, 0.0f);
        streaming_initial_center = Float2(0.0f, 0.0f);
        streaming_obstacle_seed = 99001ULL;
        streaming_obstacles_per_tile = 16;
        streaming_obstacle_min_size = 12.0f;
        streaming_obstacle_max_size = 36.0f;
        streaming_spawn_keepout_center = Float2(0.0f, 0.0f);
        streaming_spawn_keepout_half_size = Float2(0.0f, 0.0f);
        streaming_target_keepout_center = Float2(0.0f, 0.0f);
        streaming_target_keepout_half_size = Float2(0.0f, 0.0f);
        maze_enabled = false;
        maze_seed = 424242ULL;
        maze_cols = 11;
        maze_rows = 11;
        maze_cell_pitch = 14.0f;
        maze_wall_thickness = 2.0f;
        maze_bounds = Aabb{.minX = 0.0f, .maxX = 0.0f, .minY = 0.0f, .maxY = 0.0f};
        maze_left_escape_bounds = Aabb{.minX = 0.0f, .maxX = 0.0f, .minY = 0.0f, .maxY = 0.0f};
        maze_right_escape_bounds = Aabb{.minX = 0.0f, .maxX = 0.0f, .minY = 0.0f, .maxY = 0.0f};
        maze_wait_min_seconds = 2.5f;
        maze_wait_max_seconds = 5.0f;
        maze_respawn_delay_min_seconds = 0.4f;
        maze_respawn_delay_max_seconds = 1.2f;
        maze_agent_groups.clear();
        Debug::clear();

        if (current_scene_index == NavigationTestsSceneIndices::BLOCKED_DESTINATION)
        {
            create_blocked_destination_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::BLOCKED_DESTINATION_WITH_BRIDGE)
        {
            create_blocked_destination_with_bridge_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::CENTRAL_PASSAGE)
        {
            create_central_passage_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::CHAINED_OBSTACLES)
        {
            create_chained_obstacles_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::CIRCLES)
        {
            create_circles_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::RECTANGLE_SPAWNERS)
        {
            create_rectangle_spawners_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::RECTANGLE_SPAWNERS_CIRCLE_OBSTACLES)
        {
            create_rectangle_spawners_circle_obstacles_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::RECTANGLE_SPAWNERS_WITH_OBSTACLES)
        {
            create_rectangle_spawners_with_obstacles_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::RANDOM_DYNAMIC_OBSTACLES)
        {
            create_random_dynamic_obstacles_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::RANDOM_OBSTACLES)
        {
            create_random_obstacles_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::RANDOM_ROTATED_OBSTACLES)
        {
            create_random_rotated_obstacles_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::SPIRAL)
        {
            create_spiral_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::MANUAL_AGENT_CONTROLLER)
        {
            create_manual_agent_controller_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::PATHS_RENDERING)
        {
            create_paths_rendering_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::FILE_LOAD)
        {
            create_file_load();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::HEAD_ON_PAIR)
        {
            create_head_on_pair_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::OPPOSING_CORRIDOR)
        {
            create_opposing_corridor_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::BUILDING_DETOUR)
        {
            create_building_detour_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::DENSE_CROWD_CROSSING)
        {
            create_dense_crowd_crossing_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::LARGE_SCALE_10K)
        {
            create_large_scale_10k_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::LARGE_SCALE_20K)
        {
            create_large_scale_20k_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::LARGE_SCALE_DYNAMIC_OBSTACLES)
        {
            create_large_scale_dynamic_obstacles_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::STREAMING_TERRAIN)
        {
            create_streaming_terrain_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::MULTI_PASS_BATTLEFIELD)
        {
            create_multi_pass_battlefield_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::DYNAMIC_TOWN_AND_GATES)
        {
            create_dynamic_town_and_gates_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::MIXED_RADIUS_RALLY)
        {
            create_mixed_radius_rally_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::LARGE_SCALE_BATTLEFIELD)
        {
            create_interactive_large_scale_battlefield_scene();
        }
        else if (current_scene_index == NavigationTestsSceneIndices::MAZE)
        {
            create_maze_scene();
        }
        else
        {
            create_blocked_destination_scene();
        }
    }

    void NavigationTestsScene::apply_scene_scale(float scene_scale)
    {
        float area_scale = MathUtils::clamp(scene_scale, 0.1f, 10.0f);
        if (MathUtils::abs(area_scale - 1.0f) <= 0.0001f)
        {
            return;
        }

        float linear_scale = MathUtils::sqrt(area_scale);

        if (!has_manual_world_bounds)
        {
            has_manual_world_bounds = true;
            manual_world_bounds = Aabb{
                .minX = -50.0f * linear_scale,
                .maxX = 50.0f * linear_scale,
                .minY = -50.0f * linear_scale,
                .maxY = 50.0f * linear_scale};
        }
        else
        {
            manual_world_bounds.minX *= linear_scale;
            manual_world_bounds.maxX *= linear_scale;
            manual_world_bounds.minY *= linear_scale;
            manual_world_bounds.maxY *= linear_scale;
        }

        int manual_obstacle_spawners_count = manual_obstacle_spawners.size();
        for (int i = 0; i < manual_obstacle_spawners_count; i++)
        {
            manual_obstacle_spawners[i].center = manual_obstacle_spawners[i].center * linear_scale;
            manual_obstacle_spawners[i].size.x *= linear_scale;
            manual_obstacle_spawners[i].size.z *= linear_scale;
        }

        int dynamic_gate_spawners_count = dynamic_gate_spawners.size();
        for (int i = 0; i < dynamic_gate_spawners_count; i++)
        {
            dynamic_gate_spawners[i].center = dynamic_gate_spawners[i].center * linear_scale;
            dynamic_gate_spawners[i].size.x *= linear_scale;
            dynamic_gate_spawners[i].size.z *= linear_scale;
        }

        int chained_obstacle_spawners_count = chained_obstacle_spawners.size();
        for (int i = 0; i < chained_obstacle_spawners_count; i++)
        {
            chained_obstacle_spawners[i].start = chained_obstacle_spawners[i].start * linear_scale;
            chained_obstacle_spawners[i].obstacle_size *= linear_scale;
        }

        int random_obstacle_spawners_count = random_obstacle_spawners.size();
        for (int i = 0; i < random_obstacle_spawners_count; i++)
        {
            random_obstacle_spawners[i].min = random_obstacle_spawners[i].min * linear_scale;
            random_obstacle_spawners[i].max = random_obstacle_spawners[i].max * linear_scale;
            random_obstacle_spawners[i].min_size = random_obstacle_spawners[i].min_size * linear_scale;
            random_obstacle_spawners[i].max_size = random_obstacle_spawners[i].max_size * linear_scale;
        }

        int random_dynamic_obstacle_spawners_count = random_dynamic_obstacle_spawners.size();
        for (int i = 0; i < random_dynamic_obstacle_spawners_count; i++)
        {
            random_dynamic_obstacle_spawners[i].min = random_dynamic_obstacle_spawners[i].min * linear_scale;
            random_dynamic_obstacle_spawners[i].max = random_dynamic_obstacle_spawners[i].max * linear_scale;
            random_dynamic_obstacle_spawners[i].min_size = random_dynamic_obstacle_spawners[i].min_size * linear_scale;
            random_dynamic_obstacle_spawners[i].max_size = random_dynamic_obstacle_spawners[i].max_size * linear_scale;
        }

        int manual_obstacles_count = manual_obstacles.size();
        for (int i = 0; i < manual_obstacles_count; i++)
        {
            int corners_count = manual_obstacles[i].obstacleCorners.size();
            vector<Float2> scaled_corners;
            scaled_corners.resize(corners_count);
            for (int j = 0; j < corners_count; j++)
            {
                scaled_corners[j] = manual_obstacles[i].obstacleCorners[j] * linear_scale;
            }
            manual_obstacles[i] = ObstacleUtils::Create(scaled_corners, manual_obstacles[i].isWalkable);
        }

        int manual_agent_spawners_count = manual_agent_spawners.size();
        for (int i = 0; i < manual_agent_spawners_count; i++)
        {
            manual_agent_spawners[i].position = manual_agent_spawners[i].position * linear_scale;
            manual_agent_spawners[i].destination = manual_agent_spawners[i].destination * linear_scale;
        }

        int manual_agent_rectangular_spawners_count = manual_agent_rectangular_spawners.size();
        for (int i = 0; i < manual_agent_rectangular_spawners_count; i++)
        {
            manual_agent_rectangular_spawners[i].center = manual_agent_rectangular_spawners[i].center * linear_scale;
            manual_agent_rectangular_spawners[i].size = manual_agent_rectangular_spawners[i].size * linear_scale;
            manual_agent_rectangular_spawners[i].destination = manual_agent_rectangular_spawners[i].destination * linear_scale;
            manual_agent_rectangular_spawners[i].number_to_spawn = MathUtils::max(
                1,
                MathUtils::round_to_int((float)manual_agent_rectangular_spawners[i].number_to_spawn * area_scale));
        }

        int manual_agent_circular_spawners_count = manual_agent_circular_spawners.size();
        for (int i = 0; i < manual_agent_circular_spawners_count; i++)
        {
            manual_agent_circular_spawners[i].center = manual_agent_circular_spawners[i].center * linear_scale;
            manual_agent_circular_spawners[i].radius *= linear_scale;
            manual_agent_circular_spawners[i].number_to_spawn = MathUtils::max(
                1,
                MathUtils::round_to_int((float)manual_agent_circular_spawners[i].number_to_spawn * area_scale));
        }

        int random_dynamic_agent_spawners_count = random_dynamic_agent_spawners.size();
        for (int i = 0; i < random_dynamic_agent_spawners_count; i++)
        {
            int inner_count = random_dynamic_agent_spawners[i].manual_agent_rectangular_spawners.size();
            for (int j = 0; j < inner_count; j++)
            {
                random_dynamic_agent_spawners[i].manual_agent_rectangular_spawners[j].center =
                    random_dynamic_agent_spawners[i].manual_agent_rectangular_spawners[j].center * linear_scale;
                random_dynamic_agent_spawners[i].manual_agent_rectangular_spawners[j].size =
                    random_dynamic_agent_spawners[i].manual_agent_rectangular_spawners[j].size * linear_scale;
                random_dynamic_agent_spawners[i].manual_agent_rectangular_spawners[j].destination =
                    random_dynamic_agent_spawners[i].manual_agent_rectangular_spawners[j].destination * linear_scale;
                random_dynamic_agent_spawners[i].manual_agent_rectangular_spawners[j].number_to_spawn = MathUtils::max(
                    1,
                    MathUtils::round_to_int((float)random_dynamic_agent_spawners[i].manual_agent_rectangular_spawners[j].number_to_spawn * area_scale));
            }
        }

        if (has_manual_target)
        {
            manual_target_position = manual_target_position * linear_scale;
        }

        if (streaming_enabled)
        {
            streaming_tile_size *= linear_scale;
            streaming_initial_center = streaming_initial_center * linear_scale;
            streaming_pan_velocity = streaming_pan_velocity * linear_scale;
            streaming_obstacle_min_size *= linear_scale;
            streaming_obstacle_max_size *= linear_scale;
            streaming_spawn_keepout_center = streaming_spawn_keepout_center * linear_scale;
            streaming_spawn_keepout_half_size = streaming_spawn_keepout_half_size * linear_scale;
            streaming_target_keepout_center = streaming_target_keepout_center * linear_scale;
            streaming_target_keepout_half_size = streaming_target_keepout_half_size * linear_scale;
        }

        if (maze_enabled)
        {
            maze_cell_pitch *= linear_scale;
            maze_wall_thickness *= linear_scale;
            maze_bounds.minX *= linear_scale;
            maze_bounds.maxX *= linear_scale;
            maze_bounds.minY *= linear_scale;
            maze_bounds.maxY *= linear_scale;
            maze_left_escape_bounds.minX *= linear_scale;
            maze_left_escape_bounds.maxX *= linear_scale;
            maze_left_escape_bounds.minY *= linear_scale;
            maze_left_escape_bounds.maxY *= linear_scale;
            maze_right_escape_bounds.minX *= linear_scale;
            maze_right_escape_bounds.maxX *= linear_scale;
            maze_right_escape_bounds.minY *= linear_scale;
            maze_right_escape_bounds.maxY *= linear_scale;

            int maze_groups_count = maze_agent_groups.size();
            for (int i = 0; i < maze_groups_count; i++)
            {
                maze_agent_groups[i].number_to_spawn = MathUtils::max(
                    1,
                    MathUtils::round_to_int((float)maze_agent_groups[i].number_to_spawn * area_scale));
            }
        }
    }

    void NavigationTestsScene::create_blocked_destination_scene()
    {
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-4.0f, -12.0f),
            .size = Float3(10.0f, 10.0f, 150.0f),
            .is_visible = true,
            .is_walkable = false});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
                .center = Float2(-40.0f, 0.0f),
                .size = Float2(40.0f, 40.0f),
                .number_to_spawn = 400,
                .destination = Float2(35.0f, 0.0f),
                .agent_type = 0,
                .seed = 0});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
                .center = Float2(20.0f, 0.0f),
                .size = Float2(20.0f, 40.0f),
                .number_to_spawn = 400,
                .destination = Float2(-34.0f, 0.0f),
                .agent_type = 1,
                .seed = 1});
    }

    void NavigationTestsScene::create_blocked_destination_with_bridge_scene()
    {
        default_show_obstacles = false;

        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-4.0f, -12.0f),
            .size = Float3(10.0f, 10.0f, 150.0f),
            .is_visible = false,
            .is_walkable = false});

        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-4.0f, 0.0f),
            .size = Float3(15.0f, 10.0f, 20.0f),
            .is_visible = false,
            .is_walkable = true});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
                .center = Float2(-40.0f, 0.0f),
                .size = Float2(40.0f, 40.0f),
                .number_to_spawn = 400,
                .destination = Float2(35.0f, 0.0f),
                .agent_type = 0,
                .seed = 0});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
                .center = Float2(20.0f, 0.0f),
                .size = Float2(20.0f, 40.0f),
                .number_to_spawn = 400,
                .destination = Float2(-34.0f, 0.0f),
                .agent_type = 1,
                .seed = 1});
    }

    void NavigationTestsScene::create_central_passage_scene()
    {
        manual_agent_circular_spawners.push_back(
            ManualAgentCircularSpawner{
                .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
                .center = Float2(0.0f, 0.0f),
                .radius = 40.0f,
                .number_to_spawn = 400,
                .set_destination_opposite_in_circle = true,
                .agent_type = 0,
                .seed = 0});

        manual_agent_circular_spawners.push_back(
            ManualAgentCircularSpawner{
                .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
                .center = Float2(0.0f, 0.0f),
                .radius = 40.0f,
                .number_to_spawn = 400,
                .set_destination_opposite_in_circle = true,
                .agent_type = 0,
                .seed = 1});
    }

    void NavigationTestsScene::create_chained_obstacles_scene()
    {
        default_show_obstacles = false;

        chained_obstacle_spawners.push_back(ChainedObstacleSpawner{
            .start = Float2(0.0f, 50.0f),
            .number_to_spawn = 300,
            .obstacle_size = 0.3f,
            .chain_direction = Float2(0.0f, -1.0f),
            .is_visible = false});
    }

    void NavigationTestsScene::create_circles_scene()
    {
        // Obstacle 1
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.1f, -28.3f),
            .size = Float3(65.0f, 10.0f, 5.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 2
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(32.8f, 1.2f),
            .size = Float3(5.0f, 10.0f, 65.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 3
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.1f, -7.9f),
            .size = Float3(25.0f, 10.0f, 5.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 4
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(9.4f, 1.5f),
            .size = Float3(5.0f, 10.0f, 20.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 5
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-30.0f, 1.2f),
            .size = Float3(5.0f, 10.0f, 65.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 6
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.1f, 30.9f),
            .size = Float3(65.0f, 10.0f, 5.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 7
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.1f, 11.8f),
            .size = Float3(25.0f, 10.0f, 5.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 8
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-10.0f, 1.5f),
            .size = Float3(5.0f, 10.0f, 20.0f),
            .is_visible = true,
            .is_walkable = false});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
                .center = Float2(0.0f, 0.0f),
                .size = Float2(10.0f, 10.0f),
                .number_to_spawn = 100,
                .destination = Float2(-42.0f, 42.0f),
                .agent_type = 1,
                .seed = 0});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
                .center = Float2(-40.0f, 40.0f),
                .size = Float2(10.0f, 10.0f),
                .number_to_spawn = 100,
                .destination = Float2(40.0f, -40.0f),
                .agent_type = 0,
                .seed = 1});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(0.0f, 1.0f, 0.0f, 1.0f),
                .center = Float2(20.0f, -20.0f),
                .size = Float2(10.0f, 10.0f),
                .number_to_spawn = 100,
                .destination = Float2(-40.0f, 40.0f),
                .agent_type = 2,
                .seed = 1});
    }

    void NavigationTestsScene::create_rectangle_spawners_scene()
    {
        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
                .center = Float2(-20.0f, 0.0f),
                .size = Float2(30.0f, 30.0f),
                .number_to_spawn = 400,
                .destination = Float2(35.0f, 0.0f),
                .agent_type = 0,
                .seed = 0});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
                .center = Float2(20.0f, 0.0f),
                .size = Float2(30.0f, 30.0f),
                .number_to_spawn = 400,
                .destination = Float2(-34.0f, 0.0f),
                .agent_type = 1,
                .seed = 1});
    }

    void NavigationTestsScene::create_rectangle_spawners_circle_obstacles_scene()
    {
        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
                .center = Float2(-20.0f, 0.0f),
                .size = Float2(30.0f, 30.0f),
                .number_to_spawn = 400,
                .destination = Float2(35.0f, 0.0f),
                .agent_type = 0,
                .seed = 0});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
                .center = Float2(20.0f, 0.0f),
                .size = Float2(30.0f, 30.0f),
                .number_to_spawn = 400,
                .destination = Float2(-34.0f, 0.0f),
                .agent_type = 1,
                .seed = 1});

        for (int i = 0; i < 7; i++)
        {
            Float2 position = Float2(0.0f, -24.0f + i * 8.0f);
            manual_agent_spawners.push_back(
                ManualAgentSpawner{
                    .color = Rgba(0.53f, 0.42f, 0.235f, 1.0f),
                    .position = position,
                    .destination = position,
                    .agent_type = 3});
        }
    }

    void NavigationTestsScene::create_rectangle_spawners_with_obstacles_scene()
    {
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-15.4f, 12.0f),
            .size = Float3(10.0f, 10.0f, 86.0f),
            .is_visible = true,
            .is_walkable = false});

        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(16.3f, -11.2f),
            .size = Float3(10.0f, 10.0f, 84.5f),
            .is_visible = true,
            .is_walkable = false});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
                .center = Float2(-30.0f, 0.0f),
                .size = Float2(15.0f, 30.0f),
                .number_to_spawn = 400,
                .destination = Float2(35.0f, 0.0f),
                .agent_type = 0,
                .seed = 0});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
                .center = Float2(30.0f, 0.0f),
                .size = Float2(15.0f, 30.0f),
                .number_to_spawn = 400,
                .destination = Float2(-34.0f, 0.0f),
                .agent_type = 1,
                .seed = 1});
    }

    void NavigationTestsScene::create_random_dynamic_obstacles_scene()
    {
        random_dynamic_obstacles_visible = true;

        random_dynamic_obstacle_spawners.push_back(
            RandomDynamicObstaclesSpawner{
                .min = Float2(-50.0f, -50.0f),
                .max = Float2(50.0f, 50.0f),
                .min_size = Float2(0.3f, 0.3f),
                .max_size = Float2(9.3f, 9.3f),
                .seed = 2,
                .randomize_rotation = true,
                .creation_time_interval = 0.1f,
                .remaining_time_min = 15.0f,
                .remaining_time_max = 20.0f,
                .creation_time_passed = 0.0f});

        vector<ManualAgentRectangularSpawner> inner_spawners;
        inner_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
                .center = Float2(-20.0f, 0.0f),
                .size = Float2(30.0f, 30.0f),
                .number_to_spawn = 400,
                .destination = Float2(35.0f, 0.0f),
                .agent_type = 0,
                .seed = 0});

        inner_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
                .center = Float2(20.0f, 0.0f),
                .size = Float2(30.0f, 30.0f),
                .number_to_spawn = 400,
                .destination = Float2(-34.0f, 0.0f),
                .agent_type = 1,
                .seed = 1});

        random_dynamic_agent_spawners.push_back(RandomDynamicAgentsSpawner{
            .manual_agent_rectangular_spawners = inner_spawners});
    }

    void NavigationTestsScene::create_random_obstacles_scene()
    {
        random_dynamic_obstacles_visible = true;

        random_obstacle_spawners.push_back(
            RandomObstaclesSpawner{
                .number_to_spawn = 40,
                .min = Float2(-50.0f, -50.0f),
                .max = Float2(50.0f, 50.0f),
                .min_size = Float2(0.3f, 0.3f),
                .max_size = Float2(9.3f, 9.3f),
                .seed = 2,
                .randomize_rotation = false});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
                .center = Float2(-20.0f, 0.0f),
                .size = Float2(30.0f, 30.0f),
                .number_to_spawn = 400,
                .destination = Float2(35.0f, 0.0f),
                .agent_type = 0,
                .seed = 0});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
                .center = Float2(20.0f, 0.0f),
                .size = Float2(30.0f, 30.0f),
                .number_to_spawn = 400,
                .destination = Float2(-34.0f, 0.0f),
                .agent_type = 1,
                .seed = 1});
    }

    void NavigationTestsScene::create_random_rotated_obstacles_scene()
    {
        random_dynamic_obstacles_visible = true;

        random_obstacle_spawners.push_back(
            RandomObstaclesSpawner{
                .number_to_spawn = 40,
                .min = Float2(-50.0f, -50.0f),
                .max = Float2(50.0f, 50.0f),
                .min_size = Float2(0.3f, 0.3f),
                .max_size = Float2(9.3f, 9.3f),
                .seed = 2,
                .randomize_rotation = true});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
                .center = Float2(-20.0f, 0.0f),
                .size = Float2(30.0f, 30.0f),
                .number_to_spawn = 400,
                .destination = Float2(35.0f, 0.0f),
                .agent_type = 0,
                .seed = 0});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
                .center = Float2(20.0f, 0.0f),
                .size = Float2(30.0f, 30.0f),
                .number_to_spawn = 400,
                .destination = Float2(-34.0f, 0.0f),
                .agent_type = 1,
                .seed = 1});
    }

    void NavigationTestsScene::create_spiral_scene()
    {
        // Obstacle 1
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-31.8f, 12.0f),
            .size = Float3(5.0f, 10.0f, 86.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 2
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.1f, -28.3f),
            .size = Float3(65.0f, 10.0f, 5.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 3
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(32.8f, 1.2f),
            .size = Float3(5.0f, 10.0f, 65.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 4
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(8.8f, 30.8f),
            .size = Float3(48.0f, 10.0f, 5.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 5
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-12.3f, 10.8f),
            .size = Float3(5.0f, 10.0f, 43.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 6
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.1f, -7.9f),
            .size = Float3(25.0f, 10.0f, 5.0f),
            .is_visible = true,
            .is_walkable = false});
        // Obstacle 7
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(9.4f, 1.5f),
            .size = Float3(5.0f, 10.0f, 20.0f),
            .is_visible = true,
            .is_walkable = false});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
                .center = Float2(-40.0f, 40.0f),
                .size = Float2(10.0f, 10.0f),
                .number_to_spawn = 400,
                .destination = Float2(0.0f, 0.0f),
                .agent_type = 0,
                .seed = 0});

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
                .center = Float2(0.0f, 0.0f),
                .size = Float2(10.0f, 10.0f),
                .number_to_spawn = 400,
                .destination = Float2(-42.0f, 42.0f),
                .agent_type = 1,
                .seed = 1});
    }

    void NavigationTestsScene::create_manual_agent_controller_scene()
    {
        starts_paused = true;
        default_show_paths = true;
        has_manual_target = true;
        manual_target_position = Float2(-34.0f, 44.2f);

        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(25.9f, -26.8f),
            .size = Float3(16.7f, 2.0f, 13.3f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(1.4f, -0.1f),
            .size = Float3(23.3f, 2.0f, 6.7f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-11.8f, 20.0f),
            .size = Float3(10.0f, 2.0f, 23.3f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(28.3f, 19.2f),
            .size = Float3(10.0f, 2.0f, 10.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(1.2f, -24.1f),
            .size = Float3(10.0f, 2.0f, 23.3f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-25.4f, -23.1f),
            .size = Float3(10.0f, 2.0f, 10.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-28.13f, -12.39f),
            .size = Float3(10.0f, 2.0f, 10.0f),
            .is_visible = true,
            .is_walkable = false});

        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(37.7f, -42.2f),
            .destination = Float2(-34.0f, 44.2f),
            .agent_type = 0});
    }

    void NavigationTestsScene::create_paths_rendering_scene()
    {
        starts_paused = true;
        default_show_paths = true;
        has_manual_target = true;
        manual_target_position = Float2(-34.0f, 44.2f);

        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(25.9f, -26.8f),
            .size = Float3(16.7f, 2.0f, 13.3f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(1.4f, -0.1f),
            .size = Float3(23.3f, 2.0f, 6.7f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-11.8f, 20.0f),
            .size = Float3(10.0f, 2.0f, 23.3f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(28.3f, 19.2f),
            .size = Float3(10.0f, 2.0f, 10.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(1.2f, -24.1f),
            .size = Float3(10.0f, 2.0f, 23.3f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-25.4f, -23.1f),
            .size = Float3(10.0f, 2.0f, 10.0f),
            .is_visible = true,
            .is_walkable = false});

        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(37.7f, -42.2f),
            .destination = Float2(-34.0f, 44.2f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(-24.4f, -42.2f),
            .destination = Float2(-34.0f, 44.2f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(-8.9f, -10.0f),
            .destination = Float2(-34.0f, 44.2f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(39.0f, 17.6f),
            .destination = Float2(-34.0f, 44.2f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(17.4f, -17.6f),
            .destination = Float2(-34.0f, 44.2f),
            .agent_type = 0});
    }

    void NavigationTestsScene::create_file_load()
    {
        has_manual_world_bounds = true;
        NavigationFileExport::load(manual_obstacles, manual_world_bounds);
    }

    void NavigationTestsScene::create_head_on_pair_scene()
    {
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
            .position = Float2(-20.0f, 0.0f),
            .destination = Float2(20.0f, 0.0f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(20.0f, 0.0f),
            .destination = Float2(-20.0f, 0.0f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
            .position = Float2(-20.0f, 10.0f),
            .destination = Float2(20.0f, 10.0f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(20.0f, 10.2f),
            .destination = Float2(-20.0f, 10.2f),
            .agent_type = 0});
    }

    void NavigationTestsScene::create_opposing_corridor_scene()
    {
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.0f, 8.0f),
            .size = Float3(70.0f, 4.0f, 4.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.0f, -8.0f),
            .size = Float3(70.0f, 4.0f, 4.0f),
            .is_visible = true,
            .is_walkable = false});

        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
            .center = Float2(-28.0f, 0.0f),
            .size = Float2(12.0f, 9.0f),
            .number_to_spawn = 40,
            .destination = Float2(30.0f, 0.0f),
            .agent_type = 0,
            .seed = 10});

        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .center = Float2(28.0f, 0.0f),
            .size = Float2(12.0f, 9.0f),
            .number_to_spawn = 40,
            .destination = Float2(-30.0f, 0.0f),
            .agent_type = 0,
            .seed = 11});
    }

    void NavigationTestsScene::create_building_detour_scene()
    {
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.0f, 0.0f),
            .size = Float3(30.0f, 4.0f, 6.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-18.0f, 16.0f),
            .size = Float3(18.0f, 4.0f, 5.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(16.0f, -15.0f),
            .size = Float3(20.0f, 4.0f, 5.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(22.0f, 14.0f),
            .size = Float3(14.0f, 4.0f, 5.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(26.0f, 18.0f),
            .size = Float3(5.0f, 4.0f, 14.0f),
            .is_visible = true,
            .is_walkable = false});

        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
            .position = Float2(-14.0f, -5.0f),
            .destination = Float2(-14.0f, 5.0f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(14.0f, -5.0f),
            .destination = Float2(14.0f, 5.0f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
            .position = Float2(-6.0f, -5.0f),
            .destination = Float2(-6.0f, 5.0f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(6.0f, -5.0f),
            .destination = Float2(6.0f, 5.0f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
            .position = Float2(-22.0f, 11.0f),
            .destination = Float2(-22.0f, 22.0f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(-10.0f, 22.0f),
            .destination = Float2(10.0f, -8.0f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
            .position = Float2(14.0f, -21.0f),
            .destination = Float2(20.0f, 8.0f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(19.0f, 19.0f),
            .destination = Float2(34.0f, 12.0f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
            .position = Float2(-30.0f, 0.0f),
            .destination = Float2(30.0f, 0.0f),
            .agent_type = 0});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .position = Float2(0.0f, -25.0f),
            .destination = Float2(0.0f, 25.0f),
            .agent_type = 0});
    }

    void NavigationTestsScene::create_dense_crowd_crossing_scene()
    {
        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
            .center = Float2(-32.0f, 0.0f),
            .size = Float2(18.0f, 18.0f),
            .number_to_spawn = 100,
            .destination = Float2(32.0f, 0.0f),
            .agent_type = 0,
            .seed = 20});
        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .center = Float2(32.0f, 0.0f),
            .size = Float2(18.0f, 18.0f),
            .number_to_spawn = 100,
            .destination = Float2(-32.0f, 0.0f),
            .agent_type = 0,
            .seed = 21});
        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.0f, 0.8f, 0.0f, 1.0f),
            .center = Float2(0.0f, 32.0f),
            .size = Float2(18.0f, 18.0f),
            .number_to_spawn = 100,
            .destination = Float2(0.0f, -32.0f),
            .agent_type = 0,
            .seed = 22});
        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(1.0f, 0.8f, 0.0f, 1.0f),
            .center = Float2(0.0f, -32.0f),
            .size = Float2(18.0f, 18.0f),
            .number_to_spawn = 100,
            .destination = Float2(0.0f, 32.0f),
            .agent_type = 0,
            .seed = 23});
    }

    bool NavigationTestsScene::does_rect_overlap_with_margin(
        const Float2 &center_a,
        float half_w_a,
        float half_h_a,
        const Float2 &center_b,
        float half_w_b,
        float half_h_b,
        float margin)
    {
        float dx = MathUtils::abs(center_a.x - center_b.x);
        float dy = MathUtils::abs(center_a.y - center_b.y);
        return dx < (half_w_a + half_w_b + margin) && dy < (half_h_a + half_h_b + margin);
    }

    void NavigationTestsScene::create_large_scale_battlefield_scene(
        float world_half_extent,
        int zone_grid_cols,
        int zone_grid_rows,
        int agents_per_army,
        int scattered_obstacle_count,
        uint64_t obstacle_seed)
    {
        has_manual_world_bounds = true;
        manual_world_bounds = Aabb{
            .minX = -world_half_extent,
            .maxX = world_half_extent,
            .minY = -world_half_extent,
            .maxY = world_half_extent};

        vector<Float2> army_keepout_centers;
        vector<float> army_keepout_half_w;
        vector<float> army_keepout_half_h;

        vector<Float2> wall_keepout_centers;
        vector<float> wall_keepout_half_w;
        vector<float> wall_keepout_half_h;

        float usable_span = world_half_extent * 1.6f;
        float step_x = usable_span / static_cast<float>(zone_grid_cols);
        float step_y = usable_span / static_cast<float>(zone_grid_rows);
        float origin_x = -world_half_extent * 0.8f;
        float origin_y = -world_half_extent * 0.8f;

        int zone_index = 0;
        for (int row = 0; row < zone_grid_rows; row++)
        {
            for (int col = 0; col < zone_grid_cols; col++)
            {
                float cx = origin_x + (static_cast<float>(col) + 0.5f) * step_x;
                float cy = origin_y + (static_cast<float>(row) + 0.5f) * step_y;
                bool horizontal = ((col + row) % 2) == 0;

                Float2 army_a_center = horizontal ? Float2(cx - 50.0f, cy) : Float2(cx, cy - 50.0f);
                Float2 army_b_center = horizontal ? Float2(cx + 50.0f, cy) : Float2(cx, cy + 50.0f);
                Float2 army_a_dest = horizontal ? Float2(cx + 115.0f, cy) : Float2(cx, cy + 115.0f);
                Float2 army_b_dest = horizontal ? Float2(cx - 115.0f, cy) : Float2(cx, cy - 115.0f);

                Rgba army_a_color = horizontal ? Rgba(1.0f, 0.0f, 0.0f, 1.0f) : Rgba(0.0f, 0.8f, 0.0f, 1.0f);
                Rgba army_b_color = horizontal ? Rgba(0.0f, 0.0f, 1.0f, 1.0f) : Rgba(1.0f, 0.8f, 0.0f, 1.0f);

                manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
                    .color = army_a_color,
                    .center = army_a_center,
                    .size = Float2(70.0f, 70.0f),
                    .number_to_spawn = agents_per_army,
                    .destination = army_a_dest,
                    .agent_type = 0,
                    .seed = 1000 + zone_index * 2});

                manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
                    .color = army_b_color,
                    .center = army_b_center,
                    .size = Float2(70.0f, 70.0f),
                    .number_to_spawn = agents_per_army,
                    .destination = army_b_dest,
                    .agent_type = 0,
                    .seed = 1000 + zone_index * 2 + 1});

                army_keepout_centers.push_back(army_a_center);
                army_keepout_half_w.push_back(35.0f);
                army_keepout_half_h.push_back(35.0f);

                army_keepout_centers.push_back(army_b_center);
                army_keepout_half_w.push_back(35.0f);
                army_keepout_half_h.push_back(35.0f);

                army_keepout_centers.push_back(army_a_dest);
                army_keepout_half_w.push_back(10.0f);
                army_keepout_half_h.push_back(10.0f);

                army_keepout_centers.push_back(army_b_dest);
                army_keepout_half_w.push_back(10.0f);
                army_keepout_half_h.push_back(10.0f);

                Float3 center_bastion_size = horizontal ? Float3(10.0f, 4.0f, 26.0f) : Float3(26.0f, 4.0f, 10.0f);
                Float3 wing_size = horizontal ? Float3(10.0f, 4.0f, 28.0f) : Float3(28.0f, 4.0f, 10.0f);

                Float2 wing_pos_offset = horizontal ? Float2(0.0f, 44.0f) : Float2(44.0f, 0.0f);
                Float2 center_bastion_pos = Float2(cx, cy);
                Float2 wing_a_pos = center_bastion_pos - wing_pos_offset;
                Float2 wing_b_pos = center_bastion_pos + wing_pos_offset;

                manual_obstacle_spawners.push_back(ManualObstacleSpawner{
                    .center = center_bastion_pos,
                    .size = center_bastion_size,
                    .is_visible = true,
                    .is_walkable = false});
                manual_obstacle_spawners.push_back(ManualObstacleSpawner{
                    .center = wing_a_pos,
                    .size = wing_size,
                    .is_visible = true,
                    .is_walkable = false});
                manual_obstacle_spawners.push_back(ManualObstacleSpawner{
                    .center = wing_b_pos,
                    .size = wing_size,
                    .is_visible = true,
                    .is_walkable = false});

                wall_keepout_centers.push_back(center_bastion_pos);
                wall_keepout_half_w.push_back(center_bastion_size.x * 0.5f);
                wall_keepout_half_h.push_back(center_bastion_size.z * 0.5f);

                wall_keepout_centers.push_back(wing_a_pos);
                wall_keepout_half_w.push_back(wing_size.x * 0.5f);
                wall_keepout_half_h.push_back(wing_size.z * 0.5f);

                wall_keepout_centers.push_back(wing_b_pos);
                wall_keepout_half_w.push_back(wing_size.x * 0.5f);
                wall_keepout_half_h.push_back(wing_size.z * 0.5f);

                zone_index++;
            }
        }

        Random obstacle_random;
        obstacle_random.set_seed(obstacle_seed);

        float scatter_bound = world_half_extent * 0.90f;
        int max_attempts = scattered_obstacle_count * 4;
        int placed = 0;
        int army_keepouts_count = army_keepout_centers.size();
        int wall_keepouts_count = wall_keepout_centers.size();

        for (int attempt = 0; attempt < max_attempts; attempt++)
        {
            if (placed < scattered_obstacle_count)
            {
                float ox = obstacle_random.next_float(-scatter_bound, scatter_bound);
                float oy = obstacle_random.next_float(-scatter_bound, scatter_bound);
                float ow = obstacle_random.next_float(10.0f, 30.0f);
                float oh = obstacle_random.next_float(10.0f, 30.0f);
                Float2 cand_center = Float2(ox, oy);
                float cand_half_w = ow * 0.5f;
                float cand_half_h = oh * 0.5f;

                bool blocked = false;
                for (int k = 0; k < army_keepouts_count; k++)
                {
                    if (!blocked && does_rect_overlap_with_margin(
                                        cand_center,
                                        cand_half_w,
                                        cand_half_h,
                                        army_keepout_centers[k],
                                        army_keepout_half_w[k],
                                        army_keepout_half_h[k],
                                        6.0f))
                    {
                        blocked = true;
                    }
                }

                for (int k = 0; k < wall_keepouts_count; k++)
                {
                    if (!blocked && does_rect_overlap_with_margin(
                                        cand_center,
                                        cand_half_w,
                                        cand_half_h,
                                        wall_keepout_centers[k],
                                        wall_keepout_half_w[k],
                                        wall_keepout_half_h[k],
                                        4.0f))
                    {
                        blocked = true;
                    }
                }

                if (!blocked)
                {
                    manual_obstacle_spawners.push_back(ManualObstacleSpawner{
                        .center = cand_center,
                        .size = Float3(ow, 4.0f, oh),
                        .is_visible = true,
                        .is_walkable = false});
                    placed++;
                }
            }
        }
    }

    void NavigationTestsScene::create_large_scale_10k_scene()
    {
        create_large_scale_battlefield_scene(500.0f, 2, 2, 1250, 120, 7001ULL);
    }

    void NavigationTestsScene::create_large_scale_20k_scene()
    {
        create_large_scale_battlefield_scene(1000.0f, 4, 2, 1250, 240, 9001ULL);
    }

    void NavigationTestsScene::create_large_scale_dynamic_obstacles_scene()
    {
        create_large_scale_battlefield_scene(500.0f, 2, 2, 125, 240, 8001ULL);

        random_dynamic_obstacle_spawners.push_back(RandomDynamicObstaclesSpawner{
            .min = Float2(-420.0f, -420.0f),
            .max = Float2(420.0f, 420.0f),
            .min_size = Float2(8.0f, 8.0f),
            .max_size = Float2(20.0f, 20.0f),
            .seed = 0,
            .randomize_rotation = false,
            .creation_time_interval = 0.15f,
            .remaining_time_min = 1.5f,
            .remaining_time_max = 3.5f,
            .creation_time_passed = 0.0f});
    }

    void NavigationTestsScene::create_streaming_terrain_scene()
    {
        streaming_enabled = true;
        streaming_tile_size = 200.0f;
        streaming_tile_cols = 5;
        streaming_tile_rows = 5;
        streaming_initial_center = Float2(0.0f, 0.0f);
        streaming_pan_velocity = Float2(60.0f, 35.0f);
        streaming_obstacle_seed = 99001ULL;
        streaming_obstacles_per_tile = 16;
        streaming_obstacle_min_size = 12.0f;
        streaming_obstacle_max_size = 36.0f;
        streaming_spawn_keepout_center = Float2(150.0f, 60.0f);
        streaming_spawn_keepout_half_size = Float2(50.0f, 50.0f);
        streaming_target_keepout_center = Float2(460.0f, 260.0f);
        streaming_target_keepout_half_size = Float2(40.0f, 40.0f);

        manual_agent_rectangular_spawners.push_back(
            ManualAgentRectangularSpawner{
                .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
                .center = streaming_spawn_keepout_center,
                .size = Float2(60.0f, 60.0f),
                .number_to_spawn = 200,
                .destination = streaming_target_keepout_center,
                .agent_type = 0,
                .seed = 42});
    }

    void NavigationTestsScene::create_multi_pass_battlefield_scene()
    {
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.0f, 42.0f),
            .size = Float3(8.0f, 4.0f, 16.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.0f, 11.0f),
            .size = Float3(8.0f, 4.0f, 12.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.0f, -11.0f),
            .size = Float3(8.0f, 4.0f, 12.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.0f, -42.0f),
            .size = Float3(8.0f, 4.0f, 16.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(-18.0f, 16.0f),
            .size = Float3(6.0f, 4.0f, 6.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(18.0f, -16.0f),
            .size = Float3(6.0f, 4.0f, 6.0f),
            .is_visible = true,
            .is_walkable = false});

        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.95f, 0.20f, 0.15f, 1.0f),
            .center = Float2(-32.0f, 0.0f),
            .size = Float2(18.0f, 36.0f),
            .number_to_spawn = 220,
            .destination = Float2(34.0f, 0.0f),
            .agent_type = 0,
            .seed = 301});

        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.15f, 0.35f, 0.98f, 1.0f),
            .center = Float2(32.0f, 0.0f),
            .size = Float2(18.0f, 36.0f),
            .number_to_spawn = 220,
            .destination = Float2(-34.0f, 0.0f),
            .agent_type = 0,
            .seed = 302});
    }

    void NavigationTestsScene::create_dynamic_town_and_gates_scene()
    {
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.0f, 38.0f),
            .size = Float3(6.0f, 4.0f, 24.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.0f, 0.0f),
            .size = Float3(6.0f, 4.0f, 22.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.0f, -38.0f),
            .size = Float3(6.0f, 4.0f, 24.0f),
            .is_visible = true,
            .is_walkable = false});

        dynamic_gate_spawners.push_back(DynamicGateSpawner{
            .center = Float2(0.0f, 18.5f),
            .size = Float3(6.0f, 3.5f, 11.0f),
            .toggle_interval = 4.0f,
            .phase_offset = 0.0f,
            .starts_open = true});
        dynamic_gate_spawners.push_back(DynamicGateSpawner{
            .center = Float2(0.0f, -18.5f),
            .size = Float3(6.0f, 3.5f, 11.0f),
            .toggle_interval = 4.0f,
            .phase_offset = 2.0f,
            .starts_open = false});

        random_dynamic_obstacle_spawners.push_back(RandomDynamicObstaclesSpawner{
            .min = Float2(-36.0f, -28.0f),
            .max = Float2(-10.0f, 28.0f),
            .min_size = Float2(6.0f, 6.0f),
            .max_size = Float2(10.0f, 10.0f),
            .seed = 0,
            .randomize_rotation = false,
            .creation_time_interval = 2.5f,
            .remaining_time_min = 4.0f,
            .remaining_time_max = 6.0f,
            .creation_time_passed = 1.2f});
        random_dynamic_obstacle_spawners.push_back(RandomDynamicObstaclesSpawner{
            .min = Float2(10.0f, -28.0f),
            .max = Float2(36.0f, 28.0f),
            .min_size = Float2(6.0f, 6.0f),
            .max_size = Float2(10.0f, 10.0f),
            .seed = 0,
            .randomize_rotation = false,
            .creation_time_interval = 2.5f,
            .remaining_time_min = 4.0f,
            .remaining_time_max = 6.0f,
            .creation_time_passed = 0.0f});

        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.95f, 0.20f, 0.15f, 1.0f),
            .center = Float2(-34.0f, 0.0f),
            .size = Float2(14.0f, 34.0f),
            .number_to_spawn = 90,
            .destination = Float2(34.0f, 0.0f),
            .agent_type = 0,
            .seed = 401});
        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.15f, 0.35f, 0.98f, 1.0f),
            .center = Float2(34.0f, 0.0f),
            .size = Float2(14.0f, 34.0f),
            .number_to_spawn = 90,
            .destination = Float2(-34.0f, 0.0f),
            .agent_type = 0,
            .seed = 402});
        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.18f, 0.82f, 0.32f, 1.0f),
            .center = Float2(-22.0f, 0.0f),
            .size = Float2(16.0f, 26.0f),
            .number_to_spawn = 30,
            .destination = Float2(-22.0f, 0.0f),
            .agent_type = 0,
            .seed = 403});
        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.96f, 0.82f, 0.15f, 1.0f),
            .center = Float2(22.0f, 0.0f),
            .size = Float2(16.0f, 26.0f),
            .number_to_spawn = 30,
            .destination = Float2(22.0f, 0.0f),
            .agent_type = 0,
            .seed = 404});
    }

    void NavigationTestsScene::create_mixed_radius_rally_scene()
    {
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.0f, 29.0f),
            .size = Float3(12.0f, 4.0f, 44.0f),
            .is_visible = true,
            .is_walkable = false});
        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
            .center = Float2(0.0f, -29.0f),
            .size = Float3(12.0f, 4.0f, 44.0f),
            .is_visible = true,
            .is_walkable = false});

        Rgba pillar_color = Rgba(0.35f, 0.35f, 0.38f, 1.0f);
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = pillar_color,
            .position = Float2(20.0f, 10.0f),
            .destination = Float2(20.0f, 10.0f),
            .agent_type = 3});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = pillar_color,
            .position = Float2(20.0f, -10.0f),
            .destination = Float2(20.0f, -10.0f),
            .agent_type = 3});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = pillar_color,
            .position = Float2(-20.0f, 10.0f),
            .destination = Float2(-20.0f, 10.0f),
            .agent_type = 3});
        manual_agent_spawners.push_back(ManualAgentSpawner{
            .color = pillar_color,
            .position = Float2(-20.0f, -10.0f),
            .destination = Float2(-20.0f, -10.0f),
            .agent_type = 3});

        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.15f, 0.45f, 1.0f, 1.0f),
            .center = Float2(-34.0f, 14.0f),
            .size = Float2(16.0f, 16.0f),
            .number_to_spawn = 80,
            .destination = Float2(30.0f, 0.0f),
            .agent_type = 0,
            .seed = 501});
        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.15f, 0.45f, 1.0f, 1.0f),
            .center = Float2(34.0f, -18.0f),
            .size = Float2(14.0f, 14.0f),
            .number_to_spawn = 40,
            .destination = Float2(-30.0f, 0.0f),
            .agent_type = 0,
            .seed = 502});

        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.15f, 0.80f, 0.35f, 1.0f),
            .center = Float2(-34.0f, -14.0f),
            .size = Float2(16.0f, 16.0f),
            .number_to_spawn = 50,
            .destination = Float2(30.0f, 0.0f),
            .agent_type = 2,
            .seed = 503});
        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.15f, 0.80f, 0.35f, 1.0f),
            .center = Float2(34.0f, 18.0f),
            .size = Float2(14.0f, 14.0f),
            .number_to_spawn = 30,
            .destination = Float2(-30.0f, 0.0f),
            .agent_type = 2,
            .seed = 504});

        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.95f, 0.30f, 0.15f, 1.0f),
            .center = Float2(-22.0f, 0.0f),
            .size = Float2(12.0f, 16.0f),
            .number_to_spawn = 35,
            .destination = Float2(30.0f, 0.0f),
            .agent_type = 1,
            .seed = 505});
        manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
            .color = Rgba(0.95f, 0.30f, 0.15f, 1.0f),
            .center = Float2(22.0f, 0.0f),
            .size = Float2(12.0f, 16.0f),
            .number_to_spawn = 25,
            .destination = Float2(-30.0f, 0.0f),
            .agent_type = 1,
            .seed = 506});
    }

    void NavigationTestsScene::create_interactive_large_scale_battlefield_scene()
    {
        float world_half_extent = 100.0f;
        int zone_grid_cols = 2;
        int zone_grid_rows = 2;
        int agents_per_army = 250;
        int scattered_obstacle_count = 30;
        uint64_t obstacle_seed = 7701ULL;

        has_manual_world_bounds = true;
        manual_world_bounds = Aabb{
            .minX = -world_half_extent,
            .maxX = world_half_extent,
            .minY = -world_half_extent,
            .maxY = world_half_extent};

        vector<Float2> army_keepout_centers;
        vector<float> army_keepout_half_w;
        vector<float> army_keepout_half_h;

        vector<Float2> wall_keepout_centers;
        vector<float> wall_keepout_half_w;
        vector<float> wall_keepout_half_h;

        float usable_span = 180.0f;
        float step_x = usable_span / static_cast<float>(zone_grid_cols);
        float step_y = usable_span / static_cast<float>(zone_grid_rows);
        float origin_x = -0.5f * usable_span;
        float origin_y = -0.5f * usable_span;

        int zone_index = 0;
        for (int row = 0; row < zone_grid_rows; row++)
        {
            for (int col = 0; col < zone_grid_cols; col++)
            {
                float cx = origin_x + (static_cast<float>(col) + 0.5f) * step_x;
                float cy = origin_y + (static_cast<float>(row) + 0.5f) * step_y;
                bool horizontal = ((col + row) % 2) == 0;

                Float2 army_a_center = horizontal ? Float2(cx - 24.0f, cy) : Float2(cx, cy - 24.0f);
                Float2 army_b_center = horizontal ? Float2(cx + 24.0f, cy) : Float2(cx, cy + 24.0f);
                Float2 army_a_dest = horizontal ? Float2(cx + 40.0f, cy) : Float2(cx, cy + 40.0f);
                Float2 army_b_dest = horizontal ? Float2(cx - 40.0f, cy) : Float2(cx, cy - 40.0f);
                Float2 spawn_size = horizontal ? Float2(28.0f, 36.0f) : Float2(36.0f, 28.0f);

                Rgba army_a_color = horizontal ? Rgba(1.0f, 0.0f, 0.0f, 1.0f) : Rgba(0.0f, 0.8f, 0.0f, 1.0f);
                Rgba army_b_color = horizontal ? Rgba(0.0f, 0.0f, 1.0f, 1.0f) : Rgba(1.0f, 0.8f, 0.0f, 1.0f);

                manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
                    .color = army_a_color,
                    .center = army_a_center,
                    .size = spawn_size,
                    .number_to_spawn = agents_per_army,
                    .destination = army_a_dest,
                    .agent_type = 1,
                    .seed = 1000 + zone_index * 2});

                manual_agent_rectangular_spawners.push_back(ManualAgentRectangularSpawner{
                    .color = army_b_color,
                    .center = army_b_center,
                    .size = spawn_size,
                    .number_to_spawn = agents_per_army,
                    .destination = army_b_dest,
                    .agent_type = 1,
                    .seed = 1000 + zone_index * 2 + 1});

                army_keepout_centers.push_back(army_a_center);
                army_keepout_half_w.push_back(spawn_size.x * 0.5f);
                army_keepout_half_h.push_back(spawn_size.y * 0.5f);

                army_keepout_centers.push_back(army_b_center);
                army_keepout_half_w.push_back(spawn_size.x * 0.5f);
                army_keepout_half_h.push_back(spawn_size.y * 0.5f);

                army_keepout_centers.push_back(army_a_dest);
                army_keepout_half_w.push_back(6.0f);
                army_keepout_half_h.push_back(6.0f);

                army_keepout_centers.push_back(army_b_dest);
                army_keepout_half_w.push_back(6.0f);
                army_keepout_half_h.push_back(6.0f);

                Float3 center_bastion_size = horizontal ? Float3(5.0f, 4.0f, 12.0f) : Float3(12.0f, 4.0f, 5.0f);
                Float3 wing_size = horizontal ? Float3(5.0f, 4.0f, 12.0f) : Float3(12.0f, 4.0f, 5.0f);

                Float2 wing_pos_offset = horizontal ? Float2(0.0f, 21.0f) : Float2(21.0f, 0.0f);
                Float2 center_bastion_pos = Float2(cx, cy);
                Float2 wing_a_pos = center_bastion_pos - wing_pos_offset;
                Float2 wing_b_pos = center_bastion_pos + wing_pos_offset;

                manual_obstacle_spawners.push_back(ManualObstacleSpawner{
                    .center = center_bastion_pos,
                    .size = center_bastion_size,
                    .is_visible = true,
                    .is_walkable = false});
                manual_obstacle_spawners.push_back(ManualObstacleSpawner{
                    .center = wing_a_pos,
                    .size = wing_size,
                    .is_visible = true,
                    .is_walkable = false});
                manual_obstacle_spawners.push_back(ManualObstacleSpawner{
                    .center = wing_b_pos,
                    .size = wing_size,
                    .is_visible = true,
                    .is_walkable = false});

                wall_keepout_centers.push_back(center_bastion_pos);
                wall_keepout_half_w.push_back(center_bastion_size.x * 0.5f);
                wall_keepout_half_h.push_back(center_bastion_size.z * 0.5f);

                wall_keepout_centers.push_back(wing_a_pos);
                wall_keepout_half_w.push_back(wing_size.x * 0.5f);
                wall_keepout_half_h.push_back(wing_size.z * 0.5f);

                wall_keepout_centers.push_back(wing_b_pos);
                wall_keepout_half_w.push_back(wing_size.x * 0.5f);
                wall_keepout_half_h.push_back(wing_size.z * 0.5f);

                zone_index++;
            }
        }

        Random obstacle_random;
        obstacle_random.set_seed(obstacle_seed);

        float scatter_bound = 90.0f;
        int max_attempts = scattered_obstacle_count * 4;
        int placed = 0;
        int army_keepouts_count = army_keepout_centers.size();
        int wall_keepouts_count = wall_keepout_centers.size();

        for (int attempt = 0; attempt < max_attempts; attempt++)
        {
            if (placed < scattered_obstacle_count)
            {
                float ox = obstacle_random.next_float(-scatter_bound, scatter_bound);
                float oy = obstacle_random.next_float(-scatter_bound, scatter_bound);
                float ow = obstacle_random.next_float(6.0f, 12.0f);
                float oh = obstacle_random.next_float(6.0f, 12.0f);
                Float2 cand_center = Float2(ox, oy);
                float cand_half_w = ow * 0.5f;
                float cand_half_h = oh * 0.5f;

                bool blocked = false;
                for (int k = 0; k < army_keepouts_count; k++)
                {
                    if (!blocked && does_rect_overlap_with_margin(
                                        cand_center,
                                        cand_half_w,
                                        cand_half_h,
                                        army_keepout_centers[k],
                                        army_keepout_half_w[k],
                                        army_keepout_half_h[k],
                                        4.0f))
                    {
                        blocked = true;
                    }
                }

                for (int k = 0; k < wall_keepouts_count; k++)
                {
                    if (!blocked && does_rect_overlap_with_margin(
                                        cand_center,
                                        cand_half_w,
                                        cand_half_h,
                                        wall_keepout_centers[k],
                                        wall_keepout_half_w[k],
                                        wall_keepout_half_h[k],
                                        3.0f))
                    {
                        blocked = true;
                    }
                }

                if (!blocked)
                {
                    manual_obstacle_spawners.push_back(ManualObstacleSpawner{
                        .center = cand_center,
                        .size = Float3(ow, 4.0f, oh),
                        .is_visible = true,
                        .is_walkable = false});
                    placed++;
                }
            }
        }
    }

    void NavigationTestsScene::create_maze_scene()
    {
        maze_enabled = true;
        maze_seed = 424242ULL;
        maze_cols = 11;
        maze_rows = 11;
        maze_cell_pitch = 14.0f;
        maze_wall_thickness = 2.0f;

        float maze_half_w = 0.5f * (float)maze_cols * maze_cell_pitch;
        float maze_half_h = 0.5f * (float)maze_rows * maze_cell_pitch;
        maze_bounds = Aabb{
            .minX = -maze_half_w,
            .maxX = maze_half_w,
            .minY = -maze_half_h,
            .maxY = maze_half_h};

        has_manual_world_bounds = true;
        manual_world_bounds = Aabb{
            .minX = -115.0f,
            .maxX = 115.0f,
            .minY = -115.0f,
            .maxY = 115.0f};

        maze_left_escape_bounds = Aabb{
            .minX = -109.0f,
            .maxX = -85.0f,
            .minY = -70.0f,
            .maxY = 70.0f};
        maze_right_escape_bounds = Aabb{
            .minX = 85.0f,
            .maxX = 109.0f,
            .minY = -70.0f,
            .maxY = 70.0f};

        maze_wait_min_seconds = 2.5f;
        maze_wait_max_seconds = 5.0f;
        maze_respawn_delay_min_seconds = 0.4f;
        maze_respawn_delay_max_seconds = 1.2f;

        int cols = maze_cols;
        int rows = maze_rows;
        int vertical_count = (cols + 1) * rows;
        int horizontal_count = cols * (rows + 1);
        int cell_count = cols * rows;

        vector<unsigned char> vertical_walls;
        vertical_walls.resize(vertical_count);
        for (int i = 0; i < vertical_count; i++)
        {
            vertical_walls[i] = 1;
        }

        vector<unsigned char> horizontal_walls;
        horizontal_walls.resize(horizontal_count);
        for (int i = 0; i < horizontal_count; i++)
        {
            horizontal_walls[i] = 1;
        }

        vector<unsigned char> visited;
        visited.resize(cell_count);
        for (int i = 0; i < cell_count; i++)
        {
            visited[i] = 0;
        }

        // Iterative randomized DFS (recursive backtracker) starting from center cell
        Random maze_random;
        maze_random.set_seed(maze_seed);

        vector<int> stack_col;
        vector<int> stack_row;
        int start_col = cols / 2;
        int start_row = rows / 2;
        visited[start_row * cols + start_col] = 1;
        stack_col.push_back(start_col);
        stack_row.push_back(start_row);

        int dfs_steps = 0;
        int max_dfs_steps = cols * rows * 4 + 64;
        while (stack_col.size() > 0 && dfs_steps < max_dfs_steps)
        {
            dfs_steps++;
            int top_idx = (int)stack_col.size() - 1;
            int c = stack_col[top_idx];
            int r = stack_row[top_idx];

            int neighbor_col[4];
            int neighbor_row[4];
            int neighbor_dir[4];
            int neighbor_count = 0;

            if (c > 0 && visited[r * cols + (c - 1)] == 0)
            {
                neighbor_col[neighbor_count] = c - 1;
                neighbor_row[neighbor_count] = r;
                neighbor_dir[neighbor_count] = 0;
                neighbor_count++;
            }
            if (c + 1 < cols && visited[r * cols + (c + 1)] == 0)
            {
                neighbor_col[neighbor_count] = c + 1;
                neighbor_row[neighbor_count] = r;
                neighbor_dir[neighbor_count] = 1;
                neighbor_count++;
            }
            if (r > 0 && visited[(r - 1) * cols + c] == 0)
            {
                neighbor_col[neighbor_count] = c;
                neighbor_row[neighbor_count] = r - 1;
                neighbor_dir[neighbor_count] = 2;
                neighbor_count++;
            }
            if (r + 1 < rows && visited[(r + 1) * cols + c] == 0)
            {
                neighbor_col[neighbor_count] = c;
                neighbor_row[neighbor_count] = r + 1;
                neighbor_dir[neighbor_count] = 3;
                neighbor_count++;
            }

            if (neighbor_count > 0)
            {
                int pick = maze_random.next_int(0, neighbor_count - 1);
                int nc = neighbor_col[pick];
                int nr = neighbor_row[pick];
                int dir = neighbor_dir[pick];

                if (dir == 0)
                {
                    vertical_walls[r * (cols + 1) + c] = 0;
                }
                else if (dir == 1)
                {
                    vertical_walls[r * (cols + 1) + (c + 1)] = 0;
                }
                else if (dir == 2)
                {
                    horizontal_walls[r * cols + c] = 0;
                }
                else
                {
                    horizontal_walls[(r + 1) * cols + c] = 0;
                }

                visited[nr * cols + nc] = 1;
                stack_col.push_back(nc);
                stack_row.push_back(nr);
            }
            else
            {
                stack_col.pop_back();
                stack_row.pop_back();
            }
        }
        if (dfs_steps >= max_dfs_steps)
        {
            Debug::log("NavigationTestsScene::create_maze_scene DFS step limit reached");
        }

        // Carve 4 perimeter exits: two on the left side and two on the right side
        vertical_walls[2 * (cols + 1) + 0] = 0;
        vertical_walls[8 * (cols + 1) + 0] = 0;
        vertical_walls[2 * (cols + 1) + cols] = 0;
        vertical_walls[8 * (cols + 1) + cols] = 0;

        float origin_x = maze_bounds.minX;
        float origin_y = maze_bounds.minY;
        float wall_height = 4.0f;

        // Merge contiguous horizontal wall runs
        for (int r = 0; r <= rows; r++)
        {
            int c = 0;
            int h_steps = 0;
            int max_h_steps = cols * 2 + 16;
            while (c < cols && h_steps < max_h_steps)
            {
                h_steps++;
                if (horizontal_walls[r * cols + c] == 0)
                {
                    c++;
                }
                else
                {
                    int run_start = c;
                    int run_steps = 0;
                    while (c < cols && horizontal_walls[r * cols + c] != 0 && run_steps < max_h_steps)
                    {
                        c++;
                        run_steps++;
                    }
                    if (run_steps >= max_h_steps)
                    {
                        Debug::log("NavigationTestsScene::create_maze_scene horizontal wall run step limit reached");
                    }
                    int run_end = c;
                    float x0 = origin_x + (float)run_start * maze_cell_pitch - 0.5f * maze_wall_thickness;
                    float x1 = origin_x + (float)run_end * maze_cell_pitch + 0.5f * maze_wall_thickness;
                    float y = origin_y + (float)r * maze_cell_pitch;
                    manual_obstacle_spawners.push_back(ManualObstacleSpawner{
                        .center = Float2(0.5f * (x0 + x1), y),
                        .size = Float3(x1 - x0, wall_height, maze_wall_thickness),
                        .is_visible = true,
                        .is_walkable = false});
                }
            }
            if (h_steps >= max_h_steps)
            {
                Debug::log("NavigationTestsScene::create_maze_scene horizontal wall scan step limit reached");
            }
        }

        // Merge contiguous vertical wall runs, trimming ends that meet a horizontal wall to avoid Z-fighting
        for (int c = 0; c <= cols; c++)
        {
            int r = 0;
            int v_steps = 0;
            int max_v_steps = rows * 2 + 16;
            while (r < rows && v_steps < max_v_steps)
            {
                v_steps++;
                if (vertical_walls[r * (cols + 1) + c] == 0)
                {
                    r++;
                }
                else
                {
                    int run_start = r;
                    int run_steps = 0;
                    while (r < rows && vertical_walls[r * (cols + 1) + c] != 0 && run_steps < max_v_steps)
                    {
                        r++;
                        run_steps++;
                    }
                    if (run_steps >= max_v_steps)
                    {
                        Debug::log("NavigationTestsScene::create_maze_scene vertical wall run step limit reached");
                    }
                    int run_end = r;

                    bool top_has_horizontal =
                        (c > 0 && horizontal_walls[run_start * cols + (c - 1)] != 0) ||
                        (c < cols && horizontal_walls[run_start * cols + c] != 0);
                    bool bottom_has_horizontal =
                        (c > 0 && horizontal_walls[run_end * cols + (c - 1)] != 0) ||
                        (c < cols && horizontal_walls[run_end * cols + c] != 0);

                    float y0 = origin_y + (float)run_start * maze_cell_pitch +
                               (top_has_horizontal ? 0.5f * maze_wall_thickness : -0.5f * maze_wall_thickness);
                    float y1 = origin_y + (float)run_end * maze_cell_pitch -
                               (bottom_has_horizontal ? 0.5f * maze_wall_thickness : -0.5f * maze_wall_thickness);

                    if (y1 > y0 + 0.05f)
                    {
                        float x = origin_x + (float)c * maze_cell_pitch;
                        manual_obstacle_spawners.push_back(ManualObstacleSpawner{
                            .center = Float2(x, 0.5f * (y0 + y1)),
                            .size = Float3(maze_wall_thickness, wall_height, y1 - y0),
                            .is_visible = true,
                            .is_walkable = false});
                    }
                }
            }
            if (v_steps >= max_v_steps)
            {
                Debug::log("NavigationTestsScene::create_maze_scene vertical wall scan step limit reached");
            }
        }

        // 6 mixed-radius agent groups: 3 escaping left (cool tones), 3 escaping right (warm tones)
        maze_agent_groups.push_back(MazeAgentGroupDefinition{
            .color = Rgba(0.15f, 0.45f, 1.0f, 1.0f),
            .agent_type = 0,
            .escape_side = 0,
            .number_to_spawn = 30});
        maze_agent_groups.push_back(MazeAgentGroupDefinition{
            .color = Rgba(0.12f, 0.78f, 0.85f, 1.0f),
            .agent_type = 2,
            .escape_side = 0,
            .number_to_spawn = 25});
        maze_agent_groups.push_back(MazeAgentGroupDefinition{
            .color = Rgba(0.32f, 0.30f, 0.92f, 1.0f),
            .agent_type = 1,
            .escape_side = 0,
            .number_to_spawn = 25});

        maze_agent_groups.push_back(MazeAgentGroupDefinition{
            .color = Rgba(1.0f, 0.50f, 0.12f, 1.0f),
            .agent_type = 0,
            .escape_side = 1,
            .number_to_spawn = 30});
        maze_agent_groups.push_back(MazeAgentGroupDefinition{
            .color = Rgba(0.95f, 0.80f, 0.15f, 1.0f),
            .agent_type = 2,
            .escape_side = 1,
            .number_to_spawn = 25});
        maze_agent_groups.push_back(MazeAgentGroupDefinition{
            .color = Rgba(0.92f, 0.22f, 0.18f, 1.0f),
            .agent_type = 1,
            .escape_side = 1,
            .number_to_spawn = 25});
    }

    void NavigationTestsScene::reset()
    {
        manual_obstacle_spawners.clear();
        dynamic_gate_spawners.clear();
        chained_obstacle_spawners.clear();
        random_dynamic_obstacle_spawners.clear();
        random_obstacle_spawners.clear();
        manual_agent_spawners.clear();
        manual_agent_rectangular_spawners.clear();
        manual_agent_circular_spawners.clear();
        random_dynamic_agent_spawners.clear();
        random_dynamic_obstacles.clear();
        random_dynamic_agents.clear();
        manual_obstacles.clear();
        has_manual_world_bounds = false;
        starts_paused = false;
        default_show_paths = false;
        default_show_obstacles = true;
        has_manual_target = false;
        manual_target_position = Float2(0.0f, 0.0f);
        streaming_enabled = false;
        streaming_tile_size = 200.0f;
        streaming_tile_cols = 5;
        streaming_tile_rows = 5;
        streaming_pan_velocity = Float2(0.0f, 0.0f);
        streaming_initial_center = Float2(0.0f, 0.0f);
        streaming_obstacle_seed = 99001ULL;
        streaming_obstacles_per_tile = 16;
        streaming_obstacle_min_size = 12.0f;
        streaming_obstacle_max_size = 36.0f;
        streaming_spawn_keepout_center = Float2(0.0f, 0.0f);
        streaming_spawn_keepout_half_size = Float2(0.0f, 0.0f);
        streaming_target_keepout_center = Float2(0.0f, 0.0f);
        streaming_target_keepout_half_size = Float2(0.0f, 0.0f);
        maze_enabled = false;
        maze_seed = 424242ULL;
        maze_cols = 11;
        maze_rows = 11;
        maze_cell_pitch = 14.0f;
        maze_wall_thickness = 2.0f;
        maze_bounds = Aabb{.minX = 0.0f, .maxX = 0.0f, .minY = 0.0f, .maxY = 0.0f};
        maze_left_escape_bounds = Aabb{.minX = 0.0f, .maxX = 0.0f, .minY = 0.0f, .maxY = 0.0f};
        maze_right_escape_bounds = Aabb{.minX = 0.0f, .maxX = 0.0f, .minY = 0.0f, .maxY = 0.0f};
        maze_wait_min_seconds = 2.5f;
        maze_wait_max_seconds = 5.0f;
        maze_respawn_delay_min_seconds = 0.4f;
        maze_respawn_delay_max_seconds = 1.2f;
        maze_agent_groups.clear();
    }
}
