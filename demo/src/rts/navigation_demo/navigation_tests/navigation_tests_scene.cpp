#include "navigation_tests_scene.hpp"
#include "navigation_tests_scene_indices.hpp"
#include "rts/navigation_demo/maze/maze_generator.hpp"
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
        dynamic_agent_spawners.clear();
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

        int dynamic_agent_spawners_count = dynamic_agent_spawners.size();
        for (int i = 0; i < dynamic_agent_spawners_count; i++)
        {
            dynamic_agent_spawners[i].spawn_bounds.minX *= linear_scale;
            dynamic_agent_spawners[i].spawn_bounds.maxX *= linear_scale;
            dynamic_agent_spawners[i].spawn_bounds.minY *= linear_scale;
            dynamic_agent_spawners[i].spawn_bounds.maxY *= linear_scale;
            dynamic_agent_spawners[i].spawn_cell_wall_half_thickness *= linear_scale;
            dynamic_agent_spawners[i].destination_bounds.minX *= linear_scale;
            dynamic_agent_spawners[i].destination_bounds.maxX *= linear_scale;
            dynamic_agent_spawners[i].destination_bounds.minY *= linear_scale;
            dynamic_agent_spawners[i].destination_bounds.maxY *= linear_scale;
            dynamic_agent_spawners[i].removal_zone_bounds.minX *= linear_scale;
            dynamic_agent_spawners[i].removal_zone_bounds.maxX *= linear_scale;
            dynamic_agent_spawners[i].removal_zone_bounds.minY *= linear_scale;
            dynamic_agent_spawners[i].removal_zone_bounds.maxY *= linear_scale;
            dynamic_agent_spawners[i].removal_arrival_distance *= linear_scale;
            dynamic_agent_spawners[i].number_to_spawn = MathUtils::max(
                1,
                MathUtils::round_to_int((float)dynamic_agent_spawners[i].number_to_spawn * area_scale));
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

        dynamic_agent_spawners.push_back(DynamicAgentSpawnerDefinition{
            .color = Rgba(1.0f, 0.0f, 0.0f, 1.0f),
            .agent_type = 0,
            .speed = 5.0f,
            .number_to_spawn = 400,
            .seed = 0,
            .spawn_bounds = Aabb{.minX = -35.0f, .maxX = -5.0f, .minY = -15.0f, .maxY = 15.0f},
            .use_spawn_grid_cells = false,
            .spawn_grid_cols = 0,
            .spawn_grid_rows = 0,
            .spawn_cell_wall_half_thickness = 0.0f,
            .require_walkable_spawn = false,
            .destination_bounds = Aabb{.minX = 35.0f, .maxX = 35.0f, .minY = 0.0f, .maxY = 0.0f},
            .use_removal_zone = false,
            .removal_zone_bounds = Aabb{.minX = 0.0f, .maxX = 0.0f, .minY = 0.0f, .maxY = 0.0f},
            .removal_arrival_distance = 0.0f,
            .remove_probability = 0.001f,
            .wait_min_seconds = 0.0f,
            .wait_max_seconds = 0.0f,
            .respawn_delay_min_seconds = 0.0f,
            .respawn_delay_max_seconds = 0.0f});

        dynamic_agent_spawners.push_back(DynamicAgentSpawnerDefinition{
            .color = Rgba(0.0f, 0.0f, 1.0f, 1.0f),
            .agent_type = 1,
            .speed = 5.0f,
            .number_to_spawn = 400,
            .seed = 1,
            .spawn_bounds = Aabb{.minX = 5.0f, .maxX = 35.0f, .minY = -15.0f, .maxY = 15.0f},
            .use_spawn_grid_cells = false,
            .spawn_grid_cols = 0,
            .spawn_grid_rows = 0,
            .spawn_cell_wall_half_thickness = 0.0f,
            .require_walkable_spawn = false,
            .destination_bounds = Aabb{.minX = -34.0f, .maxX = -34.0f, .minY = 0.0f, .maxY = 0.0f},
            .use_removal_zone = false,
            .removal_zone_bounds = Aabb{.minX = 0.0f, .maxX = 0.0f, .minY = 0.0f, .maxY = 0.0f},
            .removal_arrival_distance = 0.0f,
            .remove_probability = 0.001f,
            .wait_min_seconds = 0.0f,
            .wait_max_seconds = 0.0f,
            .respawn_delay_min_seconds = 0.0f,
            .respawn_delay_max_seconds = 0.0f});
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
        uint64_t maze_seed = 424242ULL;
        int maze_cols = 11;
        int maze_rows = 11;
        float maze_cell_pitch = 14.0f;
        float maze_wall_thickness = 2.0f;

        float maze_half_w = 0.5f * (float)maze_cols * maze_cell_pitch;
        float maze_half_h = 0.5f * (float)maze_rows * maze_cell_pitch;
        Aabb maze_bounds = Aabb{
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

        Aabb left_escape_bounds = Aabb{
            .minX = -109.0f,
            .maxX = -85.0f,
            .minY = -70.0f,
            .maxY = 70.0f};
        Aabb right_escape_bounds = Aabb{
            .minX = 85.0f,
            .maxX = 109.0f,
            .minY = -70.0f,
            .maxY = 70.0f};

        Aabb left_removal_zone = Aabb{
            .minX = -125.0f,
            .maxX = -maze_half_w,
            .minY = -125.0f,
            .maxY = 125.0f};
        Aabb right_removal_zone = Aabb{
            .minX = maze_half_w,
            .maxX = 125.0f,
            .minY = -125.0f,
            .maxY = 125.0f};

        float wait_min_seconds = 2.5f;
        float wait_max_seconds = 5.0f;
        float respawn_delay_min_seconds = 0.4f;
        float respawn_delay_max_seconds = 1.2f;

        MazeGrid maze_grid;
        MazeGenerator::generate_randomized_dfs(
            maze_cols,
            maze_rows,
            maze_seed,
            maze_cols / 2,
            maze_rows / 2,
            maze_grid);

        // Carve 4 perimeter exits: two on the left side and two on the right side
        MazeGenerator::open_perimeter_exit(maze_grid, MazeGenerator::SIDE_LEFT, 2);
        MazeGenerator::open_perimeter_exit(maze_grid, MazeGenerator::SIDE_LEFT, 8);
        MazeGenerator::open_perimeter_exit(maze_grid, MazeGenerator::SIDE_RIGHT, 2);
        MazeGenerator::open_perimeter_exit(maze_grid, MazeGenerator::SIDE_RIGHT, 8);

        Float2 origin = Float2(maze_bounds.minX, maze_bounds.minY);
        vector<MazeWallRectangle> wall_rectangles;
        MazeGenerator::build_merged_wall_rectangles(
            maze_grid,
            origin,
            maze_cell_pitch,
            maze_wall_thickness,
            wall_rectangles);

        float wall_height = 4.0f;
        int wall_count = wall_rectangles.size();
        for (int i = 0; i < wall_count; i++)
        {
            manual_obstacle_spawners.push_back(ManualObstacleSpawner{
                .center = wall_rectangles[i].center,
                .size = Float3(wall_rectangles[i].size.x, wall_height, wall_rectangles[i].size.y),
                .is_visible = true,
                .is_walkable = false});
        }

        float wall_half_thickness = 0.5f * maze_wall_thickness;

        // 6 mixed-radius agent groups: 3 escaping left (cool tones), 3 escaping right (warm tones)
        dynamic_agent_spawners.push_back(DynamicAgentSpawnerDefinition{
            .color = Rgba(0.15f, 0.45f, 1.0f, 1.0f),
            .agent_type = 0,
            .speed = 5.0f,
            .number_to_spawn = 30,
            .seed = maze_seed + 1001ULL,
            .spawn_bounds = maze_bounds,
            .use_spawn_grid_cells = true,
            .spawn_grid_cols = maze_cols,
            .spawn_grid_rows = maze_rows,
            .spawn_cell_wall_half_thickness = wall_half_thickness,
            .require_walkable_spawn = true,
            .destination_bounds = left_escape_bounds,
            .use_removal_zone = true,
            .removal_zone_bounds = left_removal_zone,
            .removal_arrival_distance = 4.0f,
            .remove_probability = 0.0f,
            .wait_min_seconds = wait_min_seconds,
            .wait_max_seconds = wait_max_seconds,
            .respawn_delay_min_seconds = respawn_delay_min_seconds,
            .respawn_delay_max_seconds = respawn_delay_max_seconds});
        dynamic_agent_spawners.push_back(DynamicAgentSpawnerDefinition{
            .color = Rgba(0.12f, 0.78f, 0.85f, 1.0f),
            .agent_type = 2,
            .speed = 5.0f,
            .number_to_spawn = 25,
            .seed = maze_seed + 1002ULL,
            .spawn_bounds = maze_bounds,
            .use_spawn_grid_cells = true,
            .spawn_grid_cols = maze_cols,
            .spawn_grid_rows = maze_rows,
            .spawn_cell_wall_half_thickness = wall_half_thickness,
            .require_walkable_spawn = true,
            .destination_bounds = left_escape_bounds,
            .use_removal_zone = true,
            .removal_zone_bounds = left_removal_zone,
            .removal_arrival_distance = 4.0f,
            .remove_probability = 0.0f,
            .wait_min_seconds = wait_min_seconds,
            .wait_max_seconds = wait_max_seconds,
            .respawn_delay_min_seconds = respawn_delay_min_seconds,
            .respawn_delay_max_seconds = respawn_delay_max_seconds});
        dynamic_agent_spawners.push_back(DynamicAgentSpawnerDefinition{
            .color = Rgba(0.32f, 0.30f, 0.92f, 1.0f),
            .agent_type = 1,
            .speed = 5.0f,
            .number_to_spawn = 25,
            .seed = maze_seed + 1003ULL,
            .spawn_bounds = maze_bounds,
            .use_spawn_grid_cells = true,
            .spawn_grid_cols = maze_cols,
            .spawn_grid_rows = maze_rows,
            .spawn_cell_wall_half_thickness = wall_half_thickness,
            .require_walkable_spawn = true,
            .destination_bounds = left_escape_bounds,
            .use_removal_zone = true,
            .removal_zone_bounds = left_removal_zone,
            .removal_arrival_distance = 4.0f,
            .remove_probability = 0.0f,
            .wait_min_seconds = wait_min_seconds,
            .wait_max_seconds = wait_max_seconds,
            .respawn_delay_min_seconds = respawn_delay_min_seconds,
            .respawn_delay_max_seconds = respawn_delay_max_seconds});

        dynamic_agent_spawners.push_back(DynamicAgentSpawnerDefinition{
            .color = Rgba(1.0f, 0.50f, 0.12f, 1.0f),
            .agent_type = 0,
            .speed = 5.0f,
            .number_to_spawn = 30,
            .seed = maze_seed + 1004ULL,
            .spawn_bounds = maze_bounds,
            .use_spawn_grid_cells = true,
            .spawn_grid_cols = maze_cols,
            .spawn_grid_rows = maze_rows,
            .spawn_cell_wall_half_thickness = wall_half_thickness,
            .require_walkable_spawn = true,
            .destination_bounds = right_escape_bounds,
            .use_removal_zone = true,
            .removal_zone_bounds = right_removal_zone,
            .removal_arrival_distance = 4.0f,
            .remove_probability = 0.0f,
            .wait_min_seconds = wait_min_seconds,
            .wait_max_seconds = wait_max_seconds,
            .respawn_delay_min_seconds = respawn_delay_min_seconds,
            .respawn_delay_max_seconds = respawn_delay_max_seconds});
        dynamic_agent_spawners.push_back(DynamicAgentSpawnerDefinition{
            .color = Rgba(0.95f, 0.80f, 0.15f, 1.0f),
            .agent_type = 2,
            .speed = 5.0f,
            .number_to_spawn = 25,
            .seed = maze_seed + 1005ULL,
            .spawn_bounds = maze_bounds,
            .use_spawn_grid_cells = true,
            .spawn_grid_cols = maze_cols,
            .spawn_grid_rows = maze_rows,
            .spawn_cell_wall_half_thickness = wall_half_thickness,
            .require_walkable_spawn = true,
            .destination_bounds = right_escape_bounds,
            .use_removal_zone = true,
            .removal_zone_bounds = right_removal_zone,
            .removal_arrival_distance = 4.0f,
            .remove_probability = 0.0f,
            .wait_min_seconds = wait_min_seconds,
            .wait_max_seconds = wait_max_seconds,
            .respawn_delay_min_seconds = respawn_delay_min_seconds,
            .respawn_delay_max_seconds = respawn_delay_max_seconds});
        dynamic_agent_spawners.push_back(DynamicAgentSpawnerDefinition{
            .color = Rgba(0.92f, 0.22f, 0.18f, 1.0f),
            .agent_type = 1,
            .speed = 5.0f,
            .number_to_spawn = 25,
            .seed = maze_seed + 1006ULL,
            .spawn_bounds = maze_bounds,
            .use_spawn_grid_cells = true,
            .spawn_grid_cols = maze_cols,
            .spawn_grid_rows = maze_rows,
            .spawn_cell_wall_half_thickness = wall_half_thickness,
            .require_walkable_spawn = true,
            .destination_bounds = right_escape_bounds,
            .use_removal_zone = true,
            .removal_zone_bounds = right_removal_zone,
            .removal_arrival_distance = 4.0f,
            .remove_probability = 0.0f,
            .wait_min_seconds = wait_min_seconds,
            .wait_max_seconds = wait_max_seconds,
            .respawn_delay_min_seconds = respawn_delay_min_seconds,
            .respawn_delay_max_seconds = respawn_delay_max_seconds});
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
        dynamic_agent_spawners.clear();
        random_dynamic_obstacles.clear();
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
    }
}
