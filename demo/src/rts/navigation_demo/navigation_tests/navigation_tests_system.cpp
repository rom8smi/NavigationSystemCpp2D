#include "navigation_tests_system.hpp"
#include "navigation_tests_scene_indices.hpp"
#include "rts/math/vector_utils.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/spatial_particle_utils.hpp"
#include "rts/navigation/obstacle_utils.hpp"
#include "rts/navigation/obstacles_kd_tree.hpp"
#include "rts/math/angle_utils.hpp"

namespace rts
{
    void NavigationTestsSystem::start(GodotWorld &godot_world, MultimeshesSystem &multimeshes_system, int p_agent_type_offset)
    {
        run_navigation_tests = false;
        plane_mesh_instance_index = -1;
        capsule_mesh_index = godot_world.create_capsule_mesh(0.5f, 2.0f);
        box_mesh_index = godot_world.create_box_mesh(Float3(1.0f, 1.0f, 1.0f));

        agents_multimesh_index = create_standard_multimesh(godot_world, multimeshes_system, capsule_mesh_index);
        obstacles_multimesh_index = create_standard_multimesh(godot_world, multimeshes_system, box_mesh_index);

        is_nav_mesh_visible = true;
        is_obstacles_visible = true;
        current_scene_index = -1;
        number_of_agents = 0;
        agent_type_offset = p_agent_type_offset;
        scene_scale = 1.0f;
        scene_just_loaded = false;
        scene_just_rescaled = false;
        last_rescale_linear_ratio = 1.0f;
        had_agent_removals = false;
        static_obstacles_offset = 0;
        static_obstacle_meshes_offset = 0;
        streaming_camera_center = Float2(0.0f, 0.0f);
        obstacle_color = Rgba(0.53f, 0.42f, 0.235f, 1.0f);
        gate_closed_color = Rgba(0.32f, 0.28f, 0.34f, 1.0f);
        gate_open_color = Rgba(0.20f, 0.62f, 0.36f, 1.0f);
        dynamic_agent_states.clear();
        dynamic_agent_pending_respawns.clear();
        last_synced_agent_positions.clear();
        agents_multimesh_dirty = true;
    }

    int NavigationTestsSystem::create_standard_multimesh(
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system,
        int mesh_index)
    {
        int global_multimesh_index = multimeshes_system.create_multimesh(
            godot_world,
            mesh_index,
            true,
            false,
            10,
            false);

        multimeshes_system.set_lod_bias(global_multimesh_index, 0.0f);
        multimeshes_system.set_ignore_culling(global_multimesh_index, true);

        int material_index = godot_world.create_standard_material(
            Rgba(1.0f, 1.0f, 1.0f, 1.0f),
            false,
            false,
            true,
            false,
            false);
        multimeshes_system.set_material_override(godot_world, global_multimesh_index, material_index);

        return global_multimesh_index;
    }

    void NavigationTestsSystem::update(
        NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system,
        float delta)
    {
        had_agent_removals = false;
        if (!run_navigation_tests)
        {
            return;
        }

        update_dynamic_gates(navigation_system, godot_world, multimeshes_system, delta);
        update_random_dynamic_obstacles(navigation_system, godot_world, multimeshes_system, delta);
        update_dynamic_agents(navigation_system, multimeshes_system, delta);

        if (navigation_tests_scene.streaming_enabled)
        {
            streaming_camera_center += navigation_tests_scene.streaming_pan_velocity * delta;
            if (navigation_system.update_streaming_world_bounds(streaming_camera_center))
            {
                sync_streaming_tile_obstacles(navigation_system, multimeshes_system);
                create_plane_mesh(godot_world, navigation_system.worldBounds);
                refresh_navmesh(navigation_system, godot_world);
                plane_nav_mesh_drawer.set_visible(godot_world, is_nav_mesh_visible);
            }
        }
    }

    void NavigationTestsSystem::sync_agents_to_multimesh(
        NavigationSystem &navigation_system,
        MultimeshesSystem &multimeshes_system)
    {
        if (!run_navigation_tests)
        {
            return;
        }

        if (number_of_agents == 0)
        {
            last_synced_agent_positions.clear();
            agents_multimesh_dirty = false;
            return;
        }

        bool full_sync = agents_multimesh_dirty || ((int)last_synced_agent_positions.size() != number_of_agents);
        if (full_sync)
        {
            last_synced_agent_positions.resize(number_of_agents);
            for (int i = 0; i < number_of_agents; i++)
            {
                Float2 pos = navigation_system.agentPositions[i];
                last_synced_agent_positions[i] = pos;
                Float3 position = VectorUtils::float2_x0z(pos);
                multimeshes_system.multimeshes[agents_multimesh_index].update_instance_position(i, position);
            }
            multimeshes_system.set_buffer(agents_multimesh_index);
            agents_multimesh_dirty = false;
        }
        else
        {
            bool any_changed = false;
            for (int i = 0; i < number_of_agents; i++)
            {
                Float2 pos = navigation_system.agentPositions[i];
                if ((pos - last_synced_agent_positions[i]).length_squared() > 1e-10f)
                {
                    last_synced_agent_positions[i] = pos;
                    Float3 position = VectorUtils::float2_x0z(pos);
                    multimeshes_system.multimeshes[agents_multimesh_index].update_instance_position(i, position);
                    any_changed = true;
                }
            }
            if (any_changed)
            {
                multimeshes_system.set_buffer(agents_multimesh_index);
            }
        }
    }

    void NavigationTestsSystem::update_random_dynamic_obstacles(
        NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system,
        float delta)
    {
        int random_dynamic_obstacle_spawners_count = navigation_tests_scene.random_dynamic_obstacle_spawners.size();

        if (random_dynamic_obstacle_spawners_count > 0)
        {
            for (int i = 0; i < random_dynamic_obstacle_spawners_count; i++)
            {
                navigation_tests_scene.random_dynamic_obstacle_spawners[i].creation_time_passed += delta;
                float creation_time_interval = navigation_tests_scene.random_dynamic_obstacle_spawners[i].creation_time_interval;

                if (navigation_tests_scene.random_dynamic_obstacle_spawners[i].creation_time_passed >
                    creation_time_interval)
                {
                    Float2 obs_center = Float2(0.0f, 0.0f);
                    Float3 obs_size = Float3(0.0f, 0.0f, 0.0f);
                    float obs_rotation = 0.0f;
                    if (try_create_random_obstacle(
                            navigation_tests_scene.random_dynamic_obstacle_spawners[i].min,
                            navigation_tests_scene.random_dynamic_obstacle_spawners[i].max,
                            navigation_tests_scene.random_dynamic_obstacle_spawners[i].min_size,
                            navigation_tests_scene.random_dynamic_obstacle_spawners[i].max_size,
                            navigation_tests_scene.random_dynamic_obstacle_spawners[i].randomize_rotation,
                            true,
                            navigation_system,
                            godot_world,
                            multimeshes_system,
                            obs_center,
                            obs_size,
                            obs_rotation))
                    {
                        navigation_tests_scene.random_dynamic_obstacle_spawners[i].creation_time_passed = 0.0f;

                        navigation_tests_scene.random_dynamic_obstacles.push_back(RandomDynamicObstacle{
                            .remaining_time = random.next_float(
                                navigation_tests_scene.random_dynamic_obstacle_spawners[i].remaining_time_min,
                                navigation_tests_scene.random_dynamic_obstacle_spawners[i].remaining_time_max),
                            .center = obs_center,
                            .size = obs_size,
                            .rotation = obs_rotation});
                    }
                }
            }

            int i_new = 0;
            bool removals_needed = false;
            int random_dynamic_obstacles_count = navigation_tests_scene.random_dynamic_obstacles.size();

            vector<int> new_indices;
            new_indices.resize(random_dynamic_obstacles_count);

            for (int i = 0; i < random_dynamic_obstacles_count; i++)
            {
                navigation_tests_scene.random_dynamic_obstacles[i].remaining_time -= delta;

                if (navigation_tests_scene.random_dynamic_obstacles[i].remaining_time < 0.0f)
                {
                    new_indices[i] = -1;
                    removals_needed = true;
                }
                else
                {
                    new_indices[i] = i_new;
                    i_new++;
                }
            }

            if (removals_needed)
            {
                int total_mesh_count = multimeshes_system.multimeshes[obstacles_multimesh_index].get_used_instance_count();
                vector<int> mesh_mask;
                mesh_mask.resize(total_mesh_count);
                for (int k = 0; k < static_obstacle_meshes_offset; k++)
                {
                    if (k < total_mesh_count)
                    {
                        mesh_mask[k] = k;
                    }
                }
                for (int i = 0; i < random_dynamic_obstacles_count; i++)
                {
                    int mesh_slot = static_obstacle_meshes_offset + i;
                    if (mesh_slot < total_mesh_count)
                    {
                        mesh_mask[mesh_slot] = new_indices[i] == -1 ? -1 : (static_obstacle_meshes_offset + new_indices[i]);
                    }
                }
                multimeshes_system.remove_by_mask(obstacles_multimesh_index, mesh_mask, true);
                multimeshes_system.set_buffer(obstacles_multimesh_index);

                int remaining_obstacles_count = navigation_tests_scene.random_dynamic_obstacles.size();
                for (int i = 0; i < remaining_obstacles_count; i++)
                {
                    int new_index = new_indices[i];
                    if (new_index != -1)
                    {
                        navigation_tests_scene.random_dynamic_obstacles[new_index] = navigation_tests_scene.random_dynamic_obstacles[i];
                        navigation_system.obstacles[static_obstacles_offset + new_index] = navigation_system.obstacles[static_obstacles_offset + i];
                        navigation_system.unextended_obstacles[static_obstacles_offset + new_index] = navigation_system.unextended_obstacles[static_obstacles_offset + i];
                    }
                }

                navigation_tests_scene.random_dynamic_obstacles.erase(
                    navigation_tests_scene.random_dynamic_obstacles.begin() + i_new,
                    navigation_tests_scene.random_dynamic_obstacles.end());

                navigation_system.obstacles.erase(
                    navigation_system.obstacles.begin() + static_obstacles_offset + i_new,
                    navigation_system.obstacles.end());

                navigation_system.unextended_obstacles.erase(
                    navigation_system.unextended_obstacles.begin() + static_obstacles_offset + i_new,
                    navigation_system.unextended_obstacles.end());

                refresh_navmesh(navigation_system, godot_world);
            }
        }
    }

    bool NavigationTestsSystem::try_create_random_obstacle(
        Float2 &min,
        Float2 &max,
        Float2 &min_size,
        Float2 &max_size,
        bool randomize_rotation,
        bool consider_indersection,
        NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system,
        Float2 &out_center,
        Float3 &out_size,
        float &out_rotation)
    {
        float x = random.next_float(min.x, max.x);
        float y = random.next_float(min.y, max.y);

        float dx = random.next_float(min_size.x, max_size.x);
        float dy = random.next_float(min_size.y, max_size.y);

        float rotation = 0.0f;
        if (randomize_rotation)
        {
            rotation = AngleUtils::degrees_to_radians(random.next_float(-180.0f, 180.0f));
        }

        Float2 center = Float2(x, y);
        Float3 scale = Float3(dx, 1.0f, dy);

        if (try_add_obstacle(
                center,
                scale,
                0.5f,
                -rotation,
                false,
                consider_indersection,
                navigation_system))
        {
            add_visible_obstacle(
                multimeshes_system,
                center,
                rotation,
                scale);
            multimeshes_system.set_buffer(obstacles_multimesh_index);

            refresh_navmesh(navigation_system, godot_world);

            out_center = center;
            out_size = scale;
            out_rotation = rotation;
            return true;
        }

        return false;
    }

    void NavigationTestsSystem::update_dynamic_gates(
        NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system,
        float delta)
    {
        int gates_count = dynamic_gates.size();
        if (gates_count == 0)
        {
            return;
        }

        bool any_toggled = false;
        int obstacles_count = navigation_system.obstacles.size();
        int unextended_count = navigation_system.unextended_obstacles.size();

        for (int i = 0; i < gates_count; i++)
        {
            if (dynamic_gates[i].toggle_interval > 0.0f)
            {
                dynamic_gates[i].time_passed += delta;
                int toggle_steps = 0;
                int max_toggle_steps = 16;
                while (dynamic_gates[i].time_passed >= dynamic_gates[i].toggle_interval && toggle_steps < max_toggle_steps)
                {
                    dynamic_gates[i].time_passed -= dynamic_gates[i].toggle_interval;
                    dynamic_gates[i].is_open = !dynamic_gates[i].is_open;
                    int obs_idx = dynamic_gates[i].obstacle_index;
                    if (obs_idx >= 0 && obs_idx < obstacles_count)
                    {
                        navigation_system.obstacles[obs_idx].is_walkability_enabled = !dynamic_gates[i].is_open;
                    }
                    if (obs_idx >= 0 && obs_idx < unextended_count)
                    {
                        navigation_system.unextended_obstacles[obs_idx].is_walkability_enabled = !dynamic_gates[i].is_open;
                    }
                    update_gate_mesh(multimeshes_system, dynamic_gates[i]);
                    any_toggled = true;
                    toggle_steps++;
                }
                if (toggle_steps >= max_toggle_steps)
                {
                    dynamic_gates[i].time_passed = 0.0f;
                }
            }
        }

        if (any_toggled)
        {
            multimeshes_system.set_buffer(obstacles_multimesh_index);
            refresh_navmesh_walkability(navigation_system, godot_world);
        }
    }

    void NavigationTestsSystem::update_gate_mesh(
        MultimeshesSystem &multimeshes_system,
        const DynamicGateState &gate)
    {
        if (gate.visible_mesh_index < 0)
        {
            return;
        }

        Float3 scale = gate.is_open
            ? Float3(gate.size.x, 0.08f, gate.size.z)
            : gate.size;
        float pos_y = gate.is_open ? 0.04f : (gate.size.y * 0.5f);
        Float3 position = Float3(gate.center.x, pos_y, gate.center.y);
        Float3x3 basis = Float3x3::from_scale(scale);
        Rgba color = gate.is_open ? gate_open_color : gate_closed_color;

        multimeshes_system.multimeshes[obstacles_multimesh_index].update_instance_position_basis(gate.visible_mesh_index, position, basis);
        multimeshes_system.multimeshes[obstacles_multimesh_index].update_instance_color(gate.visible_mesh_index, color);
    }

    uint64_t NavigationTestsSystem::hash_streaming_tile_seed(
        int world_tile_x,
        int world_tile_y,
        uint64_t base_seed)
    {
        uint64_t h = base_seed;
        h ^= ((uint64_t)(uint32_t)world_tile_x) * 0x9e3779b97f4a7c15ULL;
        h ^= ((uint64_t)(uint32_t)world_tile_y) * 0xbf58476d1ce4e5b9ULL;
        h = (h ^ (h >> 30)) * 0xbf58476d1ce4e5b9ULL;
        h = (h ^ (h >> 27)) * 0x94d049bb133111ebULL;
        h = h ^ (h >> 31);
        return h;
    }

    void NavigationTestsSystem::sync_streaming_tile_obstacles(
        NavigationSystem &navigation_system,
        MultimeshesSystem &multimeshes_system)
    {
        float tile_size = navigation_tests_scene.streaming_tile_size;
        int cols = navigation_tests_scene.streaming_tile_cols;
        int rows = navigation_tests_scene.streaming_tile_rows;
        int origin_tx = MathUtils::round_to_int(navigation_system.worldBounds.minX / tile_size);
        int origin_ty = MathUtils::round_to_int(navigation_system.worldBounds.minY / tile_size);

        navigation_system.obstacles.clear();
        navigation_system.unextended_obstacles.clear();
        multimeshes_system.reset(obstacles_multimesh_index);

        float nav_margin = 1.0f;
        float boundary_pad = MathUtils::max(3.0f, tile_size * 0.02f);
        float inset = nav_margin + boundary_pad;
        float max_dim = tile_size - 2.0f * inset;
        float linear_scale = MathUtils::sqrt(MathUtils::clamp(scene_scale, 0.1f, 10.0f));
        float min_size = navigation_tests_scene.streaming_obstacle_min_size;
        float max_size = navigation_tests_scene.streaming_obstacle_max_size;
        int target_per_tile = navigation_tests_scene.streaming_obstacles_per_tile;
        Float2 spawn_center = navigation_tests_scene.streaming_spawn_keepout_center;
        Float2 spawn_half = navigation_tests_scene.streaming_spawn_keepout_half_size;
        Float2 target_center = navigation_tests_scene.streaming_target_keepout_center;
        Float2 target_half = navigation_tests_scene.streaming_target_keepout_half_size;
        float keepout_margin = 4.0f * linear_scale;
        float tile_obs_margin = 2.0f * linear_scale;

        if (max_dim > 2.0f && target_per_tile > 0)
        {
            float clamped_min = MathUtils::clamp(min_size, 1.0f, max_dim);
            float clamped_max = MathUtils::clamp(max_size, clamped_min, max_dim);
            int max_attempts = target_per_tile * 4;

            for (int local_row = 0; local_row < rows; local_row++)
            {
                for (int local_col = 0; local_col < cols; local_col++)
                {
                    int world_tx = origin_tx + local_col;
                    int world_ty = origin_ty + local_row;
                    float tile_min_x = (float)world_tx * tile_size;
                    float tile_max_x = (float)(world_tx + 1) * tile_size;
                    float tile_min_y = (float)world_ty * tile_size;
                    float tile_max_y = (float)(world_ty + 1) * tile_size;

                    Random tile_random;
                    tile_random.set_seed(hash_streaming_tile_seed(
                        world_tx,
                        world_ty,
                        navigation_tests_scene.streaming_obstacle_seed));

                    vector<Float2> placed_centers;
                    vector<float> placed_half_w;
                    vector<float> placed_half_h;
                    int placed = 0;

                    for (int attempt = 0; attempt < max_attempts; attempt++)
                    {
                        if (placed < target_per_tile)
                        {
                            float ow = tile_random.next_float(clamped_min, clamped_max);
                            float oh = tile_random.next_float(clamped_min, clamped_max);
                            float half_w = ow * 0.5f;
                            float half_h = oh * 0.5f;

                            float x_lo = tile_min_x + half_w + inset;
                            float x_hi = tile_max_x - half_w - inset;
                            float y_lo = tile_min_y + half_h + inset;
                            float y_hi = tile_max_y - half_h - inset;

                            if (x_hi >= x_lo && y_hi >= y_lo)
                            {
                                float ox = tile_random.next_float(x_lo, x_hi);
                                float oy = tile_random.next_float(y_lo, y_hi);
                                Float2 cand_center = Float2(ox, oy);

                                bool blocked =
                                    NavigationTestsScene::does_rect_overlap_with_margin(
                                        cand_center,
                                        half_w,
                                        half_h,
                                        spawn_center,
                                        spawn_half.x,
                                        spawn_half.y,
                                        keepout_margin) ||
                                    NavigationTestsScene::does_rect_overlap_with_margin(
                                        cand_center,
                                        half_w,
                                        half_h,
                                        target_center,
                                        target_half.x,
                                        target_half.y,
                                        keepout_margin);

                                int placed_count = placed_centers.size();
                                for (int k = 0; k < placed_count; k++)
                                {
                                    if (!blocked && NavigationTestsScene::does_rect_overlap_with_margin(
                                                        cand_center,
                                                        half_w,
                                                        half_h,
                                                        placed_centers[k],
                                                        placed_half_w[k],
                                                        placed_half_h[k],
                                                        tile_obs_margin))
                                    {
                                        blocked = true;
                                    }
                                }

                                if (!blocked)
                                {
                                    Float3 cand_size = Float3(ow, 4.0f, oh);
                                    if (try_add_obstacle(
                                            cand_center,
                                            cand_size,
                                            nav_margin,
                                            0.0f,
                                            false,
                                            false,
                                            navigation_system))
                                    {
                                        add_visible_obstacle(
                                            multimeshes_system,
                                            cand_center,
                                            0.0f,
                                            cand_size);
                                        placed_centers.push_back(cand_center);
                                        placed_half_w.push_back(half_w);
                                        placed_half_h.push_back(half_h);
                                        placed++;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        multimeshes_system.set_buffer(obstacles_multimesh_index);
        multimeshes_system.set_visible(obstacles_multimesh_index, is_obstacles_visible);
        static_obstacles_offset = 0;
        static_obstacle_meshes_offset = 0;
        navigation_system.set_static_obstacles_count(0);
    }

    Float2 NavigationTestsSystem::sample_dynamic_spawn_position(
        const DynamicAgentSpawnerDefinition &spawner_definition,
        float agent_radius,
        NavMesh &nav_mesh)
    {
        if (spawner_definition.use_spawn_grid_cells &&
            spawner_definition.spawn_grid_cols > 0 &&
            spawner_definition.spawn_grid_rows > 0)
        {
            int cols = spawner_definition.spawn_grid_cols;
            int rows = spawner_definition.spawn_grid_rows;
            float origin_x = spawner_definition.spawn_bounds.minX;
            float origin_y = spawner_definition.spawn_bounds.minY;
            float cell_width = (spawner_definition.spawn_bounds.maxX - origin_x) / (float)cols;
            float cell_height = (spawner_definition.spawn_bounds.maxY - origin_y) / (float)rows;
            float half_wall = spawner_definition.spawn_cell_wall_half_thickness + 1.0f;
            float safe_half_x = MathUtils::max(0.0f, 0.5f * cell_width - half_wall - agent_radius - 0.5f);
            float safe_half_y = MathUtils::max(0.0f, 0.5f * cell_height - half_wall - agent_radius - 0.5f);

            int max_attempts = spawner_definition.require_walkable_spawn ? 16 : 1;
            for (int attempt = 0; attempt < max_attempts; attempt++)
            {
                int c = dynamic_agent_random.next_int(0, cols - 1);
                int r = dynamic_agent_random.next_int(0, rows - 1);
                Float2 cell_center = Float2(
                    origin_x + ((float)c + 0.5f) * cell_width,
                    origin_y + ((float)r + 0.5f) * cell_height);
                float jx = dynamic_agent_random.next_float(-safe_half_x, safe_half_x);
                float jy = dynamic_agent_random.next_float(-safe_half_y, safe_half_y);
                Float2 candidate = Float2(cell_center.x + jx, cell_center.y + jy);
                if (!spawner_definition.require_walkable_spawn ||
                    nav_mesh.FindWalkableTriangleForPoint(candidate) != -1)
                {
                    return candidate;
                }
                if (nav_mesh.FindWalkableTriangleForPoint(cell_center) != -1)
                {
                    return cell_center;
                }
            }

            return Float2(
                origin_x + ((float)(cols / 2) + 0.5f) * cell_width,
                origin_y + ((float)(rows / 2) + 0.5f) * cell_height);
        }

        int max_attempts = spawner_definition.require_walkable_spawn ? 16 : 1;
        for (int attempt = 0; attempt < max_attempts; attempt++)
        {
            float x = dynamic_agent_random.next_float(
                spawner_definition.spawn_bounds.minX,
                spawner_definition.spawn_bounds.maxX);
            float y = dynamic_agent_random.next_float(
                spawner_definition.spawn_bounds.minY,
                spawner_definition.spawn_bounds.maxY);
            Float2 candidate = Float2(x, y);
            if (!spawner_definition.require_walkable_spawn ||
                nav_mesh.FindWalkableTriangleForPoint(candidate) != -1)
            {
                return candidate;
            }
        }

        return Float2(
            0.5f * (spawner_definition.spawn_bounds.minX + spawner_definition.spawn_bounds.maxX),
            0.5f * (spawner_definition.spawn_bounds.minY + spawner_definition.spawn_bounds.maxY));
    }

    Float2 NavigationTestsSystem::sample_dynamic_destination(
        const DynamicAgentSpawnerDefinition &spawner_definition)
    {
        float min_x = spawner_definition.destination_bounds.minX;
        float max_x = spawner_definition.destination_bounds.maxX;
        float min_y = spawner_definition.destination_bounds.minY;
        float max_y = spawner_definition.destination_bounds.maxY;

        if (min_x == max_x && min_y == max_y)
        {
            return Float2(min_x, min_y);
        }

        float x = (min_x == max_x) ? min_x : dynamic_agent_random.next_float(min_x, max_x);
        float y = (min_y == max_y) ? min_y : dynamic_agent_random.next_float(min_y, max_y);
        return Float2(x, y);
    }

    void NavigationTestsSystem::spawn_dynamic_agent(
        int spawner_index,
        int group_id,
        NavigationSystem &navigation_system,
        MultimeshesSystem &multimeshes_system)
    {
        int spawners_count = navigation_tests_scene.dynamic_agent_spawners.size();
        if (spawner_index < 0 || spawner_index >= spawners_count)
        {
            return;
        }

        DynamicAgentSpawnerDefinition spawner_definition = navigation_tests_scene.dynamic_agent_spawners[spawner_index];
        int nav_agent_type = agent_type_offset + spawner_definition.agent_type;
        float agent_radius = navigation_system.agentTypes[nav_agent_type].radius;
        float diameter = 2.0f * agent_radius;
        Float3 scale = navigation_system.agentTypes[nav_agent_type].isStatic
            ? Float3(diameter, diameter, diameter)
            : Float3(diameter, 1.0f, diameter);

        Float2 spawn_pos = sample_dynamic_spawn_position(spawner_definition, agent_radius, navigation_system.navMesh);
        Float2 destination = sample_dynamic_destination(spawner_definition);
        Rgba color = spawner_definition.color;
        int agent_instance_index = number_of_agents;

        create_agent(
            spawn_pos,
            scale,
            color,
            nav_agent_type,
            spawner_definition.speed,
            group_id,
            navigation_system,
            multimeshes_system);

        navigation_system.SetDestination(agent_instance_index, destination);
        dynamic_agent_states[agent_instance_index].spawner_index = spawner_index;
    }

    void NavigationTestsSystem::create_all_dynamic_agents(
        int dynamic_group_base,
        NavigationSystem &navigation_system,
        MultimeshesSystem &multimeshes_system)
    {
        dynamic_agent_pending_respawns.clear();

        int spawners_count = navigation_tests_scene.dynamic_agent_spawners.size();
        for (int s = 0; s < spawners_count; s++)
        {
            dynamic_agent_random.set_seed(navigation_tests_scene.dynamic_agent_spawners[s].seed);
            int count = navigation_tests_scene.dynamic_agent_spawners[s].number_to_spawn;
            for (int i = 0; i < count; i++)
            {
                spawn_dynamic_agent(s, dynamic_group_base + s, navigation_system, multimeshes_system);
            }
        }

        if (spawners_count > 0)
        {
            multimeshes_system.set_buffer(agents_multimesh_index);
        }
    }

    void NavigationTestsSystem::remove_agents_by_mask(
        const vector<int> &new_indices,
        int new_count,
        NavigationSystem &navigation_system,
        MultimeshesSystem &multimeshes_system)
    {
        had_agent_removals = true;
        last_agent_removals_new_indices = new_indices;
        multimeshes_system.remove_by_mask(agents_multimesh_index, new_indices, true);
        multimeshes_system.set_buffer(agents_multimesh_index);

        int old_count = new_indices.size();
        for (int i = 0; i < old_count; i++)
        {
            int new_index = new_indices[i];
            if (new_index != -1)
            {
                navigation_system.agents[new_index] = navigation_system.agents[i];
                navigation_system.agentPositions[new_index] = navigation_system.agentPositions[i];
                agent_colors[new_index] = agent_colors[i];
                agent_group_ids[new_index] = agent_group_ids[i];
                dynamic_agent_states[new_index] = dynamic_agent_states[i];
            }
        }

        navigation_system.agents.erase(navigation_system.agents.begin() + new_count, navigation_system.agents.end());
        navigation_system.agentPositions.erase(navigation_system.agentPositions.begin() + new_count, navigation_system.agentPositions.end());
        agent_colors.erase(agent_colors.begin() + new_count, agent_colors.end());
        agent_group_ids.erase(agent_group_ids.begin() + new_count, agent_group_ids.end());
        dynamic_agent_states.erase(dynamic_agent_states.begin() + new_count, dynamic_agent_states.end());

        navigation_system.on_agents_removed(new_indices);
        number_of_agents = new_count;
        agents_multimesh_dirty = true;
    }

    void NavigationTestsSystem::update_dynamic_agents(
        NavigationSystem &navigation_system,
        MultimeshesSystem &multimeshes_system,
        float delta)
    {
        int spawners_count = navigation_tests_scene.dynamic_agent_spawners.size();
        if (spawners_count == 0)
        {
            return;
        }

        int dynamic_group_base =
            (int)navigation_tests_scene.manual_agent_rectangular_spawners.size() +
            (int)navigation_tests_scene.manual_agent_circular_spawners.size();

        // Phase 1: Tick pending respawns and top up any deficit below target count
        bool spawned_any = false;
        int pending_count = dynamic_agent_pending_respawns.size();
        if (pending_count > 0)
        {
            int write_index = 0;
            for (int i = 0; i < pending_count; i++)
            {
                dynamic_agent_pending_respawns[i].delay_remaining -= delta;
                if (dynamic_agent_pending_respawns[i].delay_remaining <= 0.0f)
                {
                    int spawner_idx = dynamic_agent_pending_respawns[i].spawner_index;
                    spawn_dynamic_agent(
                        spawner_idx,
                        dynamic_group_base + spawner_idx,
                        navigation_system,
                        multimeshes_system);
                    spawned_any = true;
                }
                else
                {
                    dynamic_agent_pending_respawns[write_index] = dynamic_agent_pending_respawns[i];
                    write_index++;
                }
            }
            if (write_index < pending_count)
            {
                dynamic_agent_pending_respawns.erase(
                    dynamic_agent_pending_respawns.begin() + write_index,
                    dynamic_agent_pending_respawns.end());
            }
        }

        vector<int> active_counts_by_spawner;
        active_counts_by_spawner.resize(spawners_count);
        for (int s = 0; s < spawners_count; s++)
        {
            active_counts_by_spawner[s] = 0;
        }

        int live_states_count = dynamic_agent_states.size();
        for (int i = 0; i < live_states_count; i++)
        {
            int spawner_idx = dynamic_agent_states[i].spawner_index;
            if (spawner_idx >= 0 && spawner_idx < spawners_count)
            {
                active_counts_by_spawner[spawner_idx]++;
            }
        }

        int remaining_pending_count = dynamic_agent_pending_respawns.size();
        for (int i = 0; i < remaining_pending_count; i++)
        {
            int spawner_idx = dynamic_agent_pending_respawns[i].spawner_index;
            if (spawner_idx >= 0 && spawner_idx < spawners_count)
            {
                active_counts_by_spawner[spawner_idx]++;
            }
        }

        for (int s = 0; s < spawners_count; s++)
        {
            int deficit = navigation_tests_scene.dynamic_agent_spawners[s].number_to_spawn - active_counts_by_spawner[s];
            for (int i = 0; i < deficit; i++)
            {
                spawn_dynamic_agent(
                    s,
                    dynamic_group_base + s,
                    navigation_system,
                    multimeshes_system);
                spawned_any = true;
            }
        }

        if (spawned_any)
        {
            multimeshes_system.set_buffer(agents_multimesh_index);
        }

        // Phase 2: Evaluate removals for dynamic agents
        int agents_count = number_of_agents;
        int i_new = 0;
        bool removals_needed = false;

        vector<int> new_indices;
        new_indices.resize(agents_count);

        for (int i = 0; i < agents_count; i++)
        {
            int spawner_idx = dynamic_agent_states[i].spawner_index;
            if (spawner_idx < 0 || spawner_idx >= spawners_count)
            {
                new_indices[i] = i_new;
                i_new++;
            }
            else
            {
                DynamicAgentSpawnerDefinition spawner_definition = navigation_tests_scene.dynamic_agent_spawners[spawner_idx];
                Float2 pos = navigation_system.agentPositions[i];
                bool in_removal_zone = !spawner_definition.use_removal_zone ||
                    (pos.x >= spawner_definition.removal_zone_bounds.minX &&
                     pos.x <= spawner_definition.removal_zone_bounds.maxX &&
                     pos.y >= spawner_definition.removal_zone_bounds.minY &&
                     pos.y <= spawner_definition.removal_zone_bounds.maxY);

                float arrival_distance = spawner_definition.removal_arrival_distance;
                bool has_reached_destination = !navigation_system.HasPath(i);
                if (!has_reached_destination && arrival_distance > 0.0f)
                {
                    float dist_sqr = (navigation_system.agents[i].destination - pos).length_squared();
                    if (dist_sqr <= arrival_distance * arrival_distance)
                    {
                        has_reached_destination = true;
                    }
                }

                if (!in_removal_zone)
                {
                    dynamic_agent_states[i].has_arrived = false;
                    dynamic_agent_states[i].wait_time_remaining = 0.0f;
                    int type_idx = navigation_system.agents[i].agentTypeIndex;
                    int agent_types_count = navigation_system.agentTypes.size();
                    bool is_static = (type_idx < 0 || type_idx >= agent_types_count || navigation_system.agentTypes[type_idx].isStatic);
                    if (!is_static && !navigation_system.HasPath(i))
                    {
                        Float2 target_dest = navigation_system.agents[i].destination;
                        bool dest_in_bounds =
                            target_dest.x >= spawner_definition.destination_bounds.minX &&
                            target_dest.x <= spawner_definition.destination_bounds.maxX &&
                            target_dest.y >= spawner_definition.destination_bounds.minY &&
                            target_dest.y <= spawner_definition.destination_bounds.maxY;
                        if (!dest_in_bounds)
                        {
                            target_dest = sample_dynamic_destination(spawner_definition);
                        }
                        navigation_system.SetDestination(i, target_dest);
                    }
                    new_indices[i] = i_new;
                    i_new++;
                }
                else if (spawner_definition.remove_probability > 0.0f)
                {
                    if (has_reached_destination && dynamic_agent_random.next_float() < spawner_definition.remove_probability)
                    {
                        float delay_remaining = (spawner_definition.respawn_delay_max_seconds > spawner_definition.respawn_delay_min_seconds)
                            ? dynamic_agent_random.next_float(
                                spawner_definition.respawn_delay_min_seconds,
                                spawner_definition.respawn_delay_max_seconds)
                            : spawner_definition.respawn_delay_min_seconds;
                        new_indices[i] = -1;
                        removals_needed = true;
                        dynamic_agent_pending_respawns.push_back(DynamicAgentPendingRespawn{
                            .spawner_index = spawner_idx,
                            .delay_remaining = delay_remaining});
                    }
                    else
                    {
                        new_indices[i] = i_new;
                        i_new++;
                    }
                }
                else
                {
                    if (!dynamic_agent_states[i].has_arrived)
                    {
                        if (has_reached_destination)
                        {
                            dynamic_agent_states[i].has_arrived = true;
                            dynamic_agent_states[i].wait_time_remaining = (spawner_definition.wait_max_seconds > spawner_definition.wait_min_seconds)
                                ? dynamic_agent_random.next_float(
                                    spawner_definition.wait_min_seconds,
                                    spawner_definition.wait_max_seconds)
                                : spawner_definition.wait_min_seconds;
                        }
                        new_indices[i] = i_new;
                        i_new++;
                    }
                    else
                    {
                        dynamic_agent_states[i].wait_time_remaining -= delta;
                        if (dynamic_agent_states[i].wait_time_remaining <= 0.0f)
                        {
                            float delay_remaining = (spawner_definition.respawn_delay_max_seconds > spawner_definition.respawn_delay_min_seconds)
                                ? dynamic_agent_random.next_float(
                                    spawner_definition.respawn_delay_min_seconds,
                                    spawner_definition.respawn_delay_max_seconds)
                                : spawner_definition.respawn_delay_min_seconds;
                            new_indices[i] = -1;
                            removals_needed = true;
                            dynamic_agent_pending_respawns.push_back(DynamicAgentPendingRespawn{
                                .spawner_index = spawner_idx,
                                .delay_remaining = delay_remaining});
                        }
                        else
                        {
                            new_indices[i] = i_new;
                            i_new++;
                        }
                    }
                }
            }
        }

        // Phase 3: Compact removed agents
        if (removals_needed)
        {
            remove_agents_by_mask(new_indices, i_new, navigation_system, multimeshes_system);
        }
    }

    void NavigationTestsSystem::apply_scene(
        NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system,
        const Scene &scene)
    {
        run_navigation_tests = scene.run_navigation_tests;

        if (run_navigation_tests)
        {
            scene_scale = 1.0f;
            current_scene_index = NavigationTestsSceneIndices::BLOCKED_DESTINATION;
            create_all(navigation_system, godot_world, multimeshes_system);
            agents_multimesh_dirty = true;
            scene_just_loaded = true;
        }
    }

    void NavigationTestsSystem::create_all(
        NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system)
    {
        dynamic_gates.clear();
        dynamic_agent_states.clear();
        dynamic_agent_pending_respawns.clear();
        navigation_tests_scene.create_scene_properties(current_scene_index);
        record_group_base_counts();
        navigation_tests_scene.apply_scene_scale(scene_scale);
        if (navigation_tests_scene.streaming_enabled)
        {
            streaming_camera_center = navigation_tests_scene.streaming_initial_center;
            navigation_system.configure_streaming_tile_grid(
                navigation_tests_scene.streaming_tile_size,
                navigation_tests_scene.streaming_tile_cols,
                navigation_tests_scene.streaming_tile_rows,
                streaming_camera_center);
            navigation_tests_scene.has_manual_world_bounds = true;
            navigation_tests_scene.manual_world_bounds = navigation_system.worldBounds;
        }
        else
        {
            navigation_system.disable_streaming_tile_grid();
        }
        create_obstacle_meshes(multimeshes_system);
        create_navmesh_obstacles(navigation_system, godot_world);
        if (navigation_tests_scene.streaming_enabled)
        {
            sync_streaming_tile_obstacles(navigation_system, multimeshes_system);
        }
        create_plane_mesh(godot_world, navigation_system.worldBounds);
        create_random_obstacles(navigation_system, godot_world, multimeshes_system);
        if (!navigation_tests_scene.streaming_enabled)
        {
            static_obstacles_offset = navigation_system.obstacles.size();
            static_obstacle_meshes_offset = multimeshes_system.multimeshes[obstacles_multimesh_index].get_used_instance_count();
            navigation_system.set_static_obstacles_count(static_obstacles_offset);
        }
        refresh_navmesh(navigation_system, godot_world);
        create_all_agents(navigation_system, multimeshes_system);
    }

    void NavigationTestsSystem::create_plane_mesh(GodotWorld &godot_world, const Aabb &world_bounds)
    {
        if (plane_mesh_instance_index != -1)
        {
            godot_world.destroy_mesh_instance(plane_mesh_instance_index);
        }

        float size_x = MathUtils::max(1.0f, world_bounds.maxX - world_bounds.minX);
        float size_z = MathUtils::max(1.0f, world_bounds.maxY - world_bounds.minY);
        float center_x = 0.5f * (world_bounds.minX + world_bounds.maxX);
        float center_z = 0.5f * (world_bounds.minY + world_bounds.maxY);

        Rgba color = Rgba(0.5f, 0.6f, 0.2f, 1.0f);
        int plane_mesh_index = godot_world.create_quad_mesh_xz(size_x, size_z, true);
        int material_index = godot_world.create_standard_material(color, false, false, false, false, false);
        plane_mesh_instance_index = godot_world.create_mesh_instance(plane_mesh_index);
        godot_world.set_mesh_instance_position(plane_mesh_instance_index, Float3(center_x, 0.0f, center_z));
        godot_world.set_mesh_instance_material_override(plane_mesh_instance_index, material_index);
    }

    void NavigationTestsSystem::create_obstacle_meshes(MultimeshesSystem &multimeshes_system)
    {
        int manual_obstacle_spawners_count = navigation_tests_scene.manual_obstacle_spawners.size();

        for (int i = 0; i < manual_obstacle_spawners_count; i++)
        {
            if (!navigation_tests_scene.manual_obstacle_spawners[i].is_walkable)
            {
                add_visible_obstacle(
                    multimeshes_system,
                    navigation_tests_scene.manual_obstacle_spawners[i].center,
                    0.0f,
                    navigation_tests_scene.manual_obstacle_spawners[i].size);
            }
        }

        int chained_obstacle_spawners_count = navigation_tests_scene.chained_obstacle_spawners.size();

        for (int i = 0; i < chained_obstacle_spawners_count; i++)
        {
            float obstacle_size = navigation_tests_scene.chained_obstacle_spawners[i].obstacle_size;
            float margin = 0.1f * obstacle_size;
            float obstacle_separation = obstacle_size - margin;
            Float3 scale = Float3(obstacle_size, obstacle_size, obstacle_size);

            Float2 chain_direction = navigation_tests_scene.chained_obstacle_spawners[i].chain_direction.normalized();

            int chained_number_to_spawn = navigation_tests_scene.chained_obstacle_spawners[i].number_to_spawn;
            for (int j = 0; j < chained_number_to_spawn; j++)
            {
                Float2 center = navigation_tests_scene.chained_obstacle_spawners[i].start +
                                chain_direction * j * obstacle_separation;

                add_visible_obstacle(
                    multimeshes_system,
                    center,
                    0.0f,
                    scale);
            }
        }

        int dynamic_gate_spawners_count = navigation_tests_scene.dynamic_gate_spawners.size();
        for (int i = 0; i < dynamic_gate_spawners_count; i++)
        {
            Float2 gate_center = navigation_tests_scene.dynamic_gate_spawners[i].center;
            Float3 gate_size = navigation_tests_scene.dynamic_gate_spawners[i].size;
            bool starts_open = navigation_tests_scene.dynamic_gate_spawners[i].starts_open;
            int mesh_idx = add_visible_obstacle_with_color(
                multimeshes_system,
                gate_center,
                0.0f,
                gate_size,
                starts_open ? gate_open_color : gate_closed_color);
            DynamicGateState gate_state;
            gate_state.obstacle_index = -1;
            gate_state.visible_mesh_index = mesh_idx;
            gate_state.center = gate_center;
            gate_state.size = gate_size;
            gate_state.toggle_interval = navigation_tests_scene.dynamic_gate_spawners[i].toggle_interval;
            gate_state.time_passed = navigation_tests_scene.dynamic_gate_spawners[i].phase_offset;
            gate_state.is_open = starts_open;
            update_gate_mesh(multimeshes_system, gate_state);
            dynamic_gates.push_back(gate_state);
        }

        multimeshes_system.set_buffer(obstacles_multimesh_index);
    }

    void NavigationTestsSystem::add_visible_obstacle(
        MultimeshesSystem &multimeshes_system,
        Float2 &position_xz,
        float rotation,
        Float3 &scale)
    {
        add_visible_obstacle_with_color(
            multimeshes_system,
            position_xz,
            rotation,
            scale,
            obstacle_color);
    }

    int NavigationTestsSystem::add_visible_obstacle_with_color(
        MultimeshesSystem &multimeshes_system,
        Float2 &position_xz,
        float rotation,
        Float3 &scale,
        const Rgba &color)
    {
        int index_on_multimesh = multimeshes_system.multimeshes[obstacles_multimesh_index].get_used_instance_count();
        int multi_mesh_count = index_on_multimesh + 1;
        multimeshes_system.set_instance_count(obstacles_multimesh_index, multi_mesh_count);
        multimeshes_system.multimeshes[obstacles_multimesh_index].add_instance_to_buffer();

        Float3 position = Float3(position_xz.x, 1.0f, position_xz.y);
        Float3x3 basis;

        Float3 full_rotation = Float3(0.0f, rotation, 0.0f);

        basis.scale(scale);
        basis = Float3x3::rotated(full_rotation, basis);

        multimeshes_system.multimeshes[obstacles_multimesh_index].update_instance_position_basis(index_on_multimesh, position, basis);
        multimeshes_system.multimeshes[obstacles_multimesh_index].update_instance_color(index_on_multimesh, color);
        return index_on_multimesh;
    }

    void NavigationTestsSystem::create_navmesh_obstacles(
        NavigationSystem &navigation_system,
        GodotWorld &godot_world)
    {
        float epsilon = 0.001f;

        navigation_system.worldBounds = Aabb{
            .minX = -50.0f,
            .maxX = 50.0f,
            .minY = -50.0f,
            .maxY = 50.0f};

        navigation_system.paddedWorldBounds = Aabb{
            .minX = -50.0f + epsilon,
            .maxX = 50.0f - epsilon,
            .minY = -50.0f + epsilon,
            .maxY = 50.0f - epsilon};

        navigation_system.obstacles.clear();
        navigation_system.unextended_obstacles.clear();

        if (navigation_tests_scene.has_manual_world_bounds)
        {
            navigation_system.worldBounds = navigation_tests_scene.manual_world_bounds;

            navigation_system.paddedWorldBounds = Aabb{
                .minX = navigation_tests_scene.manual_world_bounds.minX + epsilon,
                .maxX = navigation_tests_scene.manual_world_bounds.maxX - epsilon,
                .minY = navigation_tests_scene.manual_world_bounds.minY + epsilon,
                .maxY = navigation_tests_scene.manual_world_bounds.maxY - epsilon};
        }

        int manual_obstacle_spawners_count = navigation_tests_scene.manual_obstacle_spawners.size();

        for (int i = 0; i < manual_obstacle_spawners_count; i++)
        {
            try_add_obstacle(
                navigation_tests_scene.manual_obstacle_spawners[i].center,
                navigation_tests_scene.manual_obstacle_spawners[i].size,
                1.0f,
                0.0f,
                navigation_tests_scene.manual_obstacle_spawners[i].is_walkable,
                false,
                navigation_system);
        }

        int manual_obstacles_count = navigation_tests_scene.manual_obstacles.size();

        for (int i = 0; i < manual_obstacles_count; i++)
        {
            add_obstacle(
                navigation_tests_scene.manual_obstacles[i],
                navigation_tests_scene.manual_obstacles[i],
                navigation_system);
        }

        int chained_obstacle_spawners_count = navigation_tests_scene.chained_obstacle_spawners.size();

        for (int i = 0; i < chained_obstacle_spawners_count; i++)
        {
            float obstacle_size = navigation_tests_scene.chained_obstacle_spawners[i].obstacle_size;
            float margin = 0.1f * obstacle_size;
            float obstacle_separation = obstacle_size - margin;
            Float3 scale = Float3(obstacle_size, obstacle_size, obstacle_size);

            Float2 chain_direction = navigation_tests_scene.chained_obstacle_spawners[i].chain_direction.normalized();

            for (int j = 0; j < navigation_tests_scene.chained_obstacle_spawners[i].number_to_spawn; j++)
            {
                Float2 center = navigation_tests_scene.chained_obstacle_spawners[i].start +
                                chain_direction * j * obstacle_separation;

                try_add_obstacle(
                    center,
                    scale,
                    margin,
                    0.0f,
                    false,
                    false,
                    navigation_system);
            }
        }

        int dynamic_gate_spawners_count = navigation_tests_scene.dynamic_gate_spawners.size();
        int dynamic_gates_count = dynamic_gates.size();
        for (int i = 0; i < dynamic_gate_spawners_count; i++)
        {
            Float2 gate_center = navigation_tests_scene.dynamic_gate_spawners[i].center;
            Float3 gate_size = navigation_tests_scene.dynamic_gate_spawners[i].size;
            bool starts_open = navigation_tests_scene.dynamic_gate_spawners[i].starts_open;
            if (try_add_obstacle(
                    gate_center,
                    gate_size,
                    1.0f,
                    0.0f,
                    false,
                    false,
                    navigation_system))
            {
                int obs_idx = (int)navigation_system.obstacles.size() - 1;
                navigation_system.obstacles[obs_idx].is_dynamic_walkability = true;
                navigation_system.obstacles[obs_idx].is_walkability_enabled = !starts_open;
                navigation_system.unextended_obstacles[obs_idx].is_dynamic_walkability = true;
                navigation_system.unextended_obstacles[obs_idx].is_walkability_enabled = !starts_open;
                if (i < dynamic_gates_count)
                {
                    dynamic_gates[i].obstacle_index = obs_idx;
                }
            }
        }
    }

    void NavigationTestsSystem::create_random_obstacles(
        NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system)
    {
        int random_obstacle_spawners_count = navigation_tests_scene.random_obstacle_spawners.size();
        for (int i = 0; i < random_obstacle_spawners_count; i++)
        {
            random.set_seed(navigation_tests_scene.random_obstacle_spawners[i].seed);

            int spawner_number_to_spawn = navigation_tests_scene.random_obstacle_spawners[i].number_to_spawn;
            for (int j = 0; j < spawner_number_to_spawn; j++)
            {
                Float2 obs_center = Float2(0.0f, 0.0f);
                Float3 obs_size = Float3(0.0f, 0.0f, 0.0f);
                float obs_rotation = 0.0f;
                try_create_random_obstacle(
                    navigation_tests_scene.random_obstacle_spawners[i].min,
                    navigation_tests_scene.random_obstacle_spawners[i].max,
                    navigation_tests_scene.random_obstacle_spawners[i].min_size,
                    navigation_tests_scene.random_obstacle_spawners[i].max_size,
                    navigation_tests_scene.random_obstacle_spawners[i].randomize_rotation,
                    false,
                    navigation_system,
                    godot_world,
                    multimeshes_system,
                    obs_center,
                    obs_size,
                    obs_rotation);
            }
        }
    }

    bool NavigationTestsSystem::try_add_obstacle(
        Float2 &center,
        Float3 &size,
        float margin,
        float rotation,
        bool is_walkable,
        bool consider_intersection,
        NavigationSystem &navigation_system)
    {
        vector<Float2> corners;

        Float2 offset_before_rotation = Float2(0.0f, 0.0f);
        Float2 offset_after_rotation = center;

        ObstacleUtils::rectangle_with_offset_and_rotation(
            size.x * 0.5f + margin,
            size.z * 0.5f + margin,
            offset_before_rotation,
            offset_after_rotation,
            rotation,
            corners);

        float max_abs_bound = MathUtils::max(
            MathUtils::max(MathUtils::abs(navigation_system.worldBounds.minX), MathUtils::abs(navigation_system.worldBounds.maxX)),
            MathUtils::max(MathUtils::abs(navigation_system.worldBounds.minY), MathUtils::abs(navigation_system.worldBounds.maxY)));
        float clip_line_length = 2.0f * MathUtils::max(100.0f, max_abs_bound);

        Obstacle obstacle = navigation_tests_scene.streaming_enabled
            ? ObstacleUtils::Create(corners, is_walkable)
            : ObstacleUtils::Create(
                corners,
                navigation_system.worldBounds,
                clip_line_length,
                is_walkable);

        if (consider_intersection && navigation_system.obstacles.size() > 0)
        {
            ObstaclesKdTree obstacles_kd_tree;
            obstacles_kd_tree.build(navigation_system.obstacles);

            if (obstacles_kd_tree.intersects(obstacle, navigation_system.obstacles))
            {
                return false;
            }
        }

        navigation_system.obstacles.push_back(obstacle);

        Obstacle unextended_obstacle = navigation_tests_scene.streaming_enabled
            ? ObstacleUtils::Create(corners, is_walkable)
            : ObstacleUtils::Create(
                corners,
                navigation_system.worldBounds,
                clip_line_length,
                is_walkable);
        navigation_system.unextended_obstacles.push_back(unextended_obstacle);

        return true;
    }

    void NavigationTestsSystem::add_obstacle(
        Obstacle &obstacle,
        Obstacle &unextended_obstacle,
        NavigationSystem &navigation_system)
    {
        navigation_system.obstacles.push_back(obstacle);
        navigation_system.unextended_obstacles.push_back(unextended_obstacle);
    }

    void NavigationTestsSystem::refresh_navmesh(
        NavigationSystem &navigation_system,
        GodotWorld &godot_world)
    {
        navigation_system.create_nav_mesh(navigation_system.obstacles, navigation_system.paddedWorldBounds, "navigation_tests_system");
        if (navigation_system.navMesh.last_build_changed)
        {
            navigation_system.pathfinding.CreateNodes(navigation_system.navMesh);
            create_all_nav_mesh_drawers(navigation_system, godot_world);
        }
    }

    void NavigationTestsSystem::refresh_navmesh_walkability(
        NavigationSystem &navigation_system,
        GodotWorld &godot_world)
    {
        navigation_system.update_nav_mesh_walkability(navigation_system.obstacles, "dynamic_gate_toggle");
        if (navigation_system.navMesh.last_build_changed)
        {
            navigation_system.pathfinding.CreateNodes(navigation_system.navMesh);
            create_all_nav_mesh_drawers(navigation_system, godot_world);
        }
    }

    void NavigationTestsSystem::create_all_nav_mesh_drawers(
        NavigationSystem &navigation_system,
        GodotWorld &godot_world)
    {
        float span_x = navigation_system.worldBounds.maxX - navigation_system.worldBounds.minX;
        float span_y = navigation_system.worldBounds.maxY - navigation_system.worldBounds.minY;
        float world_span = MathUtils::max(1.0f, MathUtils::max(span_x, span_y));
        int resolution = 20;

        plane_nav_mesh_drawer.create_nav_mesh_drawers = true;
        plane_nav_mesh_drawer.create_obstacle_drawers = false;

        plane_nav_mesh_drawer.walkable_mesh_color = Rgba(0.0f, 0.4f, 0.8f, 1.0f);
        plane_nav_mesh_drawer.unwalkable_mesh_color = Rgba(0.8f, 0.4f, 0.0f, 1.0f);

        plane_nav_mesh_drawer.line_width = MathUtils::max(0.05f, world_span * 0.002f);

        plane_nav_mesh_drawer.create_walkable_mesh_drawer(world_span, resolution, navigation_system.navMesh, godot_world);
        plane_nav_mesh_drawer.create_tile_state_drawers(navigation_system.navMesh, world_span, godot_world);
        if (navigation_system.obstacles.size() > 0)
        {
            plane_nav_mesh_drawer.create_unwalkable_mesh_drawer(world_span, resolution, navigation_system.navMesh, godot_world);
            plane_nav_mesh_drawer.create_obstacles_mesh_drawer(world_span, resolution, navigation_system.obstacles, godot_world);
        }
        else
        {
            plane_nav_mesh_drawer.reset_unwalkable_mesh_drawer(godot_world);
            plane_nav_mesh_drawer.reset_obstacles_mesh_drawer(godot_world);
        }
    }

    void NavigationTestsSystem::set_nav_mesh_visible(GodotWorld &godot_world, bool visible)
    {
        is_nav_mesh_visible = visible;
        plane_nav_mesh_drawer.set_visible(godot_world, visible);
    }

    void NavigationTestsSystem::set_obstacles_visible(MultimeshesSystem &multimeshes_system, bool visible)
    {
        is_obstacles_visible = visible;
        multimeshes_system.set_visible(obstacles_multimesh_index, visible);
    }

    void NavigationTestsSystem::record_group_base_counts()
    {
        group_base_counts.clear();

        int rect_count = navigation_tests_scene.manual_agent_rectangular_spawners.size();
        for (int i = 0; i < rect_count; i++)
        {
            group_base_counts.push_back(navigation_tests_scene.manual_agent_rectangular_spawners[i].number_to_spawn);
        }

        int circle_count = navigation_tests_scene.manual_agent_circular_spawners.size();
        for (int i = 0; i < circle_count; i++)
        {
            group_base_counts.push_back(navigation_tests_scene.manual_agent_circular_spawners[i].number_to_spawn);
        }

        int dynamic_spawners_count = navigation_tests_scene.dynamic_agent_spawners.size();
        for (int i = 0; i < dynamic_spawners_count; i++)
        {
            group_base_counts.push_back(navigation_tests_scene.dynamic_agent_spawners[i].number_to_spawn);
        }
    }

    void NavigationTestsSystem::create_all_agents(NavigationSystem &navigation_system, MultimeshesSystem &multimeshes_system)
    {
        number_of_agents = 0;
        agent_colors.clear();
        agent_group_ids.clear();
        dynamic_agent_states.clear();

        int manual_agent_spawners_count = navigation_tests_scene.manual_agent_spawners.size();
        for (int i = 0; i < manual_agent_spawners_count; i++)
        {
            int agent_type = agent_type_offset + navigation_tests_scene.manual_agent_spawners[i].agent_type;
            float diameter = 2.0f * navigation_system.agentTypes[agent_type].radius;
            Float3 scale = navigation_system.agentTypes[agent_type].isStatic
                ? Float3(diameter, diameter, diameter)
                : Float3(diameter, 1.0f, diameter);

            int agent_instance_index = number_of_agents;
            create_agent(
                navigation_tests_scene.manual_agent_spawners[i].position,
                scale,
                navigation_tests_scene.manual_agent_spawners[i].color,
                agent_type,
                navigation_system.agentTypes[agent_type].speed,
                -1,
                navigation_system,
                multimeshes_system);

            if (!navigation_system.agentTypes[agent_type].isStatic)
            {
                navigation_system.SetDestinationInstant(
                    agent_instance_index,
                    navigation_tests_scene.manual_agent_spawners[i].destination);
            }
        }
        multimeshes_system.set_buffer(agents_multimesh_index);

        int next_group_id = 0;
        int manual_agent_rectangular_spawners_count = navigation_tests_scene.manual_agent_rectangular_spawners.size();
        for (int i = 0; i < manual_agent_rectangular_spawners_count; i++)
        {
            random.set_seed(navigation_tests_scene.manual_agent_rectangular_spawners[i].seed);
            create_rectangular_spawner_agents(
                navigation_tests_scene.manual_agent_rectangular_spawners[i],
                navigation_system,
                multimeshes_system,
                navigation_tests_scene.manual_agent_rectangular_spawners[i].number_to_spawn,
                next_group_id);
            next_group_id++;
        }

        int manual_agent_circular_spawners_count = navigation_tests_scene.manual_agent_circular_spawners.size();
        for (int i = 0; i < manual_agent_circular_spawners_count; i++)
        {
            random.set_seed(navigation_tests_scene.manual_agent_circular_spawners[i].seed);
            create_circular_spawner_agents(
                navigation_tests_scene.manual_agent_circular_spawners[i],
                navigation_system,
                multimeshes_system,
                next_group_id);
            next_group_id++;
        }

        create_all_dynamic_agents(next_group_id, navigation_system, multimeshes_system);
    }

    void NavigationTestsSystem::create_rectangular_spawner_agents(
        ManualAgentRectangularSpawner &manual_agent_rectangular_spawner,
        NavigationSystem &navigation_system,
        MultimeshesSystem &multimeshes_system,
        int number_to_spawn,
        int group_id)
    {
        int nav_agent_type = agent_type_offset + manual_agent_rectangular_spawner.agent_type;
        float diameter = 2.0f * navigation_system.agentTypes[nav_agent_type].radius;
        Float3 scale = navigation_system.agentTypes[nav_agent_type].isStatic
            ? Float3(diameter, diameter, diameter)
            : Float3(diameter, 1.0f, diameter);

        for (int i = 0; i < number_to_spawn; i++)
        {
            float x = random.next_float(
                manual_agent_rectangular_spawner.center.x - 0.5f * manual_agent_rectangular_spawner.size.x,
                manual_agent_rectangular_spawner.center.x + 0.5f * manual_agent_rectangular_spawner.size.x);
            float y = random.next_float(
                manual_agent_rectangular_spawner.center.y - 0.5f * manual_agent_rectangular_spawner.size.y,
                manual_agent_rectangular_spawner.center.y + 0.5f * manual_agent_rectangular_spawner.size.y);

            Float2 position_xz = Float2(x, y);
            int agent_instance_index = number_of_agents;

            create_agent(
                position_xz,
                scale,
                manual_agent_rectangular_spawner.color,
                nav_agent_type,
                5.0f,
                group_id,
                navigation_system,
                multimeshes_system);

            navigation_system.SetDestination(agent_instance_index, manual_agent_rectangular_spawner.destination);
        }

        multimeshes_system.set_buffer(agents_multimesh_index);
    }

    void NavigationTestsSystem::create_circular_spawner_agents(
        ManualAgentCircularSpawner &manual_agent_circular_spawner,
        NavigationSystem &navigation_system,
        MultimeshesSystem &multimeshes_system,
        int group_id)
    {
        int nav_agent_type = agent_type_offset + manual_agent_circular_spawner.agent_type;
        float diameter = 2.0f * navigation_system.agentTypes[nav_agent_type].radius;
        Float3 scale = navigation_system.agentTypes[nav_agent_type].isStatic
            ? Float3(diameter, diameter, diameter)
            : Float3(diameter, 1.0f, diameter);

        for (int i = 0; i < manual_agent_circular_spawner.number_to_spawn; i++)
        {
            Float2 position_xz = VectorUtils::random_inside_unit_circle(random) *
                                     manual_agent_circular_spawner.radius +
                                 manual_agent_circular_spawner.center;
            int agent_instance_index = number_of_agents;

            create_agent(
                position_xz,
                scale,
                manual_agent_circular_spawner.color,
                nav_agent_type,
                5.0f,
                group_id,
                navigation_system,
                multimeshes_system);

            if (manual_agent_circular_spawner.set_destination_opposite_in_circle)
            {
                Float2 destination = -position_xz;
                navigation_system.SetDestination(agent_instance_index, destination);
            }
        }

        multimeshes_system.set_buffer(agents_multimesh_index);
    }

    void NavigationTestsSystem::create_agent(
        Float2 &position_xz,
        Float3 &scale,
        Rgba &color,
        int agent_type,
        float speed,
        int group_id,
        NavigationSystem &navigation_system,
        MultimeshesSystem &multimeshes_system)
    {
        int index_on_multimesh = multimeshes_system.multimeshes[agents_multimesh_index].get_used_instance_count();
        int multi_mesh_count = index_on_multimesh + 1;
        multimeshes_system.set_instance_count(agents_multimesh_index, multi_mesh_count);
        multimeshes_system.multimeshes[agents_multimesh_index].add_instance_to_buffer();

        Float3 position = Float3(position_xz.x, 1.0f, position_xz.y);
        Float3x3 basis = Float3x3::from_scale(scale);

        multimeshes_system.multimeshes[agents_multimesh_index].update_instance_position_basis(index_on_multimesh, position, basis);
        multimeshes_system.multimeshes[agents_multimesh_index].update_instance_color(index_on_multimesh, color);

        navigation_system.AddAgent(position_xz, agent_type, -1, speed);
        agent_colors.push_back(color);
        agent_group_ids.push_back(group_id);
        dynamic_agent_states.push_back(DynamicAgentState{
            .spawner_index = -1,
            .has_arrived = false,
            .wait_time_remaining = 0.0f});

        number_of_agents++;
    }

    Float2 NavigationTestsSystem::clamp_point_to_bounds(const Float2 &point, const Aabb &bounds, float margin)
    {
        float min_x = bounds.minX + margin;
        float max_x = bounds.maxX - margin;
        float min_y = bounds.minY + margin;
        float max_y = bounds.maxY - margin;
        if (min_x > max_x)
        {
            min_x = 0.5f * (bounds.minX + bounds.maxX);
            max_x = min_x;
        }
        if (min_y > max_y)
        {
            min_y = 0.5f * (bounds.minY + bounds.maxY);
            max_y = min_y;
        }
        return Float2(
            MathUtils::clamp(point.x, min_x, max_x),
            MathUtils::clamp(point.y, min_y, max_y));
    }

    Float2 NavigationTestsSystem::pick_walkable_offset_position(
        const Float2 &base_pos,
        const Float2 &offset,
        bool parent_walkable,
        const Aabb &bounds,
        float margin,
        NavMesh &nav_mesh)
    {
        if (!parent_walkable)
        {
            return clamp_point_to_bounds(base_pos + offset, bounds, margin);
        }

        Float2 candidate = clamp_point_to_bounds(base_pos + offset, bounds, margin);
        if (nav_mesh.FindWalkableTriangleForPoint(candidate) != -1)
        {
            return candidate;
        }

        candidate = clamp_point_to_bounds(base_pos + offset * 0.5f, bounds, margin);
        if (nav_mesh.FindWalkableTriangleForPoint(candidate) != -1)
        {
            return candidate;
        }

        candidate = clamp_point_to_bounds(base_pos - offset * 0.5f, bounds, margin);
        if (nav_mesh.FindWalkableTriangleForPoint(candidate) != -1)
        {
            return candidate;
        }

        return base_pos;
    }

    void NavigationTestsSystem::rescale_current_scene(
        float new_scale,
        NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system,
        vector<int> &selected_agents)
    {
        float clamped_new_scale = MathUtils::clamp(new_scale, 0.1f, 10.0f);
        if (!run_navigation_tests || current_scene_index == -1)
        {
            scene_scale = clamped_new_scale;
            return;
        }

        float old_scale = MathUtils::clamp(scene_scale, 0.1f, 10.0f);
        if (MathUtils::abs(clamped_new_scale - old_scale) <= 0.0001f)
        {
            return;
        }

        float linear_ratio = MathUtils::sqrt(clamped_new_scale) / MathUtils::sqrt(old_scale);
        agents_multimesh_dirty = true;

        // Snapshot live state
        vector<Agent> old_agents = navigation_system.agents;
        vector<Float2> old_positions = navigation_system.agentPositions;
        vector<Rgba> old_colors = agent_colors;
        vector<int> old_group_ids = agent_group_ids;
        vector<DynamicAgentState> old_dynamic_agent_states = dynamic_agent_states;
        vector<DynamicAgentSpawnerDefinition> old_dynamic_spawners = navigation_tests_scene.dynamic_agent_spawners;
        int old_dynamic_states_count = old_dynamic_agent_states.size();
        int old_dynamic_spawners_count = old_dynamic_spawners.size();
        int old_agents_count = old_agents.size();

        vector<bool> old_selected;
        old_selected.resize(old_agents_count);
        for (int i = 0; i < old_agents_count; i++)
        {
            old_selected[i] = false;
        }
        int selected_count = selected_agents.size();
        for (int i = 0; i < selected_count; i++)
        {
            int idx = selected_agents[i];
            if (idx >= 0 && idx < old_agents_count)
            {
                old_selected[idx] = true;
            }
        }

        vector<DynamicGateState> saved_gates = dynamic_gates;

        vector<RandomDynamicObstacle> saved_dynamic_obstacles = navigation_tests_scene.random_dynamic_obstacles;
        int saved_dynamic_obstacles_count = saved_dynamic_obstacles.size();
        for (int i = 0; i < saved_dynamic_obstacles_count; i++)
        {
            saved_dynamic_obstacles[i].center = saved_dynamic_obstacles[i].center * linear_ratio;
            saved_dynamic_obstacles[i].size.x *= linear_ratio;
            saved_dynamic_obstacles[i].size.z *= linear_ratio;
        }

        int old_obs_spawners_count = navigation_tests_scene.random_dynamic_obstacle_spawners.size();
        vector<float> saved_obstacle_timers;
        saved_obstacle_timers.resize(old_obs_spawners_count);
        for (int i = 0; i < old_obs_spawners_count; i++)
        {
            saved_obstacle_timers[i] = navigation_tests_scene.random_dynamic_obstacle_spawners[i].creation_time_passed;
        }

        Float2 saved_streaming_center = streaming_camera_center * linear_ratio;
        vector<int> saved_group_base_counts = group_base_counts;

        // Rebuild scaled world & obstacles cleanly from base scene properties
        scene_scale = clamped_new_scale;
        navigation_system.reset();
        multimeshes_system.reset(agents_multimesh_index);
        multimeshes_system.reset(obstacles_multimesh_index);
        dynamic_gates.clear();
        dynamic_agent_states.clear();
        dynamic_agent_pending_respawns.clear();
        navigation_tests_scene.reset();
        navigation_tests_scene.create_scene_properties(current_scene_index);
        group_base_counts = saved_group_base_counts;
        if (group_base_counts.size() == 0)
        {
            record_group_base_counts();
        }
        navigation_tests_scene.apply_scene_scale(scene_scale);

        int new_obs_spawners_count = navigation_tests_scene.random_dynamic_obstacle_spawners.size();
        for (int i = 0; i < new_obs_spawners_count; i++)
        {
            if (i < old_obs_spawners_count)
            {
                navigation_tests_scene.random_dynamic_obstacle_spawners[i].creation_time_passed = saved_obstacle_timers[i];
            }
        }

        if (navigation_tests_scene.streaming_enabled)
        {
            streaming_camera_center = saved_streaming_center;
            navigation_system.configure_streaming_tile_grid(
                navigation_tests_scene.streaming_tile_size,
                navigation_tests_scene.streaming_tile_cols,
                navigation_tests_scene.streaming_tile_rows,
                streaming_camera_center);
            navigation_tests_scene.has_manual_world_bounds = true;
            navigation_tests_scene.manual_world_bounds = navigation_system.worldBounds;
        }
        else
        {
            navigation_system.disable_streaming_tile_grid();
        }

        create_obstacle_meshes(multimeshes_system);
        create_navmesh_obstacles(navigation_system, godot_world);
        if (navigation_tests_scene.streaming_enabled)
        {
            sync_streaming_tile_obstacles(navigation_system, multimeshes_system);
        }

        int new_gates_count = dynamic_gates.size();
        int saved_gates_count = saved_gates.size();
        int obstacles_count = navigation_system.obstacles.size();
        int unextended_count = navigation_system.unextended_obstacles.size();
        bool gates_restored = false;
        for (int i = 0; i < new_gates_count; i++)
        {
            if (i < saved_gates_count)
            {
                dynamic_gates[i].is_open = saved_gates[i].is_open;
                dynamic_gates[i].time_passed = saved_gates[i].time_passed;
                int obs_idx = dynamic_gates[i].obstacle_index;
                if (obs_idx >= 0 && obs_idx < obstacles_count)
                {
                    navigation_system.obstacles[obs_idx].is_walkability_enabled = !dynamic_gates[i].is_open;
                }
                if (obs_idx >= 0 && obs_idx < unextended_count)
                {
                    navigation_system.unextended_obstacles[obs_idx].is_walkability_enabled = !dynamic_gates[i].is_open;
                }
                update_gate_mesh(multimeshes_system, dynamic_gates[i]);
                gates_restored = true;
            }
        }
        if (gates_restored)
        {
            multimeshes_system.set_buffer(obstacles_multimesh_index);
        }

        create_plane_mesh(godot_world, navigation_system.worldBounds);
        create_random_obstacles(navigation_system, godot_world, multimeshes_system);
        if (!navigation_tests_scene.streaming_enabled)
        {
            static_obstacles_offset = navigation_system.obstacles.size();
            static_obstacle_meshes_offset = multimeshes_system.multimeshes[obstacles_multimesh_index].get_used_instance_count();
            navigation_system.set_static_obstacles_count(static_obstacles_offset);
        }

        bool any_dynamic_obs_added = false;
        for (int i = 0; i < saved_dynamic_obstacles_count; i++)
        {
            Float2 obs_center = saved_dynamic_obstacles[i].center;
            Float3 obs_size = saved_dynamic_obstacles[i].size;
            float obs_rotation = saved_dynamic_obstacles[i].rotation;
            if (try_add_obstacle(
                    obs_center,
                    obs_size,
                    0.5f,
                    -obs_rotation,
                    false,
                    false,
                    navigation_system))
            {
                add_visible_obstacle(
                    multimeshes_system,
                    obs_center,
                    obs_rotation,
                    obs_size);
                navigation_tests_scene.random_dynamic_obstacles.push_back(saved_dynamic_obstacles[i]);
                any_dynamic_obs_added = true;
            }
        }
        if (any_dynamic_obs_added)
        {
            multimeshes_system.set_buffer(obstacles_multimesh_index);
        }

        refresh_navmesh(navigation_system, godot_world);

        // Rebuild agents in-place
        number_of_agents = 0;
        agent_colors.clear();
        agent_group_ids.clear();
        dynamic_agent_states.clear();
        selected_agents.clear();
        int old_colors_count = old_colors.size();
        int old_group_ids_count = old_group_ids.size();
        int agent_types_count = navigation_system.agentTypes.size();
        float bounds_w = MathUtils::max(0.01f, navigation_system.paddedWorldBounds.maxX - navigation_system.paddedWorldBounds.minX);
        float bounds_h = MathUtils::max(0.01f, navigation_system.paddedWorldBounds.maxY - navigation_system.paddedWorldBounds.minY);

        // 1. Non-scalable manual agents (group_id == -1)
        for (int i = 0; i < old_agents_count; i++)
        {
            int g_id = i < old_group_ids_count ? old_group_ids[i] : -1;
            if (g_id == -1)
            {
                int type_idx = old_agents[i].agentTypeIndex;
                if (type_idx >= 0 && type_idx < agent_types_count)
                {
                    bool is_static = navigation_system.agentTypes[type_idx].isStatic;
                    float diameter = 2.0f * navigation_system.agentTypes[type_idx].radius;
                    Float3 scale = is_static
                        ? Float3(diameter, diameter, diameter)
                        : Float3(diameter, 1.0f, diameter);
                    Rgba color = i < old_colors_count ? old_colors[i] : Rgba(1.0f, 1.0f, 1.0f, 1.0f);
                    Float2 new_pos = old_positions[i] * linear_ratio;
                    Float2 new_dest = old_agents[i].destination * linear_ratio;
                    if (!is_static && navigation_system.navMesh.FindWalkableTriangleForPoint(new_pos) == -1)
                    {
                        new_pos = navigation_system.navMesh.TryMoveToWalkableArea(new_pos).position;
                    }
                    bool was_moving =
                        old_agents[i].followingPath ||
                        old_agents[i].searchPathLater ||
                        old_agents[i].destinationUpdateNeeded;

                    int new_idx = number_of_agents;
                    create_agent(
                        new_pos,
                        scale,
                        color,
                        type_idx,
                        old_agents[i].speed,
                        -1,
                        navigation_system,
                        multimeshes_system);
                    navigation_system.agents[new_idx].finalVelocity = old_agents[i].finalVelocity;
                    navigation_system.agents[new_idx].destination = new_dest;
                    if (i < old_dynamic_states_count)
                    {
                        dynamic_agent_states[new_idx] = old_dynamic_agent_states[i];
                    }
                    if (!is_static && was_moving)
                    {
                        navigation_system.SetDestinationInstant(new_idx, new_dest);
                    }
                    if (old_selected[i])
                    {
                        selected_agents.push_back(new_idx);
                    }
                }
            }
        }

        // 2. Scalable crowd groups (group_id >= 0)
        int new_dynamic_spawners_count = navigation_tests_scene.dynamic_agent_spawners.size();
        int groups_count = group_base_counts.size();
        for (int g = 0; g < groups_count; g++)
        {
            vector<int> group_indices;
            for (int i = 0; i < old_agents_count; i++)
            {
                if (i < old_group_ids_count && old_group_ids[i] == g)
                {
                    group_indices.push_back(i);
                }
            }

            int current_count = group_indices.size();
            if (current_count > 0)
            {
                int target_count = MathUtils::max(1, MathUtils::round_to_int((float)group_base_counts[g] * clamped_new_scale));
                int first_old = group_indices[0];
                int rep_type_idx = old_agents[first_old].agentTypeIndex;
                if (rep_type_idx >= 0 && rep_type_idx < agent_types_count)
                {
                    float rep_radius = navigation_system.agentTypes[rep_type_idx].radius;
                    float clamp_margin = MathUtils::min(rep_radius, 0.25f * MathUtils::min(bounds_w, bounds_h));

                    if (target_count >= current_count)
                    {
                        // Subdivide (or 1-to-1 copy)
                        vector<int> copies_per_source;
                        SpatialParticleUtils::build_subdivision_counts(current_count, target_count, copies_per_source);

                        for (int k = 0; k < current_count; k++)
                        {
                            int old_i = group_indices[k];
                            int copies = copies_per_source[k];

                            int type_idx = old_agents[old_i].agentTypeIndex;
                            bool is_static = navigation_system.agentTypes[type_idx].isStatic;
                            float agent_radius = navigation_system.agentTypes[type_idx].radius;
                            float diameter = 2.0f * agent_radius;
                            Float3 scale = is_static
                                ? Float3(diameter, diameter, diameter)
                                : Float3(diameter, 1.0f, diameter);
                            Rgba color = old_i < old_colors_count ? old_colors[old_i] : Rgba(1.0f, 1.0f, 1.0f, 1.0f);
                            Float2 base_pos = clamp_point_to_bounds(
                                old_positions[old_i] * linear_ratio,
                                navigation_system.paddedWorldBounds,
                                clamp_margin);
                            Float2 base_dest = old_agents[old_i].destination * linear_ratio;
                            bool was_moving =
                                old_agents[old_i].followingPath ||
                                old_agents[old_i].searchPathLater ||
                                old_agents[old_i].destinationUpdateNeeded;
                            int old_spawner = old_i < old_dynamic_states_count ? old_dynamic_agent_states[old_i].spawner_index : -1;
                            bool has_dynamic_spawner = (old_spawner >= 0 && old_spawner < new_dynamic_spawners_count);
                            if (has_dynamic_spawner)
                            {
                                DynamicAgentSpawnerDefinition spawner = navigation_tests_scene.dynamic_agent_spawners[old_spawner];
                                base_dest = Float2(
                                    MathUtils::clamp(base_dest.x, spawner.destination_bounds.minX, spawner.destination_bounds.maxX),
                                    MathUtils::clamp(base_dest.y, spawner.destination_bounds.minY, spawner.destination_bounds.maxY));
                                bool was_in_old_spawn = false;
                                if (old_spawner < old_dynamic_spawners_count)
                                {
                                    Aabb old_sb = old_dynamic_spawners[old_spawner].spawn_bounds;
                                    was_in_old_spawn =
                                        old_positions[old_i].x >= old_sb.minX &&
                                        old_positions[old_i].x <= old_sb.maxX &&
                                        old_positions[old_i].y >= old_sb.minY &&
                                        old_positions[old_i].y <= old_sb.maxY;
                                }
                                if (!is_static && navigation_system.navMesh.FindWalkableTriangleForPoint(base_pos) == -1)
                                {
                                    Float2 snapped = navigation_system.navMesh.TryMoveToWalkableArea(base_pos).position;
                                    bool snapped_in_spawn =
                                        snapped.x >= spawner.spawn_bounds.minX &&
                                        snapped.x <= spawner.spawn_bounds.maxX &&
                                        snapped.y >= spawner.spawn_bounds.minY &&
                                        snapped.y <= spawner.spawn_bounds.maxY;
                                    if (spawner.use_spawn_grid_cells &&
                                        spawner.spawn_grid_cols > 0 &&
                                        spawner.spawn_grid_rows > 0 &&
                                        was_in_old_spawn &&
                                        !snapped_in_spawn)
                                    {
                                        float cell_w = (spawner.spawn_bounds.maxX - spawner.spawn_bounds.minX) / (float)spawner.spawn_grid_cols;
                                        float cell_h = (spawner.spawn_bounds.maxY - spawner.spawn_bounds.minY) / (float)spawner.spawn_grid_rows;
                                        float best_cell_dist_sqr = MathUtils::FLOAT_MAX_VALUE;
                                        bool found_cell = false;
                                        Float2 best_cell_pos = snapped;
                                        for (int r = 0; r < spawner.spawn_grid_rows; r++)
                                        {
                                            for (int col = 0; col < spawner.spawn_grid_cols; col++)
                                            {
                                                Float2 cell_center = Float2(
                                                    spawner.spawn_bounds.minX + ((float)col + 0.5f) * cell_w,
                                                    spawner.spawn_bounds.minY + ((float)r + 0.5f) * cell_h);
                                                float d_sqr = (cell_center - base_pos).length_squared();
                                                if (d_sqr < best_cell_dist_sqr &&
                                                    navigation_system.navMesh.FindWalkableTriangleForPoint(cell_center) != -1)
                                                {
                                                    best_cell_dist_sqr = d_sqr;
                                                    best_cell_pos = cell_center;
                                                    found_cell = true;
                                                }
                                            }
                                        }
                                        base_pos = found_cell
                                            ? best_cell_pos
                                            : sample_dynamic_spawn_position(spawner, agent_radius, navigation_system.navMesh);
                                    }
                                    else
                                    {
                                        base_pos = snapped;
                                    }
                                }
                            }
                            else if (!is_static && navigation_system.navMesh.FindWalkableTriangleForPoint(base_pos) == -1)
                            {
                                base_pos = navigation_system.navMesh.TryMoveToWalkableArea(base_pos).position;
                            }
                            bool parent_walkable =
                                (navigation_system.navMesh.FindWalkableTriangleForPoint(base_pos) != -1);

                            for (int c = 0; c < copies; c++)
                            {
                                Float2 spawn_pos = base_pos;
                                if (copies > 1)
                                {
                                    Float2 offset = SpatialParticleUtils::compute_subdivision_offset(k, c, copies, agent_radius);
                                    if (offset.x != 0.0f || offset.y != 0.0f)
                                    {
                                        spawn_pos = pick_walkable_offset_position(
                                            base_pos,
                                            offset,
                                            parent_walkable,
                                            navigation_system.paddedWorldBounds,
                                            clamp_margin,
                                            navigation_system.navMesh);
                                    }
                                }

                                Float2 child_dest = base_dest;
                                if (has_dynamic_spawner && copies > 1 && c > 0)
                                {
                                    DynamicAgentSpawnerDefinition spawner = navigation_tests_scene.dynamic_agent_spawners[old_spawner];
                                    if (spawner.destination_bounds.minX < spawner.destination_bounds.maxX ||
                                        spawner.destination_bounds.minY < spawner.destination_bounds.maxY)
                                    {
                                        child_dest = sample_dynamic_destination(spawner);
                                    }
                                }

                                int new_idx = number_of_agents;
                                create_agent(
                                    spawn_pos,
                                    scale,
                                    color,
                                    type_idx,
                                    old_agents[old_i].speed,
                                    g,
                                    navigation_system,
                                    multimeshes_system);
                                navigation_system.agents[new_idx].finalVelocity = old_agents[old_i].finalVelocity;
                                navigation_system.agents[new_idx].destination = child_dest;
                                if (old_i < old_dynamic_states_count)
                                {
                                    dynamic_agent_states[new_idx] = old_dynamic_agent_states[old_i];
                                }
                                if (has_dynamic_spawner)
                                {
                                    DynamicAgentSpawnerDefinition spawner = navigation_tests_scene.dynamic_agent_spawners[old_spawner];
                                    bool in_removal_zone = !spawner.use_removal_zone ||
                                        (spawn_pos.x >= spawner.removal_zone_bounds.minX &&
                                         spawn_pos.x <= spawner.removal_zone_bounds.maxX &&
                                         spawn_pos.y >= spawner.removal_zone_bounds.minY &&
                                         spawn_pos.y <= spawner.removal_zone_bounds.maxY);
                                    if (!is_static && (was_moving || !in_removal_zone))
                                    {
                                        navigation_system.SetDestination(new_idx, child_dest);
                                        dynamic_agent_states[new_idx].has_arrived = false;
                                        dynamic_agent_states[new_idx].wait_time_remaining = 0.0f;
                                    }
                                }
                                else if (!is_static && was_moving)
                                {
                                    navigation_system.SetDestination(new_idx, child_dest);
                                }
                                if (old_selected[old_i])
                                {
                                    selected_agents.push_back(new_idx);
                                }
                            }
                        }
                    }
                    else
                    {
                        // Spatial merge via generalized 2D Morton clustering
                        vector<SpatialParticleCluster> merge_clusters;
                        SpatialParticleUtils::build_count_merge_clusters(
                            old_positions,
                            group_indices,
                            target_count,
                            merge_clusters);
                        int merge_clusters_count = merge_clusters.size();

                        for (int m = 0; m < merge_clusters_count; m++)
                        {
                            int cursor = merge_clusters[m].member_start;
                            int chunk_size = merge_clusters[m].member_count;

                            if (chunk_size > 0)
                            {
                                Float2 sum_pos = Float2(0.0f, 0.0f);
                                Float2 sum_dest = Float2(0.0f, 0.0f);
                                Float2 sum_vel = Float2(0.0f, 0.0f);
                                int moving_count = 0;
                                bool any_selected = false;

                                for (int c = 0; c < chunk_size; c++)
                                {
                                    int old_i = group_indices[cursor + c];
                                    sum_pos = sum_pos + (old_positions[old_i] * linear_ratio);
                                    sum_dest = sum_dest + (old_agents[old_i].destination * linear_ratio);
                                    sum_vel = sum_vel + old_agents[old_i].finalVelocity;
                                    bool was_moving =
                                        old_agents[old_i].followingPath ||
                                        old_agents[old_i].searchPathLater ||
                                        old_agents[old_i].destinationUpdateNeeded;
                                    if (was_moving)
                                    {
                                        moving_count++;
                                    }
                                    if (old_selected[old_i])
                                    {
                                        any_selected = true;
                                    }
                                }

                                float inv_chunk = 1.0f / (float)chunk_size;
                                Float2 merged_pos = clamp_point_to_bounds(
                                    sum_pos * inv_chunk,
                                    navigation_system.paddedWorldBounds,
                                    clamp_margin);
                                Float2 merged_dest = sum_dest * inv_chunk;
                                Float2 merged_vel = sum_vel * inv_chunk;
                                int rep_idx = group_indices[cursor + chunk_size / 2];
                                int rep_spawner = rep_idx < old_dynamic_states_count ? old_dynamic_agent_states[rep_idx].spawner_index : -1;
                                bool has_dynamic_spawner = (rep_spawner >= 0 && rep_spawner < new_dynamic_spawners_count);
                                bool all_in_old_spawn = has_dynamic_spawner && rep_spawner < old_dynamic_spawners_count;
                                if (all_in_old_spawn)
                                {
                                    Aabb old_sb = old_dynamic_spawners[rep_spawner].spawn_bounds;
                                    for (int c = 0; c < chunk_size; c++)
                                    {
                                        int old_i = group_indices[cursor + c];
                                        if (old_positions[old_i].x < old_sb.minX ||
                                            old_positions[old_i].x > old_sb.maxX ||
                                            old_positions[old_i].y < old_sb.minY ||
                                            old_positions[old_i].y > old_sb.maxY)
                                        {
                                            all_in_old_spawn = false;
                                        }
                                    }
                                }

                                int type_idx = old_agents[rep_idx].agentTypeIndex;
                                bool is_static = navigation_system.agentTypes[type_idx].isStatic;
                                float rep_agent_radius = navigation_system.agentTypes[type_idx].radius;

                                if (navigation_system.navMesh.FindWalkableTriangleForPoint(merged_pos) == -1)
                                {
                                    bool found_walkable = false;
                                    float best_dist_sqr = MathUtils::FLOAT_MAX_VALUE;
                                    Float2 best_pos = clamp_point_to_bounds(
                                        old_positions[rep_idx] * linear_ratio,
                                        navigation_system.paddedWorldBounds,
                                        clamp_margin);
                                    for (int c = 0; c < chunk_size; c++)
                                    {
                                        int old_i = group_indices[cursor + c];
                                        Float2 cand = clamp_point_to_bounds(
                                            old_positions[old_i] * linear_ratio,
                                            navigation_system.paddedWorldBounds,
                                            clamp_margin);
                                        if (navigation_system.navMesh.FindWalkableTriangleForPoint(cand) != -1)
                                        {
                                            bool cand_allowed = true;
                                            if (has_dynamic_spawner && all_in_old_spawn)
                                            {
                                                Aabb new_sb = navigation_tests_scene.dynamic_agent_spawners[rep_spawner].spawn_bounds;
                                                cand_allowed =
                                                    cand.x >= new_sb.minX &&
                                                    cand.x <= new_sb.maxX &&
                                                    cand.y >= new_sb.minY &&
                                                    cand.y <= new_sb.maxY;
                                            }
                                            if (cand_allowed)
                                            {
                                                float d_sqr = (cand - merged_pos).length_squared();
                                                if (!found_walkable || d_sqr < best_dist_sqr)
                                                {
                                                    found_walkable = true;
                                                    best_dist_sqr = d_sqr;
                                                    best_pos = cand;
                                                }
                                            }
                                        }
                                    }
                                    if (!found_walkable && !is_static)
                                    {
                                        Float2 snapped = navigation_system.navMesh.TryMoveToWalkableArea(best_pos).position;
                                        if (has_dynamic_spawner)
                                        {
                                            DynamicAgentSpawnerDefinition spawner = navigation_tests_scene.dynamic_agent_spawners[rep_spawner];
                                            bool snapped_in_spawn =
                                                snapped.x >= spawner.spawn_bounds.minX &&
                                                snapped.x <= spawner.spawn_bounds.maxX &&
                                                snapped.y >= spawner.spawn_bounds.minY &&
                                                snapped.y <= spawner.spawn_bounds.maxY;
                                            if (spawner.use_spawn_grid_cells &&
                                                spawner.spawn_grid_cols > 0 &&
                                                spawner.spawn_grid_rows > 0 &&
                                                all_in_old_spawn &&
                                                !snapped_in_spawn)
                                            {
                                                float cell_w = (spawner.spawn_bounds.maxX - spawner.spawn_bounds.minX) / (float)spawner.spawn_grid_cols;
                                                float cell_h = (spawner.spawn_bounds.maxY - spawner.spawn_bounds.minY) / (float)spawner.spawn_grid_rows;
                                                float best_cell_dist_sqr = MathUtils::FLOAT_MAX_VALUE;
                                                bool found_cell = false;
                                                Float2 best_cell_pos = snapped;
                                                for (int r = 0; r < spawner.spawn_grid_rows; r++)
                                                {
                                                    for (int col = 0; col < spawner.spawn_grid_cols; col++)
                                                    {
                                                        Float2 cell_center = Float2(
                                                            spawner.spawn_bounds.minX + ((float)col + 0.5f) * cell_w,
                                                            spawner.spawn_bounds.minY + ((float)r + 0.5f) * cell_h);
                                                        float d_sqr = (cell_center - merged_pos).length_squared();
                                                        if (d_sqr < best_cell_dist_sqr &&
                                                            navigation_system.navMesh.FindWalkableTriangleForPoint(cell_center) != -1)
                                                        {
                                                            best_cell_dist_sqr = d_sqr;
                                                            best_cell_pos = cell_center;
                                                            found_cell = true;
                                                        }
                                                    }
                                                }
                                                best_pos = found_cell
                                                    ? best_cell_pos
                                                    : sample_dynamic_spawn_position(spawner, rep_agent_radius, navigation_system.navMesh);
                                            }
                                            else
                                            {
                                                best_pos = snapped;
                                            }
                                        }
                                        else
                                        {
                                            best_pos = snapped;
                                        }
                                    }
                                    merged_pos = best_pos;
                                }

                                if (has_dynamic_spawner)
                                {
                                    DynamicAgentSpawnerDefinition spawner = navigation_tests_scene.dynamic_agent_spawners[rep_spawner];
                                    merged_dest = Float2(
                                        MathUtils::clamp(merged_dest.x, spawner.destination_bounds.minX, spawner.destination_bounds.maxX),
                                        MathUtils::clamp(merged_dest.y, spawner.destination_bounds.minY, spawner.destination_bounds.maxY));
                                }

                                float diameter = 2.0f * rep_agent_radius;
                                Float3 scale = is_static
                                    ? Float3(diameter, diameter, diameter)
                                    : Float3(diameter, 1.0f, diameter);
                                Rgba color = rep_idx < old_colors_count ? old_colors[rep_idx] : Rgba(1.0f, 1.0f, 1.0f, 1.0f);

                                int new_idx = number_of_agents;
                                create_agent(
                                    merged_pos,
                                    scale,
                                    color,
                                    type_idx,
                                    old_agents[rep_idx].speed,
                                    g,
                                    navigation_system,
                                    multimeshes_system);
                                navigation_system.agents[new_idx].finalVelocity = merged_vel;
                                navigation_system.agents[new_idx].destination = merged_dest;
                                if (rep_idx < old_dynamic_states_count)
                                {
                                    dynamic_agent_states[new_idx] = old_dynamic_agent_states[rep_idx];
                                }
                                if (has_dynamic_spawner)
                                {
                                    DynamicAgentSpawnerDefinition spawner = navigation_tests_scene.dynamic_agent_spawners[rep_spawner];
                                    bool in_removal_zone = !spawner.use_removal_zone ||
                                        (merged_pos.x >= spawner.removal_zone_bounds.minX &&
                                         merged_pos.x <= spawner.removal_zone_bounds.maxX &&
                                         merged_pos.y >= spawner.removal_zone_bounds.minY &&
                                         merged_pos.y <= spawner.removal_zone_bounds.maxY);
                                    if (!is_static && (moving_count > 0 || !in_removal_zone))
                                    {
                                        navigation_system.SetDestination(new_idx, merged_dest);
                                        dynamic_agent_states[new_idx].has_arrived = false;
                                        dynamic_agent_states[new_idx].wait_time_remaining = 0.0f;
                                    }
                                }
                                else if (!is_static && moving_count > 0)
                                {
                                    navigation_system.SetDestination(new_idx, merged_dest);
                                }
                                if (any_selected)
                                {
                                    selected_agents.push_back(new_idx);
                                }
                            }
                        }
                    }
                }
            }
        }

        multimeshes_system.set_buffer(agents_multimesh_index);
        scene_just_rescaled = true;
        last_rescale_linear_ratio = linear_ratio;
    }

    void NavigationTestsSystem::set_scene_to_load(
        int scene_index,
        NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system)
    {
        reset(navigation_system, godot_world, multimeshes_system, false);

        run_navigation_tests = true;
        current_scene_index = scene_index;
        create_all(navigation_system, godot_world, multimeshes_system);
        scene_just_loaded = true;
    }

    void NavigationTestsSystem::reset(
        NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system,
        bool reset_plane_nav_mesh_drawer)
    {
        if (current_scene_index != -1)
        {
            navigation_system.reset();
            multimeshes_system.reset(agents_multimesh_index);
            multimeshes_system.reset(obstacles_multimesh_index);
            if (plane_mesh_instance_index != -1)
            {
                godot_world.destroy_mesh_instance(plane_mesh_instance_index);
                plane_mesh_instance_index = -1;
            }

            if (reset_plane_nav_mesh_drawer)
            {
                plane_nav_mesh_drawer.reset(godot_world);
            }

            navigation_tests_scene.reset();
            dynamic_gates.clear();
            dynamic_agent_states.clear();
            dynamic_agent_pending_respawns.clear();

            current_scene_index = -1;
            number_of_agents = 0;
            static_obstacles_offset = 0;
            static_obstacle_meshes_offset = 0;
            streaming_camera_center = Float2(0.0f, 0.0f);
            had_agent_removals = false;
            last_agent_removals_new_indices.clear();
            agent_colors.clear();
            agent_group_ids.clear();
            group_base_counts.clear();
            last_synced_agent_positions.clear();
            agents_multimesh_dirty = true;
            scene_just_rescaled = false;
            last_rescale_linear_ratio = 1.0f;
        }

        run_navigation_tests = false;
    }
}
