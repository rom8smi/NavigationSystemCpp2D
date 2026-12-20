#include "demo_interaction_system.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/float_3x3.hpp"
#include "rts/navigation/crowd_solver_mode.hpp"
#include "rts/navigation_demo/navigation_tests/navigation_tests_scene_indices.hpp"

namespace rts
{
    DemoInteractionSystem::DemoInteractionSystem()
    {
        quad_mesh_index = -1;
        circle_mesh_index = -1;
        selection_marks_multimesh_index = -1;
        paths_multimesh_index = -1;
        target_capsule_mesh_index = -1;
        target_material_index = -1;
        target_mesh_instance_index = -1;

        has_selection_rect_ui = false;
        is_selecting = false;
        is_box_selecting = false;
        prev_left_pressed = false;
        prev_right_pressed = false;
        right_started_over_ui = false;
        drag_start_screen = Float2(0.0f, 0.0f);

        is_paused = false;
        step_once_requested = false;
        control_selected_agents = false;
        cached_path_solver_mode = -1;
        show_paths = false;
        show_nav_mesh = true;
        show_obstacles = true;
        has_manual_target = false;
        manual_target_position = Float2(0.0f, 0.0f);
        manual_control_speed = 10.0f;
        drag_threshold_px = 6.0f;
    }

    void DemoInteractionSystem::start(GodotWorld &godot_world, MultimeshesSystem &multimeshes_system)
    {
        quad_mesh_index = godot_world.create_quad_mesh_xz(1.0f, 1.0f, true);
        Mesh circle_mesh = create_unit_circle_mesh_xz(24);
        circle_mesh_index = godot_world.create_rts_mesh(circle_mesh);

        int vertex_color_material = godot_world.create_standard_material(
            Rgba(1.0f, 1.0f, 1.0f, 1.0f),
            true,
            false,
            true,
            false,
            false);

        selection_marks_multimesh_index = multimeshes_system.create_multimesh(
            godot_world,
            circle_mesh_index,
            true,
            false,
            10,
            false);
        multimeshes_system.set_lod_bias(selection_marks_multimesh_index, 0.0f);
        multimeshes_system.set_ignore_culling(selection_marks_multimesh_index, true);
        multimeshes_system.set_material_override(godot_world, selection_marks_multimesh_index, vertex_color_material);

        paths_multimesh_index = multimeshes_system.create_multimesh(
            godot_world,
            quad_mesh_index,
            true,
            false,
            10,
            false);
        multimeshes_system.set_lod_bias(paths_multimesh_index, 0.0f);
        multimeshes_system.set_ignore_culling(paths_multimesh_index, true);
        multimeshes_system.set_material_override(godot_world, paths_multimesh_index, vertex_color_material);

        target_capsule_mesh_index = godot_world.create_capsule_mesh(0.6f, 2.0f);
        target_material_index = godot_world.create_standard_material(
            Rgba(1.0f, 0.1f, 0.8f, 1.0f),
            true,
            false,
            false,
            false,
            false);
        target_mesh_instance_index = godot_world.create_mesh_instance(target_capsule_mesh_index);
        godot_world.set_mesh_instance_material_override(target_mesh_instance_index, target_material_index);
        godot_world.set_mesh_instance_visible(target_mesh_instance_index, false);
    }

    void DemoInteractionSystem::create_selection_rect_ui(GodotUIRenderer &ui_renderer)
    {
        selection_rect_ui.create(ui_renderer);
        selection_rect_ui.set_color(ui_renderer, Rgba(1.0f, 1.0f, 1.0f, 0.35f));
        selection_rect_ui.set_visible(ui_renderer, false);
        has_selection_rect_ui = true;
    }

    void DemoInteractionSystem::on_scene_loaded(
        const NavigationTestsSystem &navigation_tests_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system,
        GodotUIRenderer &ui_renderer)
    {
        selected_agents.clear();
        render_path_points.clear();
        render_path_starts.clear();
        render_path_counts.clear();
        trace_waypoint_buffer.clear();
        cached_path_points.clear();
        cached_path_starts.clear();
        cached_path_counts.clear();
        cached_path_destinations.clear();
        is_selecting = false;
        is_box_selecting = false;
        update_selection_rect_ui(ui_renderer, Float2(0.0f, 0.0f), Float2(0.0f, 0.0f), false);

        is_paused = navigation_tests_system.navigation_tests_scene.starts_paused;
        step_once_requested = false;
        control_selected_agents =
            navigation_tests_system.current_scene_index == NavigationTestsSceneIndices::MANUAL_AGENT_CONTROLLER;
        show_paths = navigation_tests_system.navigation_tests_scene.default_show_paths;
        show_obstacles = navigation_tests_system.navigation_tests_scene.default_show_obstacles;
        has_manual_target = navigation_tests_system.navigation_tests_scene.has_manual_target;
        manual_target_position = navigation_tests_system.navigation_tests_scene.manual_target_position;

        if (selection_marks_multimesh_index != -1)
        {
            multimeshes_system.reset(selection_marks_multimesh_index);
        }
        if (paths_multimesh_index != -1)
        {
            multimeshes_system.reset(paths_multimesh_index);
        }
        if (target_mesh_instance_index != -1)
        {
            if (has_manual_target)
            {
                godot_world.set_mesh_instance_position(
                    target_mesh_instance_index,
                    Float3(manual_target_position.x, 1.0f, manual_target_position.y));
                godot_world.set_mesh_instance_visible(target_mesh_instance_index, true);
            }
            else
            {
                godot_world.set_mesh_instance_visible(target_mesh_instance_index, false);
            }
        }
    }

    void DemoInteractionSystem::on_scene_rescaled(
        float linear_ratio,
        const NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system)
    {
        cached_path_points.clear();
        cached_path_starts.clear();
        cached_path_counts.clear();
        cached_path_destinations.clear();

        if (has_manual_target)
        {
            manual_target_position = manual_target_position * linear_ratio;
            if (target_mesh_instance_index != -1)
            {
                godot_world.set_mesh_instance_position(
                    target_mesh_instance_index,
                    Float3(manual_target_position.x, 1.0f, manual_target_position.y));
            }
        }

        update_visuals(navigation_system, godot_world, multimeshes_system);
    }

    void DemoInteractionSystem::reset(
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system,
        GodotUIRenderer &ui_renderer)
    {
        selected_agents.clear();
        render_path_points.clear();
        render_path_starts.clear();
        render_path_counts.clear();
        trace_waypoint_buffer.clear();
        cached_path_points.clear();
        cached_path_starts.clear();
        cached_path_counts.clear();
        cached_path_destinations.clear();
        cached_path_solver_mode = -1;
        is_selecting = false;
        is_box_selecting = false;
        prev_left_pressed = false;
        prev_right_pressed = false;
        right_started_over_ui = false;
        is_paused = false;
        step_once_requested = false;
        control_selected_agents = false;
        show_paths = false;
        has_manual_target = false;
        manual_target_position = Float2(0.0f, 0.0f);

        update_selection_rect_ui(ui_renderer, Float2(0.0f, 0.0f), Float2(0.0f, 0.0f), false);

        if (selection_marks_multimesh_index != -1)
        {
            multimeshes_system.reset(selection_marks_multimesh_index);
        }
        if (paths_multimesh_index != -1)
        {
            multimeshes_system.reset(paths_multimesh_index);
        }
        if (target_mesh_instance_index != -1)
        {
            godot_world.set_mesh_instance_visible(target_mesh_instance_index, false);
        }
    }

    void DemoInteractionSystem::remap_selected_agents(const vector<int> &new_indices)
    {
        int new_indices_count = new_indices.size();
        int selected_count = selected_agents.size();
        vector<int> remapped;

        for (int i = 0; i < selected_count; i++)
        {
            int old_index = selected_agents[i];
            if (old_index >= 0 && old_index < new_indices_count)
            {
                int mapped = new_indices[old_index];
                if (mapped != -1)
                {
                    remapped.push_back(mapped);
                }
            }
        }

        selected_agents = remapped;

        int max_new_idx = -1;
        for (int i = 0; i < new_indices_count; i++)
        {
            if (new_indices[i] > max_new_idx)
            {
                max_new_idx = new_indices[i];
            }
        }
        int prev_cached_count = cached_path_starts.size();
        if (max_new_idx < 0 || prev_cached_count == 0)
        {
            cached_path_points.clear();
            cached_path_starts.clear();
            cached_path_counts.clear();
            cached_path_destinations.clear();
        }
        else
        {
            vector<int> new_cached_starts;
            vector<int> new_cached_counts;
            vector<Float2> new_cached_destinations;
            new_cached_starts.resize(max_new_idx + 1);
            new_cached_counts.resize(max_new_idx + 1);
            new_cached_destinations.resize(max_new_idx + 1);
            for (int i = 0; i <= max_new_idx; i++)
            {
                new_cached_starts[i] = -1;
                new_cached_counts[i] = 0;
                new_cached_destinations[i] = Float2(0.0f, 0.0f);
            }
            for (int i = 0; i < new_indices_count; i++)
            {
                int mapped = new_indices[i];
                if (mapped >= 0 && i < prev_cached_count)
                {
                    new_cached_starts[mapped] = cached_path_starts[i];
                    new_cached_counts[mapped] = cached_path_counts[i];
                    new_cached_destinations[mapped] = cached_path_destinations[i];
                }
            }
            cached_path_starts = new_cached_starts;
            cached_path_counts = new_cached_counts;
            cached_path_destinations = new_cached_destinations;
        }
    }

    void DemoInteractionSystem::process_input(
        NavigationSystem &navigation_system,
        NavigationTestsSystem &navigation_tests_system,
        const DemoCameraController &camera_controller,
        GodotWorld &godot_world,
        GodotUIRenderer &ui_renderer,
        MultimeshesSystem &multimeshes_system,
        const MouseMotion &mouse_motion,
        const InputState &input_state,
        bool pointer_over_ui,
        float delta)
    {
        if (mouse_motion.left_mouse_button_pressed)
        {
            if (!prev_left_pressed)
            {
                if (!pointer_over_ui)
                {
                    is_selecting = true;
                    is_box_selecting = false;
                    drag_start_screen = mouse_motion.screen_position;
                }
            }
            else if (is_selecting)
            {
                float dist_sqr = (mouse_motion.screen_position - drag_start_screen).length_squared();
                if (!is_box_selecting && dist_sqr > drag_threshold_px * drag_threshold_px)
                {
                    is_box_selecting = true;
                }

                if (is_box_selecting)
                {
                    update_selection_rect_ui(ui_renderer, drag_start_screen, mouse_motion.screen_position, true);
                }
            }
        }
        else if (prev_left_pressed && is_selecting)
        {
            if (is_box_selecting)
            {
                select_by_box(drag_start_screen, mouse_motion.screen_position, navigation_system, godot_world);
                update_selection_rect_ui(ui_renderer, Float2(0.0f, 0.0f), Float2(0.0f, 0.0f), false);
            }
            else if (!pointer_over_ui)
            {
                select_by_click(mouse_motion.screen_position, navigation_system, camera_controller, godot_world);
            }

            is_selecting = false;
            is_box_selecting = false;
        }
        prev_left_pressed = mouse_motion.left_mouse_button_pressed;

        if (mouse_motion.right_mouse_button_pressed)
        {
            if (!prev_right_pressed)
            {
                right_started_over_ui = pointer_over_ui;
            }
        }
        else if (prev_right_pressed)
        {
            if (!right_started_over_ui && !pointer_over_ui && !camera_controller.rmb_dragged_this_press && selected_agents.size() > 0)
            {
                Float2 world_dest = godot_world.screen_to_world_xz(mouse_motion.screen_position);
                move_selected_agents(world_dest, navigation_system);
            }
            right_started_over_ui = false;
        }
        prev_right_pressed = mouse_motion.right_mouse_button_pressed;

        if (control_selected_agents)
        {
            update_manual_agent_controls(navigation_system, navigation_tests_system, input_state, delta);
        }

        update_visuals(navigation_system, godot_world, multimeshes_system);
    }

    void DemoInteractionSystem::update_selection_rect_ui(
        GodotUIRenderer &ui_renderer,
        const Float2 &a,
        const Float2 &b,
        bool visible)
    {
        if (!has_selection_rect_ui)
        {
            return;
        }

        if (visible)
        {
            Float2 min_pos = Float2(MathUtils::min(a.x, b.x), MathUtils::min(a.y, b.y));
            Float2 max_pos = Float2(MathUtils::max(a.x, b.x), MathUtils::max(a.y, b.y));
            selection_rect_ui.set_bounds(ui_renderer, min_pos, max_pos);
            selection_rect_ui.set_visible(ui_renderer, true);
        }
        else
        {
            selection_rect_ui.set_visible(ui_renderer, false);
        }
    }

    void DemoInteractionSystem::select_by_click(
        const Float2 &screen_position,
        NavigationSystem &navigation_system,
        const DemoCameraController &camera_controller,
        GodotWorld &godot_world)
    {
        selected_agents.clear();
        Float2 world_click = godot_world.screen_to_world_xz(screen_position);

        int agents_count = navigation_system.agents.size();
        int best_agent = -1;
        float best_dist_sqr = MathUtils::FLOAT_MAX_VALUE;
        float scale_pad = camera_controller.camera_size * 0.015f;

        for (int i = 0; i < agents_count; i++)
        {
            int agent_type = navigation_system.agents[i].agentTypeIndex;
            if (!navigation_system.agentTypes[agent_type].isStatic)
            {
                float radius = navigation_system.agentTypes[agent_type].radius;
                float pick_radius = MathUtils::max(radius * 1.8f, scale_pad);
                float dist_sqr = (navigation_system.agentPositions[i] - world_click).length_squared();
                if (dist_sqr <= pick_radius * pick_radius && dist_sqr < best_dist_sqr)
                {
                    best_dist_sqr = dist_sqr;
                    best_agent = i;
                }
            }
        }

        if (best_agent != -1)
        {
            selected_agents.push_back(best_agent);
        }
    }

    void DemoInteractionSystem::select_by_box(
        const Float2 &a,
        const Float2 &b,
        NavigationSystem &navigation_system,
        GodotWorld &godot_world)
    {
        selected_agents.clear();

        float min_x = MathUtils::min(a.x, b.x);
        float max_x = MathUtils::max(a.x, b.x);
        float min_y = MathUtils::min(a.y, b.y);
        float max_y = MathUtils::max(a.y, b.y);

        int agents_count = navigation_system.agents.size();
        for (int i = 0; i < agents_count; i++)
        {
            int agent_type = navigation_system.agents[i].agentTypeIndex;
            if (!navigation_system.agentTypes[agent_type].isStatic)
            {
                Float2 world_pos = navigation_system.agentPositions[i];
                Float2 screen_pos = godot_world.world_to_screen_position(Float3(world_pos.x, 0.0f, world_pos.y));
                if (screen_pos.x >= min_x && screen_pos.x <= max_x &&
                    screen_pos.y >= min_y && screen_pos.y <= max_y)
                {
                    selected_agents.push_back(i);
                }
            }
        }
    }

    void DemoInteractionSystem::move_selected_agents(
        const Float2 &world_destination,
        NavigationSystem &navigation_system)
    {
        int selected_count = selected_agents.size();
        if (selected_count == 0)
        {
            return;
        }

        if (selected_count == 1)
        {
            int idx = selected_agents[0];
            if (idx >= 0 && idx < (int)navigation_system.agents.size())
            {
                navigation_system.SetDestinationInstant(idx, world_destination);
                if (has_manual_target)
                {
                    manual_target_position = world_destination;
                }
            }
            return;
        }

        float max_radius = 0.5f;
        for (int i = 0; i < selected_count; i++)
        {
            int idx = selected_agents[i];
            if (idx >= 0 && idx < (int)navigation_system.agents.size())
            {
                int type_idx = navigation_system.agents[idx].agentTypeIndex;
                max_radius = MathUtils::max(max_radius, navigation_system.agentTypes[type_idx].radius);
            }
        }

        float spacing = max_radius * 2.4f;
        int grid_cols = 1;
        while (grid_cols < selected_count && (long long)grid_cols * (long long)grid_cols < (long long)selected_count)
        {
            grid_cols++;
        }
        int grid_rows = (selected_count + grid_cols - 1) / grid_cols;
        float offset_x = 0.5f * (grid_cols - 1) * spacing;
        float offset_y = 0.5f * (grid_rows - 1) * spacing;

        for (int i = 0; i < selected_count; i++)
        {
            int idx = selected_agents[i];
            if (idx >= 0 && idx < (int)navigation_system.agents.size())
            {
                int col = i % grid_cols;
                int row = i / grid_cols;
                Float2 dest = Float2(
                    world_destination.x + col * spacing - offset_x,
                    world_destination.y + row * spacing - offset_y);
                navigation_system.SetDestinationInstant(idx, dest);
            }
        }

        if (has_manual_target)
        {
            manual_target_position = world_destination;
        }
    }

    void DemoInteractionSystem::update_manual_agent_controls(
        NavigationSystem &navigation_system,
        const NavigationTestsSystem &navigation_tests_system,
        const InputState &input_state,
        float delta)
    {
        int agents_count = navigation_system.agents.size();
        if (agents_count == 0)
        {
            return;
        }

        vector<int> target_indices;
        int selected_count = selected_agents.size();
        if (selected_count > 0)
        {
            target_indices = selected_agents;
        }
        else
        {
            int first_dynamic = -1;
            for (int i = 0; i < agents_count; i++)
            {
                int type_idx = navigation_system.agents[i].agentTypeIndex;
                if (!navigation_system.agentTypes[type_idx].isStatic)
                {
                    first_dynamic = i;
                    break;
                }
            }
            if (first_dynamic == -1)
            {
                return;
            }
            target_indices.push_back(first_dynamic);
        }

        float arrow_x = 0.0f;
        float arrow_z = 0.0f;
        if (input_state.key_left)
        {
            arrow_x -= 1.0f;
        }
        if (input_state.key_right)
        {
            arrow_x += 1.0f;
        }
        if (input_state.key_up)
        {
            arrow_z -= 1.0f;
        }
        if (input_state.key_down)
        {
            arrow_z += 1.0f;
        }

        float wasd_x = 0.0f;
        float wasd_z = 0.0f;
        if (input_state.key_a)
        {
            wasd_x -= 1.0f;
        }
        if (input_state.key_d)
        {
            wasd_x += 1.0f;
        }
        if (input_state.key_w)
        {
            wasd_z -= 1.0f;
        }
        if (input_state.key_s)
        {
            wasd_z += 1.0f;
        }

        int targets_count = target_indices.size();

        // Arrows without Shift move selected/first agent
        if (!input_state.key_shift && (arrow_x != 0.0f || arrow_z != 0.0f))
        {
            Float2 move_delta = Float2(arrow_x, arrow_z) * (manual_control_speed * delta);
            for (int i = 0; i < targets_count; i++)
            {
                int idx = target_indices[i];
                if (idx >= 0 && idx < agents_count)
                {
                    int type_idx = navigation_system.agents[idx].agentTypeIndex;
                    if (!navigation_system.agentTypes[type_idx].isStatic)
                    {
                        navigation_system.agentPositions[idx] += move_delta;
                        navigation_system.SetDestinationInstant(idx, navigation_system.agents[idx].destination);
                    }
                }
            }
        }

        // Shift+Arrows or WASD move manual target and recompute paths
        float target_x = wasd_x;
        float target_z = wasd_z;
        if (input_state.key_shift)
        {
            target_x += arrow_x;
            target_z += arrow_z;
        }

        if (target_x != 0.0f || target_z != 0.0f)
        {
            Float2 target_delta = Float2(target_x, target_z) * (manual_control_speed * delta);
            if (has_manual_target)
            {
                manual_target_position += target_delta;
                for (int i = 0; i < targets_count; i++)
                {
                    int idx = target_indices[i];
                    if (idx >= 0 && idx < agents_count)
                    {
                        int type_idx = navigation_system.agents[idx].agentTypeIndex;
                        if (!navigation_system.agentTypes[type_idx].isStatic)
                        {
                            navigation_system.SetDestinationInstant(idx, manual_target_position);
                        }
                    }
                }
            }
            else
            {
                for (int i = 0; i < targets_count; i++)
                {
                    int idx = target_indices[i];
                    if (idx >= 0 && idx < agents_count)
                    {
                        int type_idx = navigation_system.agents[idx].agentTypeIndex;
                        if (!navigation_system.agentTypes[type_idx].isStatic)
                        {
                            Float2 new_dest = navigation_system.agents[idx].destination + target_delta;
                            navigation_system.SetDestinationInstant(idx, new_dest);
                        }
                    }
                }
            }
        }
    }

    void DemoInteractionSystem::update_visuals(
        const NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system)
    {
        if (target_mesh_instance_index != -1 && has_manual_target)
        {
            godot_world.set_mesh_instance_position(
                target_mesh_instance_index,
                Float3(manual_target_position.x, 1.0f, manual_target_position.y));
        }

        // Update selection marks multimesh
        int agents_count = navigation_system.agents.size();
        int selected_count = selected_agents.size();
        int valid_selected_count = 0;
        for (int i = 0; i < selected_count; i++)
        {
            int idx = selected_agents[i];
            if (idx >= 0 && idx < agents_count)
            {
                valid_selected_count++;
            }
        }

        multimeshes_system.reset(selection_marks_multimesh_index);
        if (valid_selected_count > 0)
        {
            multimeshes_system.set_instance_count(selection_marks_multimesh_index, valid_selected_count);
            Rgba mark_color = Rgba(1.0f, 0.95f, 0.1f, 1.0f);
            int write_idx = 0;

            for (int i = 0; i < selected_count; i++)
            {
                int idx = selected_agents[i];
                if (idx >= 0 && idx < agents_count)
                {
                    int type_idx = navigation_system.agents[idx].agentTypeIndex;
                    float diameter = navigation_system.agentTypes[type_idx].radius * 2.8f;
                    Float2 pos = navigation_system.agentPositions[idx];
                    add_quad_instance(
                        multimeshes_system,
                        selection_marks_multimesh_index,
                        write_idx,
                        Float3(pos.x, 0.25f, pos.y),
                        Float3(diameter, 1.0f, diameter),
                        0.0f,
                        mark_color);
                    write_idx++;
                }
            }

            multimeshes_system.set_buffer(selection_marks_multimesh_index);
        }

        // Determine agents whose paths should be drawn
        int current_solver_mode = (int)navigation_system.agentsMover.crowd_solver_mode;
        bool use_group_paths = (current_solver_mode == CrowdSolverMode::HIERARCHICAL_GROUPS);
        vector<int> path_agent_indices;
        if (show_paths)
        {
            for (int i = 0; i < agents_count; i++)
            {
                if (navigation_system.agents[i].followingPath)
                {
                    if (!use_group_paths || !navigation_system.agentsMover.hierarchical_group_crowd_solver.IsGroupSteeredAgent(i))
                    {
                        path_agent_indices.push_back(i);
                    }
                }
            }
        }
        else if (valid_selected_count > 0)
        {
            for (int i = 0; i < selected_count; i++)
            {
                int idx = selected_agents[i];
                if (idx >= 0 && idx < agents_count && navigation_system.agents[idx].followingPath)
                {
                    path_agent_indices.push_back(idx);
                }
            }
        }

        int path_agents_count = path_agent_indices.size();
        render_path_points.clear();
        render_path_starts.resize(path_agents_count);
        render_path_counts.resize(path_agents_count);
        if (cached_path_solver_mode != current_solver_mode)
        {
            cached_path_points.clear();
            cached_path_starts.clear();
            cached_path_counts.clear();
            cached_path_destinations.clear();
            cached_path_solver_mode = current_solver_mode;
        }
        bool use_hierarchical_trace =
            navigation_system.agentsMover.crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW;
        int cached_slots_count = cached_path_starts.size();
        int cached_points_count = cached_path_points.size();
        int total_path_quads = 0;

        for (int i = 0; i < path_agents_count; i++)
        {
            int idx = path_agent_indices[i];
            int start = render_path_points.size();
            render_path_starts[i] = start;

            if (use_hierarchical_trace)
            {
                bool traced =
                    navigation_system.agentsMover.hierarchical_crowd_solver.IsFlowFieldAgent(idx) &&
                    navigation_system.agentsMover.hierarchical_crowd_solver.TraceFlowFieldPath(
                        idx,
                        navigation_system.agentPositions[idx],
                        navigation_system.agents[idx],
                        navigation_system.navMesh,
                        trace_waypoint_buffer);
                if (traced)
                {
                    int trace_count = trace_waypoint_buffer.size();
                    for (int w = 0; w < trace_count; w++)
                    {
                        render_path_points.push_back(trace_waypoint_buffer[w]);
                    }
                }
                else
                {
                    int wp_count = navigation_system.agents[idx].waypoints.size();
                    bool used_cached_hold = false;
                    if (idx >= 0 &&
                        idx < cached_slots_count &&
                        cached_path_starts[idx] >= 0 &&
                        cached_path_counts[idx] > 0 &&
                        cached_path_starts[idx] + cached_path_counts[idx] <= cached_points_count &&
                        cached_path_destinations[idx].x == navigation_system.agents[idx].destination.x &&
                        cached_path_destinations[idx].y == navigation_system.agents[idx].destination.y &&
                        wp_count <= 1)
                    {
                        int c_start = cached_path_starts[idx];
                        int c_count = cached_path_counts[idx];
                        for (int w = 0; w < c_count; w++)
                        {
                            render_path_points.push_back(cached_path_points[c_start + w]);
                        }
                        used_cached_hold = true;
                    }
                    if (!used_cached_hold)
                    {
                        int start_wp = MathUtils::max(0, navigation_system.agents[idx].currentWaypointIndex);
                        for (int w = start_wp; w < wp_count; w++)
                        {
                            render_path_points.push_back(navigation_system.agents[idx].waypoints[w]);
                        }
                    }
                }
            }
            else if (use_group_paths)
            {
                bool used_group_path = false;
                if (navigation_system.agentsMover.hierarchical_group_crowd_solver.IsGroupSteeredAgent(idx))
                {
                    int g_idx = navigation_system.agentsMover.hierarchical_group_crowd_solver.agent_to_active_group[idx];
                    if (g_idx >= 0 &&
                        g_idx < (int)navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes.size() &&
                        navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[g_idx].has_valid_path)
                    {
                        int wp_c = navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[g_idx].active_waypoints.size();
                        int wp_s = navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[g_idx].current_active_waypoint;
                        if (wp_s >= 0 && wp_s < wp_c)
                        {
                            for (int w = wp_s; w < wp_c; w++)
                            {
                                render_path_points.push_back(
                                    navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[g_idx].active_waypoints[w]);
                            }
                            used_group_path = true;
                        }
                    }
                }
                if (!used_group_path)
                {
                    int wp_count = navigation_system.agents[idx].waypoints.size();
                    int start_wp = MathUtils::max(0, navigation_system.agents[idx].currentWaypointIndex);
                    for (int w = start_wp; w < wp_count; w++)
                    {
                        render_path_points.push_back(navigation_system.agents[idx].waypoints[w]);
                    }
                }
            }
            else
            {
                int wp_count = navigation_system.agents[idx].waypoints.size();
                int start_wp = MathUtils::max(0, navigation_system.agents[idx].currentWaypointIndex);
                for (int w = start_wp; w < wp_count; w++)
                {
                    render_path_points.push_back(navigation_system.agents[idx].waypoints[w]);
                }
            }

            int count = (int)render_path_points.size() - start;
            render_path_counts[i] = count;
            total_path_quads += count * 2;
        }

        if (use_hierarchical_trace)
        {
            cached_path_points = render_path_points;
            cached_path_starts.resize(agents_count);
            cached_path_counts.resize(agents_count);
            cached_path_destinations.resize(agents_count);
            for (int a = 0; a < agents_count; a++)
            {
                cached_path_starts[a] = -1;
                cached_path_counts[a] = 0;
                cached_path_destinations[a] = Float2(0.0f, 0.0f);
            }
            for (int i = 0; i < path_agents_count; i++)
            {
                int idx = path_agent_indices[i];
                if (idx >= 0 && idx < agents_count)
                {
                    cached_path_starts[idx] = render_path_starts[i];
                    cached_path_counts[idx] = render_path_counts[i];
                    cached_path_destinations[idx] = navigation_system.agents[idx].destination;
                }
            }
        }

        int total_group_quads = 0;
        if (use_group_paths && show_paths)
        {
            int active_groups_count = navigation_system.agentsMover.hierarchical_group_crowd_solver.active_group_indices.size();
            for (int g = 0; g < active_groups_count; g++)
            {
                int node_idx = navigation_system.agentsMover.hierarchical_group_crowd_solver.active_group_indices[g];
                if (node_idx >= 0 && node_idx < (int)navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes.size() &&
                    navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[node_idx].has_valid_path)
                {
                    int wp_c = navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[node_idx].active_waypoints.size();
                    int wp_s = navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[node_idx].current_active_waypoint;
                    if (wp_s >= 0 && wp_s < wp_c)
                    {
                        total_group_quads += (wp_c - wp_s) * 2;
                    }
                }
            }
        }

        multimeshes_system.reset(paths_multimesh_index);
        if (total_path_quads + total_group_quads > 0)
        {
            multimeshes_system.set_instance_count(paths_multimesh_index, total_path_quads + total_group_quads);
            Rgba line_color = Rgba(0.05f, 0.05f, 0.05f, 1.0f);
            Rgba waypoint_color = Rgba(0.95f, 0.15f, 0.15f, 1.0f);
            float line_width = 0.25f;
            float wp_size = 0.65f;
            int write_idx = 0;

            for (int i = 0; i < path_agents_count; i++)
            {
                int idx = path_agent_indices[i];
                int start = render_path_starts[i];
                int count = render_path_counts[i];
                Float2 prev_pos = navigation_system.agentPositions[idx];

                for (int w = 0; w < count; w++)
                {
                    Float2 cur_pos = render_path_points[start + w];
                    Float2 diff = cur_pos - prev_pos;
                    float length = diff.length();

                    Float2 mid = (prev_pos + cur_pos) * 0.5f;
                    float angle_y = MathUtils::atan2(diff.x, diff.y);

                    add_quad_instance(
                        multimeshes_system,
                        paths_multimesh_index,
                        write_idx,
                        Float3(mid.x, 0.30f, mid.y),
                        Float3(line_width, 1.0f, length),
                        angle_y,
                        line_color);
                    write_idx++;

                    add_quad_instance(
                        multimeshes_system,
                        paths_multimesh_index,
                        write_idx,
                        Float3(cur_pos.x, 0.32f, cur_pos.y),
                        Float3(wp_size, 1.0f, wp_size),
                        0.0f,
                        waypoint_color);
                    write_idx++;

                    prev_pos = cur_pos;
                }
            }

            if (total_group_quads > 0)
            {
                float span_x = navigation_system.worldBounds.maxX - navigation_system.worldBounds.minX;
                float span_y = navigation_system.worldBounds.maxY - navigation_system.worldBounds.minY;
                float world_span = MathUtils::max(100.0f, MathUtils::max(span_x, span_y));
                float group_line_width = MathUtils::max(0.55f, world_span * 0.0045f);
                float group_wp_size = MathUtils::max(1.25f, world_span * 0.010f);
                Rgba group_line_color = Rgba(0.05f, 0.78f, 0.95f, 1.0f);
                Rgba group_yield_color = Rgba(1.0f, 0.55f, 0.10f, 1.0f);
                Rgba group_wp_color = Rgba(1.0f, 0.85f, 0.10f, 1.0f);

                int active_groups_count = navigation_system.agentsMover.hierarchical_group_crowd_solver.active_group_indices.size();
                for (int g = 0; g < active_groups_count; g++)
                {
                    int node_idx = navigation_system.agentsMover.hierarchical_group_crowd_solver.active_group_indices[g];
                    if (node_idx >= 0 && node_idx < (int)navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes.size() &&
                        navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[node_idx].has_valid_path)
                    {
                        int wp_c = navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[node_idx].active_waypoints.size();
                        int wp_s = navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[node_idx].current_active_waypoint;
                        if (wp_s >= 0 && wp_s < wp_c)
                        {
                            Rgba g_color = navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[node_idx].is_yielding
                                ? group_yield_color
                                : group_line_color;
                            Float2 prev_pos = navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[node_idx].centroid;

                            for (int w = wp_s; w < wp_c; w++)
                            {
                                Float2 cur_pos = navigation_system.agentsMover.hierarchical_group_crowd_solver.nodes[node_idx].active_waypoints[w];
                                Float2 diff = cur_pos - prev_pos;
                                float length = diff.length();
                                Float2 mid = (prev_pos + cur_pos) * 0.5f;
                                float angle_y = MathUtils::atan2(diff.x, diff.y);

                                add_quad_instance(
                                    multimeshes_system,
                                    paths_multimesh_index,
                                    write_idx,
                                    Float3(mid.x, 0.45f, mid.y),
                                    Float3(group_line_width, 1.0f, length),
                                    angle_y,
                                    g_color);
                                write_idx++;

                                add_quad_instance(
                                    multimeshes_system,
                                    paths_multimesh_index,
                                    write_idx,
                                    Float3(cur_pos.x, 0.48f, cur_pos.y),
                                    Float3(group_wp_size, 1.0f, group_wp_size),
                                    0.0f,
                                    group_wp_color);
                                write_idx++;

                                prev_pos = cur_pos;
                            }
                        }
                    }
                }
            }

            multimeshes_system.set_buffer(paths_multimesh_index);
        }
    }

    void DemoInteractionSystem::add_quad_instance(
        MultimeshesSystem &multimeshes_system,
        int multimesh_index,
        int instance_index,
        const Float3 &position,
        const Float3 &scale,
        float rotation_y,
        const Rgba &color)
    {
        multimeshes_system.multimeshes[multimesh_index].add_instance_to_buffer();
        Float3x3 basis = Float3x3::from_scale(scale);
        if (rotation_y > 0.0001f || rotation_y < -0.0001f)
        {
            basis = Float3x3::rotated(Float3(0.0f, rotation_y, 0.0f), basis);
        }
        multimeshes_system.multimeshes[multimesh_index].update_instance_position_basis(instance_index, position, basis);
        multimeshes_system.multimeshes[multimesh_index].update_instance_color(instance_index, color);
    }

    Mesh DemoInteractionSystem::create_unit_circle_mesh_xz(int segments)
    {
        Mesh mesh;
        mesh.vertices.push_back(Float3(0.0f, 0.0f, 0.0f));
        mesh.uvs.push_back(Float2(0.5f, 0.5f));

        for (int i = 0; i < segments; i++)
        {
            float angle = 2.0f * MathUtils::PI * (float)i / (float)segments;
            float cos_a = MathUtils::cos(angle);
            float sin_a = MathUtils::sin(angle);
            mesh.vertices.push_back(Float3(0.5f * cos_a, 0.0f, 0.5f * sin_a));
            mesh.uvs.push_back(Float2(0.5f + 0.5f * cos_a, 0.5f + 0.5f * sin_a));
        }

        for (int i = 0; i < segments; i++)
        {
            int next = (i + 1) % segments;
            mesh.triangles.push_back(0);
            mesh.triangles.push_back(1 + i);
            mesh.triangles.push_back(1 + next);
        }

        return mesh;
    }
}
