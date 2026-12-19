#include "main_system.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/debug/debug.hpp"
#include "rts/navigation_demo/navigation_tests/navigation_tests_scene_indices.hpp"

namespace rts
{
    MainSystem::MainSystem()
    {
        is_headless = false;
        game_speed = 1.0f;
    }

    MainSystem::MainSystem(GodotWorld p_godot_world)
    {
        godot_world = p_godot_world;
        is_headless = false;
        game_speed = 1.0f;
        Debug::clear();
    }

    void MainSystem::start()
    {
        scene_system.load_navigation_tests_scene();

        godot_screen_system.start(godot_world);
        godot_world.create_world();
        multimeshes_system.start();

        vector<AgentType> agent_types{
            // 0 Small dynamic agent
            AgentType{
                .radius = 0.5f,
                .isStatic = false,
                .speed = 5.0f,
                .softLocalAvoidance = false},
            // 1 Large dynamic agent
            AgentType{
                .radius = 0.7f,
                .isStatic = false,
                .speed = 5.0f,
                .softLocalAvoidance = false},
            // 2 Medium dynamic agent
            AgentType{
                .radius = 0.6f,
                .isStatic = false,
                .speed = 5.0f,
                .softLocalAvoidance = false},
            // 3 Circular static obstacle
            AgentType{
                .radius = 2.0f,
                .isStatic = true,
                .speed = 0.0f,
                .softLocalAvoidance = false}};

        navigation_system.start(agent_types);

        ui_system.create(
            godot_world.main_component,
            godot_screen_system,
            godot_world);
        navigation_tests_system.start(godot_world, multimeshes_system, 0);
        if (!is_headless)
        {
            demo_interaction_system.start(godot_world, multimeshes_system);
            demo_interaction_system.create_selection_rect_ui(ui_system.ui_renderer);
        }

        set_from_loaded_scene();
    }

    void MainSystem::update(float delta)
    {
        godot_screen_system.update(godot_world);

        if (is_headless)
        {
            navigation_system.update(delta);
            navigation_tests_system.update(navigation_system, godot_world, multimeshes_system, delta);
            mouse_motion.clear_wheel_delta();
            return;
        }

        if (navigation_tests_system.scene_just_loaded)
        {
            demo_camera_controller.frame_world_bounds(godot_world, scene_system.scene, navigation_system.worldBounds);
            demo_interaction_system.on_scene_loaded(navigation_tests_system, godot_world, multimeshes_system, ui_system.ui_renderer);
            navigation_tests_system.set_nav_mesh_visible(godot_world, demo_interaction_system.show_nav_mesh);
            navigation_tests_system.set_obstacles_visible(multimeshes_system, demo_interaction_system.show_obstacles);
            navigation_tests_system.scene_just_loaded = false;
        }

        bool pointer_over_ui = ui_system.is_pointer_over_ui(mouse_motion.screen_position);

        demo_camera_controller.update(
            godot_world,
            mouse_motion,
            input_state,
            pointer_over_ui,
            demo_interaction_system.control_selected_agents,
            delta);

        if (!demo_interaction_system.is_paused)
        {
            float effective_speed = MathUtils::max(0.0001f, game_speed);
            int substeps = 1;
            if (effective_speed > 1.0f)
            {
                substeps = MathUtils::floor(effective_speed);
                if (effective_speed > (float)substeps)
                {
                    substeps++;
                }
                if (substeps > 16)
                {
                    substeps = 16;
                }
            }
            float step_delta = (delta * effective_speed) / (float)substeps;
            for (int s = 0; s < substeps; s++)
            {
                navigation_system.update(step_delta);
                navigation_tests_system.update(navigation_system, godot_world, multimeshes_system, step_delta);
                if (navigation_tests_system.had_agent_removals)
                {
                    demo_interaction_system.remap_selected_agents(navigation_tests_system.last_agent_removals_new_indices);
                }
            }
            if (navigation_tests_system.navigation_tests_scene.streaming_enabled)
            {
                demo_camera_controller.apply_streaming_follow(
                    godot_world,
                    navigation_tests_system.navigation_tests_scene.streaming_pan_velocity * (step_delta * (float)substeps));
            }
        }
        else if (demo_interaction_system.step_once_requested)
        {
            float step_delta = 1.0f / 60.0f;
            demo_interaction_system.step_once_requested = false;
            navigation_system.update(step_delta);
            navigation_tests_system.update(navigation_system, godot_world, multimeshes_system, step_delta);
            if (navigation_tests_system.had_agent_removals)
            {
                demo_interaction_system.remap_selected_agents(navigation_tests_system.last_agent_removals_new_indices);
            }
            if (navigation_tests_system.navigation_tests_scene.streaming_enabled)
            {
                demo_camera_controller.apply_streaming_follow(
                    godot_world,
                    navigation_tests_system.navigation_tests_scene.streaming_pan_velocity * step_delta);
            }
        }
        else
        {
            navigation_tests_system.sync_agents_to_multimesh(navigation_system, multimeshes_system);
        }

        demo_interaction_system.process_input(
            navigation_system,
            navigation_tests_system,
            demo_camera_controller,
            godot_world,
            ui_system.ui_renderer,
            multimeshes_system,
            mouse_motion,
            input_state,
            pointer_over_ui,
            delta);

        navigation_tests_system.sync_agents_to_multimesh(navigation_system, multimeshes_system);

        ui_system.update(
            godot_screen_system,
            navigation_system,
            godot_world,
            navigation_tests_system,
            multimeshes_system,
            mouse_motion,
            demo_interaction_system,
            game_speed,
            delta);

        if (navigation_tests_system.scene_just_loaded)
        {
            demo_camera_controller.frame_world_bounds(godot_world, scene_system.scene, navigation_system.worldBounds);
            demo_interaction_system.on_scene_loaded(navigation_tests_system, godot_world, multimeshes_system, ui_system.ui_renderer);
            navigation_tests_system.set_nav_mesh_visible(godot_world, demo_interaction_system.show_nav_mesh);
            navigation_tests_system.set_obstacles_visible(multimeshes_system, demo_interaction_system.show_obstacles);
            demo_interaction_system.update_visuals(navigation_system, godot_world, multimeshes_system);
            navigation_tests_system.scene_just_loaded = false;
        }
        if (navigation_tests_system.scene_just_rescaled)
        {
            demo_camera_controller.scale_view(godot_world, navigation_tests_system.last_rescale_linear_ratio);
            demo_interaction_system.on_scene_rescaled(
                navigation_tests_system.last_rescale_linear_ratio,
                navigation_system,
                godot_world,
                multimeshes_system);
            navigation_tests_system.set_nav_mesh_visible(godot_world, demo_interaction_system.show_nav_mesh);
            navigation_tests_system.set_obstacles_visible(multimeshes_system, demo_interaction_system.show_obstacles);
            navigation_tests_system.scene_just_rescaled = false;
        }

        mouse_motion.clear_wheel_delta();
    }

    void MainSystem::input_mouse_position(const Float2 &position)
    {
        mouse_motion.set_position(position);
    }

    void MainSystem::input_left_mouse_button(bool pressed)
    {
        mouse_motion.set_left_mouse_button_pressed(pressed);
    }

    void MainSystem::input_right_mouse_button(bool pressed)
    {
        mouse_motion.set_right_mouse_button_pressed(pressed);
    }

    void MainSystem::input_middle_mouse_button(bool pressed)
    {
        mouse_motion.set_middle_mouse_button_pressed(pressed);
    }

    void MainSystem::input_mouse_wheel(float delta)
    {
        mouse_motion.add_wheel_delta(delta);
    }

    void MainSystem::input_key(int key_code, bool pressed)
    {
        if (key_code == InputState::KEY_CODE_W)
        {
            input_state.key_w = pressed;
        }
        else if (key_code == InputState::KEY_CODE_A)
        {
            input_state.key_a = pressed;
        }
        else if (key_code == InputState::KEY_CODE_S)
        {
            input_state.key_s = pressed;
        }
        else if (key_code == InputState::KEY_CODE_D)
        {
            input_state.key_d = pressed;
        }
        else if (key_code == InputState::KEY_CODE_LEFT)
        {
            input_state.key_left = pressed;
        }
        else if (key_code == InputState::KEY_CODE_UP)
        {
            input_state.key_up = pressed;
        }
        else if (key_code == InputState::KEY_CODE_RIGHT)
        {
            input_state.key_right = pressed;
        }
        else if (key_code == InputState::KEY_CODE_DOWN)
        {
            input_state.key_down = pressed;
        }
        else if (key_code == InputState::KEY_CODE_SHIFT)
        {
            input_state.key_shift = pressed;
        }
    }

    void MainSystem::set_from_loaded_scene()
    {
        godot_world.set_camera_position(scene_system.scene.camera_position);

        godot_world.set_camera_rotation(scene_system.scene.camera_rotation);
        godot_world.apply_scene(scene_system.scene);

        ui_system.apply_scene(
            scene_system.scene,
            godot_screen_system);

        navigation_tests_system.apply_scene(navigation_system, godot_world, multimeshes_system, scene_system.scene);
        if (!is_headless)
        {
            demo_camera_controller.frame_world_bounds(godot_world, scene_system.scene, navigation_system.worldBounds);
            demo_interaction_system.on_scene_loaded(navigation_tests_system, godot_world, multimeshes_system, ui_system.ui_renderer);
            navigation_tests_system.set_nav_mesh_visible(godot_world, demo_interaction_system.show_nav_mesh);
            navigation_tests_system.set_obstacles_visible(multimeshes_system, demo_interaction_system.show_obstacles);
            demo_interaction_system.update_visuals(navigation_system, godot_world, multimeshes_system);
            navigation_tests_system.scene_just_loaded = false;
        }
    }

    void MainSystem::reset()
    {
        navigation_system.reset();
    }
}
