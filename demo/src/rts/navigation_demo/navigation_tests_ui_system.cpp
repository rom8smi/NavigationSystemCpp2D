#include "navigation_tests_ui_system.hpp"
#include "rts/ui/ui_button_press_mode.hpp"
#include "rts/godot_wrapper/godot_utils.hpp"
#include "rts/math/rgba_presets.hpp"
#include "rts/navigation/navigation_file_export.hpp"
#include "rts/navigation/crowd_solver_mode.hpp"
#include "rts/navigation/nav_mesh_builder_mode.hpp"
#include "rts/navigation_demo/navigation_tests/navigation_tests_scene_indices.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    void NavigationTestsUISystem::create(
        GodotUIRenderer &ui_renderer,
        GodotScreenSystem &godot_screen_system)
    {
        set_button_and_scene_references();
        create_buttons(ui_renderer, godot_screen_system);

        last_window_width = godot_screen_system.window_width;
        last_window_height = godot_screen_system.window_height;
        last_highlighted_scene_index = -1;
        last_highlighted_paused = false;
        last_highlighted_control_agents = false;
        last_highlighted_show_paths = false;
        last_highlighted_show_nav_mesh = true;
        last_highlighted_show_obstacles = true;
        last_highlighted_recording = false;
        last_highlighted_crowd_solver_mode = -1;
        last_highlighted_nav_mesh_builder_mode = -1;
        highlights_initialized = false;
        is_visible = true;
    }

    void NavigationTestsUISystem::set_button_and_scene_references()
    {
        button_names.push_back("BlockedDestination");
        button_names.push_back("BlockedDestinationWithBridge");
        button_names.push_back("CentralPassage");
        button_names.push_back("ChainedObstacles");
        button_names.push_back("Circles");
        button_names.push_back("RectangleSpawners");
        button_names.push_back("RectangleSpawnersCircleObstacles");
        button_names.push_back("RectangleSpawnersWithObstacles");
        button_names.push_back("RandomDynamicObstacles");
        button_names.push_back("RandomObstacles");
        button_names.push_back("RandomRotatedObstacles");
        button_names.push_back("Spiral");
        button_names.push_back("ManualAgentController");
        button_names.push_back("PathsRendering");
        button_names.push_back("HeadOnPair");
        button_names.push_back("OpposingCorridor");
        button_names.push_back("BuildingDetour");
        button_names.push_back("DenseCrowdCrossing");
        button_names.push_back("Pause");
        button_names.push_back("Control: Camera");
        button_names.push_back("Solver: PBD");
        button_names.push_back("NavMesh: Tiled");
        button_names.push_back("Show Paths");
        button_names.push_back("Hide NavMesh");
        button_names.push_back("Hide Obstacles");
        button_names.push_back("Record");
        button_names.push_back("Clear Recordings");
        button_names.push_back("FileSave");
        button_names.push_back("FileLoad");

        scene_indices.push_back(NavigationTestsSceneIndices::BLOCKED_DESTINATION);
        scene_indices.push_back(NavigationTestsSceneIndices::BLOCKED_DESTINATION_WITH_BRIDGE);
        scene_indices.push_back(NavigationTestsSceneIndices::CENTRAL_PASSAGE);
        scene_indices.push_back(NavigationTestsSceneIndices::CHAINED_OBSTACLES);
        scene_indices.push_back(NavigationTestsSceneIndices::CIRCLES);
        scene_indices.push_back(NavigationTestsSceneIndices::RECTANGLE_SPAWNERS);
        scene_indices.push_back(NavigationTestsSceneIndices::RECTANGLE_SPAWNERS_CIRCLE_OBSTACLES);
        scene_indices.push_back(NavigationTestsSceneIndices::RECTANGLE_SPAWNERS_WITH_OBSTACLES);
        scene_indices.push_back(NavigationTestsSceneIndices::RANDOM_DYNAMIC_OBSTACLES);
        scene_indices.push_back(NavigationTestsSceneIndices::RANDOM_OBSTACLES);
        scene_indices.push_back(NavigationTestsSceneIndices::RANDOM_ROTATED_OBSTACLES);
        scene_indices.push_back(NavigationTestsSceneIndices::SPIRAL);
        scene_indices.push_back(NavigationTestsSceneIndices::MANUAL_AGENT_CONTROLLER);
        scene_indices.push_back(NavigationTestsSceneIndices::PATHS_RENDERING);
        scene_indices.push_back(NavigationTestsSceneIndices::HEAD_ON_PAIR);
        scene_indices.push_back(NavigationTestsSceneIndices::OPPOSING_CORRIDOR);
        scene_indices.push_back(NavigationTestsSceneIndices::BUILDING_DETOUR);
        scene_indices.push_back(NavigationTestsSceneIndices::DENSE_CROWD_CROSSING);
        scene_indices.push_back(BUTTON_PAUSE_TOGGLE);
        scene_indices.push_back(BUTTON_CONTROL_MODE_TOGGLE);
        scene_indices.push_back(BUTTON_CROWD_SOLVER_TOGGLE);
        scene_indices.push_back(BUTTON_NAVMESH_BUILDER_TOGGLE);
        scene_indices.push_back(BUTTON_PATHS_TOGGLE);
        scene_indices.push_back(BUTTON_NAVMESH_TOGGLE);
        scene_indices.push_back(BUTTON_OBSTACLES_TOGGLE);
        scene_indices.push_back(BUTTON_RECORD_SNAPSHOTS_TOGGLE);
        scene_indices.push_back(BUTTON_CLEAR_RECORDINGS);
        scene_indices.push_back(NavigationTestsSceneIndices::FILE_SAVE);
        scene_indices.push_back(NavigationTestsSceneIndices::FILE_LOAD);

        number_of_buttons = scene_indices.size();
    }

    float NavigationTestsUISystem::compute_game_speed_from_step(int step)
    {
        const float speeds[15] = {
            0.1f, 0.15f, 0.2f, 0.25f, 0.35f, 0.5f, 0.75f,
            1.0f,
            1.5f, 2.0f, 3.0f, 4.0f, 5.0f, 7.5f, 10.0f};
        int clamped_step = MathUtils::clamp(step, GAME_SPEED_MIN_STEP, GAME_SPEED_MAX_STEP);
        return speeds[clamped_step];
    }

    string NavigationTestsUISystem::format_game_speed_label(int step, float speed)
    {
        const char *labels[15] = {
            "[center]Speed: 0.1x[/center]",
            "[center]Speed: 0.15x[/center]",
            "[center]Speed: 0.2x[/center]",
            "[center]Speed: 0.25x[/center]",
            "[center]Speed: 0.35x[/center]",
            "[center]Speed: 0.5x[/center]",
            "[center]Speed: 0.75x[/center]",
            "[center]Speed: 1.0x[/center]",
            "[center]Speed: 1.5x[/center]",
            "[center]Speed: 2.0x[/center]",
            "[center]Speed: 3.0x[/center]",
            "[center]Speed: 4.0x[/center]",
            "[center]Speed: 5.0x[/center]",
            "[center]Speed: 7.5x[/center]",
            "[center]Speed: 10.0x[/center]"};
        int clamped_step = MathUtils::clamp(step, GAME_SPEED_MIN_STEP, GAME_SPEED_MAX_STEP);
        return string(labels[clamped_step]);
    }

    void NavigationTestsUISystem::create_buttons(
        GodotUIRenderer &ui_renderer,
        GodotScreenSystem &godot_screen_system)
    {
        button_colors.create(ui_renderer, number_of_buttons);
        button_texts.create(ui_renderer, number_of_buttons);
        buttons.create(number_of_buttons);

        game_speed_slider.create(
            ui_renderer,
            GAME_SPEED_MIN_STEP,
            GAME_SPEED_MAX_STEP,
            GAME_SPEED_DEFAULT_STEP);
        float initial_speed = compute_game_speed_from_step(GAME_SPEED_DEFAULT_STEP);
        game_speed_slider.set_label(ui_renderer, format_game_speed_label(GAME_SPEED_DEFAULT_STEP, initial_speed));

        update_buttons_size(ui_renderer, godot_screen_system);

        Rgba button_color = Rgba(0.8f, 0.8f, 0.8f, 1.0f);
        button_colors.set_color(ui_renderer, button_color);

        button_texts.set_use_text_bbcode(ui_renderer, true);
        button_texts.set_vertical_alignment_center(ui_renderer);

        int button_names_count = button_names.size();
        for (int i = 0; i < button_names_count; i++)
        {
            string name = "[center]" + button_names[i] + "[/center]";
            button_texts.set_text(ui_renderer, name, i);
        }

        Rgba text_color = RgbaPresets::black();
        button_texts.set_text_color(ui_renderer, text_color);
    }

    void NavigationTestsUISystem::reset_game_speed(GodotUIRenderer &ui_renderer, float &game_speed)
    {
        game_speed_slider.set_step(ui_renderer, GAME_SPEED_DEFAULT_STEP);
        game_speed = compute_game_speed_from_step(GAME_SPEED_DEFAULT_STEP);
        game_speed_slider.set_label(
            ui_renderer,
            format_game_speed_label(GAME_SPEED_DEFAULT_STEP, game_speed));
    }

    void NavigationTestsUISystem::update(
        GodotUIRenderer &ui_renderer,
        NavigationTestsSystem &navigation_tests_system,
        GodotScreenSystem &godot_screen_system,
        NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system,
        const MouseMotion &mouse_motion,
        DemoInteractionSystem &demo_interaction_system,
        float &game_speed)
    {
        if (!is_visible)
        {
            return;
        }

        if (MathUtils::abs(last_window_width - godot_screen_system.window_width) > 0.01f ||
            MathUtils::abs(last_window_height - godot_screen_system.window_height) > 0.01f)
        {
            update_buttons_size(ui_renderer, godot_screen_system);
            last_window_width = godot_screen_system.window_width;
            last_window_height = godot_screen_system.window_height;
        }

        if (game_speed_slider.update(ui_renderer, mouse_motion))
        {
            game_speed = compute_game_speed_from_step(game_speed_slider.current_step);
            game_speed_slider.set_label(
                ui_renderer,
                format_game_speed_label(game_speed_slider.current_step, game_speed));
        }

        int press_mode = UIButtonPressMode::UNPRESSED;
        int index = -1;
        if (!game_speed_slider.is_dragging)
        {
            buttons.update(mouse_motion, press_mode, index);
        }

        if (index != -1 && press_mode == UIButtonPressMode::PRESSED_DOWN)
        {
            int scene_index = scene_indices[index];
            if (scene_index == NavigationTestsSceneIndices::FILE_SAVE)
            {
                NavigationFileExport::save(navigation_system.obstacles, navigation_system.paddedWorldBounds);
            }
            else if (scene_index == BUTTON_PAUSE_TOGGLE)
            {
                demo_interaction_system.is_paused = !demo_interaction_system.is_paused;
            }
            else if (scene_index == BUTTON_CONTROL_MODE_TOGGLE)
            {
                demo_interaction_system.control_selected_agents = !demo_interaction_system.control_selected_agents;
            }
            else if (scene_index == BUTTON_CROWD_SOLVER_TOGGLE)
            {
                navigation_system.agentsMover.crowd_solver_mode =
                    (navigation_system.agentsMover.crowd_solver_mode + 1) % CrowdSolverMode::COUNT;
            }
            else if (scene_index == BUTTON_NAVMESH_BUILDER_TOGGLE)
            {
                navigation_system.navMesh.builder_mode =
                    (navigation_system.navMesh.builder_mode + 1) % NavMeshBuilderMode::COUNT;
                navigation_tests_system.refresh_navmesh(navigation_system, godot_world);
                navigation_tests_system.set_nav_mesh_visible(godot_world, demo_interaction_system.show_nav_mesh);
                navigation_system.agentsMover.force_walkable_check_next_step = true;
            }
            else if (scene_index == BUTTON_PATHS_TOGGLE)
            {
                demo_interaction_system.show_paths = !demo_interaction_system.show_paths;
            }
            else if (scene_index == BUTTON_NAVMESH_TOGGLE)
            {
                demo_interaction_system.show_nav_mesh = !demo_interaction_system.show_nav_mesh;
                navigation_tests_system.set_nav_mesh_visible(godot_world, demo_interaction_system.show_nav_mesh);
            }
            else if (scene_index == BUTTON_OBSTACLES_TOGGLE)
            {
                demo_interaction_system.show_obstacles = !demo_interaction_system.show_obstacles;
                navigation_tests_system.set_obstacles_visible(multimeshes_system, demo_interaction_system.show_obstacles);
            }
            else if (scene_index == BUTTON_RECORD_SNAPSHOTS_TOGGLE)
            {
                string scene_label = "scene";
                int names_count = scene_indices.size();
                for (int b = 0; b < names_count; b++)
                {
                    if (scene_indices[b] == navigation_tests_system.current_scene_index)
                    {
                        scene_label = button_names[b];
                        break;
                    }
                }
                snapshot_recorder.toggle_recording(scene_label);
            }
            else if (scene_index == BUTTON_CLEAR_RECORDINGS)
            {
                snapshot_recorder.clear_recordings();
            }
            else
            {
                navigation_tests_system.set_scene_to_load(scene_index, navigation_system, godot_world, multimeshes_system);
            }
        }

        snapshot_recorder.update(godot_screen_system, godot_world);

        update_button_visuals(
            ui_renderer,
            navigation_tests_system.current_scene_index,
            demo_interaction_system.is_paused,
            demo_interaction_system.control_selected_agents,
            demo_interaction_system.show_paths,
            demo_interaction_system.show_nav_mesh,
            demo_interaction_system.show_obstacles,
            snapshot_recorder.is_recording,
            navigation_system.agentsMover.crowd_solver_mode,
            navigation_system.navMesh.builder_mode);
    }

    void NavigationTestsUISystem::update_button_visuals(
        GodotUIRenderer &ui_renderer,
        int current_scene_index,
        bool is_paused,
        bool control_selected_agents,
        bool show_paths,
        bool show_nav_mesh,
        bool show_obstacles,
        bool is_recording,
        int crowd_solver_mode,
        int nav_mesh_builder_mode)
    {
        if (highlights_initialized &&
            last_highlighted_scene_index == current_scene_index &&
            last_highlighted_paused == is_paused &&
            last_highlighted_control_agents == control_selected_agents &&
            last_highlighted_show_paths == show_paths &&
            last_highlighted_show_nav_mesh == show_nav_mesh &&
            last_highlighted_show_obstacles == show_obstacles &&
            last_highlighted_recording == is_recording &&
            last_highlighted_crowd_solver_mode == crowd_solver_mode &&
            last_highlighted_nav_mesh_builder_mode == nav_mesh_builder_mode)
        {
            return;
        }

        Rgba default_color = Rgba(0.8f, 0.8f, 0.8f, 1.0f);
        Rgba active_scene_color = Rgba(0.65f, 0.82f, 1.0f, 1.0f);
        Rgba paused_color = Rgba(0.95f, 0.72f, 0.4f, 1.0f);
        Rgba control_agents_color = Rgba(0.82f, 0.72f, 0.98f, 1.0f);
        Rgba solver_damped_color = Rgba(0.88f, 0.90f, 0.58f, 1.0f);
        Rgba solver_pbd_color = Rgba(0.55f, 0.85f, 0.98f, 1.0f);
        Rgba solver_flow_color = Rgba(0.84f, 0.78f, 0.96f, 1.0f);
        Rgba paths_on_color = Rgba(0.62f, 0.9f, 0.72f, 1.0f);
        Rgba navmesh_on_color = Rgba(0.62f, 0.88f, 0.92f, 1.0f);
        Rgba obstacles_on_color = Rgba(0.88f, 0.78f, 0.62f, 1.0f);
        Rgba recording_on_color = Rgba(0.96f, 0.52f, 0.52f, 1.0f);

        for (int i = 0; i < number_of_buttons; i++)
        {
            int button_id = scene_indices[i];
            if (button_id == BUTTON_PAUSE_TOGGLE)
            {
                button_colors.ui_elements[i].set_color(ui_renderer, is_paused ? paused_color : default_color);
                string label = is_paused ? "[center]Resume[/center]" : "[center]Pause[/center]";
                button_texts.set_text(ui_renderer, label, i);
            }
            else if (button_id == BUTTON_CONTROL_MODE_TOGGLE)
            {
                button_colors.ui_elements[i].set_color(ui_renderer, control_selected_agents ? control_agents_color : default_color);
                string label = control_selected_agents ? "[center]Control: Agents[/center]" : "[center]Control: Camera[/center]";
                button_texts.set_text(ui_renderer, label, i);
            }
            else if (button_id == BUTTON_CROWD_SOLVER_TOGGLE)
            {
                if (crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW)
                {
                    button_colors.ui_elements[i].set_color(ui_renderer, solver_flow_color);
                    button_texts.set_text(ui_renderer, "[center]Solver: Flow[/center]", i);
                }
                else if (crowd_solver_mode == CrowdSolverMode::PBD_CPA)
                {
                    button_colors.ui_elements[i].set_color(ui_renderer, solver_pbd_color);
                    button_texts.set_text(ui_renderer, "[center]Solver: PBD[/center]", i);
                }
                else if (crowd_solver_mode == CrowdSolverMode::DAMPED_FORCE)
                {
                    button_colors.ui_elements[i].set_color(ui_renderer, solver_damped_color);
                    button_texts.set_text(ui_renderer, "[center]Solver: Damped[/center]", i);
                }
                else
                {
                    button_colors.ui_elements[i].set_color(ui_renderer, default_color);
                    button_texts.set_text(ui_renderer, "[center]Solver: Legacy[/center]", i);
                }
            }
            else if (button_id == BUTTON_NAVMESH_BUILDER_TOGGLE)
            {
                if (nav_mesh_builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
                {
                    button_colors.ui_elements[i].set_color(ui_renderer, paths_on_color);
                    button_texts.set_text(ui_renderer, "[center]NavMesh: Tiled[/center]", i);
                }
                else if (nav_mesh_builder_mode == NavMeshBuilderMode::FIXED_POINT_GRID)
                {
                    button_colors.ui_elements[i].set_color(ui_renderer, solver_pbd_color);
                    button_texts.set_text(ui_renderer, "[center]NavMesh: FixedPoint[/center]", i);
                }
                else
                {
                    button_colors.ui_elements[i].set_color(ui_renderer, default_color);
                    button_texts.set_text(ui_renderer, "[center]NavMesh: Legacy[/center]", i);
                }
            }
            else if (button_id == BUTTON_PATHS_TOGGLE)
            {
                button_colors.ui_elements[i].set_color(ui_renderer, show_paths ? paths_on_color : default_color);
                string label = show_paths ? "[center]Hide Paths[/center]" : "[center]Show Paths[/center]";
                button_texts.set_text(ui_renderer, label, i);
            }
            else if (button_id == BUTTON_NAVMESH_TOGGLE)
            {
                button_colors.ui_elements[i].set_color(ui_renderer, show_nav_mesh ? navmesh_on_color : default_color);
                string label = show_nav_mesh ? "[center]Hide NavMesh[/center]" : "[center]Show NavMesh[/center]";
                button_texts.set_text(ui_renderer, label, i);
            }
            else if (button_id == BUTTON_OBSTACLES_TOGGLE)
            {
                button_colors.ui_elements[i].set_color(ui_renderer, show_obstacles ? obstacles_on_color : default_color);
                string label = show_obstacles ? "[center]Hide Obstacles[/center]" : "[center]Show Obstacles[/center]";
                button_texts.set_text(ui_renderer, label, i);
            }
            else if (button_id == BUTTON_RECORD_SNAPSHOTS_TOGGLE)
            {
                button_colors.ui_elements[i].set_color(ui_renderer, is_recording ? recording_on_color : default_color);
                string label = is_recording ? "[center]Stop Recording[/center]" : "[center]Record[/center]";
                button_texts.set_text(ui_renderer, label, i);
            }
            else if (button_id == current_scene_index)
            {
                button_colors.ui_elements[i].set_color(ui_renderer, active_scene_color);
            }
            else
            {
                button_colors.ui_elements[i].set_color(ui_renderer, default_color);
            }
        }

        last_highlighted_scene_index = current_scene_index;
        last_highlighted_paused = is_paused;
        last_highlighted_control_agents = control_selected_agents;
        last_highlighted_show_paths = show_paths;
        last_highlighted_show_nav_mesh = show_nav_mesh;
        last_highlighted_show_obstacles = show_obstacles;
        last_highlighted_recording = is_recording;
        last_highlighted_crowd_solver_mode = crowd_solver_mode;
        last_highlighted_nav_mesh_builder_mode = nav_mesh_builder_mode;
        highlights_initialized = true;
    }

    void NavigationTestsUISystem::update_buttons_size(GodotUIRenderer &ui_renderer, GodotScreenSystem &godot_screen_system)
    {
        float button_width = godot_screen_system.to_absolute_width(0.2f);
        float button_height = godot_screen_system.to_absolute_height(0.028f);
        float button_gap = godot_screen_system.to_absolute_height(0.003f);
        float section_gap = godot_screen_system.to_absolute_height(0.016f);
        float slider_height = godot_screen_system.to_absolute_height(0.048f);
        int font_size = MathUtils::max(10, MathUtils::round_to_int(button_height * 0.5f));
        float total_height =
            number_of_buttons * button_height +
            number_of_buttons * button_gap +
            section_gap +
            slider_height;

        float begin_x = godot_screen_system.to_absolute_width(1.0f) - button_width;
        float cursor_y = godot_screen_system.to_absolute_height(0.5f) - 0.5f * total_height;

        for (int i = 0; i < number_of_buttons; i++)
        {
            if (i == SCENE_BUTTONS_COUNT)
            {
                cursor_y += section_gap;
            }

            Float2 elem_begin = Float2(begin_x, cursor_y);
            Float2 elem_end = elem_begin + Float2(button_width, button_height);

            button_colors.ui_elements[i].set_bounds(ui_renderer, elem_begin, elem_end);
            button_texts.ui_elements[i].set_bounds(ui_renderer, elem_begin, elem_end);
            buttons.ui_elements[i].set_bounds(elem_begin, elem_end);

            cursor_y += button_height + button_gap;

            if (i == SLIDER_AFTER_BUTTON_INDEX)
            {
                Float2 slider_begin = Float2(begin_x, cursor_y);
                Float2 slider_end = slider_begin + Float2(button_width, slider_height);
                game_speed_slider.set_bounds(ui_renderer, slider_begin, slider_end, font_size);
                cursor_y += slider_height + button_gap;
            }
        }

        button_texts.set_font_size(ui_renderer, font_size);
    }

    void NavigationTestsUISystem::set_visible(GodotUIRenderer &ui_renderer, bool visible, GodotScreenSystem &godot_screen_system)
    {
        is_visible = visible;
        button_colors.set_visible(ui_renderer, visible);
        button_texts.set_visible(ui_renderer, visible);
        buttons.set_visible(visible);
        game_speed_slider.set_visible(ui_renderer, visible);

        if (visible)
        {
            highlights_initialized = false;
            update_buttons_size(ui_renderer, godot_screen_system);
        }
        else if (snapshot_recorder.is_recording)
        {
            snapshot_recorder.stop_recording();
        }
    }

    bool NavigationTestsUISystem::is_pointer_over_ui(const Float2 &screen_position)
    {
        if (!is_visible)
        {
            return false;
        }

        return buttons.is_any_button_hovered(screen_position) ||
               game_speed_slider.is_interacting(screen_position);
    }
}
