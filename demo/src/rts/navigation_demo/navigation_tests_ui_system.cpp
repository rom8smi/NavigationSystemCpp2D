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
        is_visible = true;
        set_button_and_scene_references();
        create_buttons(ui_renderer, godot_screen_system);
        create_telemetry_hud(ui_renderer);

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
        telemetry_timer = 0.0f;
        telemetry_fps_accum = 0.0f;
        telemetry_fps_frames = 0;
        telemetry_last_fps = 0;
    }

    void NavigationTestsUISystem::add_button_definition(const string &label, int scene_index)
    {
        button_names.push_back(label);
        scene_indices.push_back(scene_index);
    }

    void NavigationTestsUISystem::set_button_and_scene_references()
    {
        button_names.clear();
        scene_indices.clear();

        // Legacy scenes (top of left column)
        add_button_definition("BlockedDestination", NavigationTestsSceneIndices::BLOCKED_DESTINATION);
        add_button_definition("BlockedDestinationWithBridge", NavigationTestsSceneIndices::BLOCKED_DESTINATION_WITH_BRIDGE);
        add_button_definition("CentralPassage", NavigationTestsSceneIndices::CENTRAL_PASSAGE);
        add_button_definition("ChainedObstacles", NavigationTestsSceneIndices::CHAINED_OBSTACLES);
        add_button_definition("Circles", NavigationTestsSceneIndices::CIRCLES);
        add_button_definition("RectangleSpawners", NavigationTestsSceneIndices::RECTANGLE_SPAWNERS);
        add_button_definition("RectangleSpawnersCircleObstacles", NavigationTestsSceneIndices::RECTANGLE_SPAWNERS_CIRCLE_OBSTACLES);
        add_button_definition("RectangleSpawnersWithObstacles", NavigationTestsSceneIndices::RECTANGLE_SPAWNERS_WITH_OBSTACLES);
        add_button_definition("RandomDynamicObstacles", NavigationTestsSceneIndices::RANDOM_DYNAMIC_OBSTACLES);
        add_button_definition("RandomObstacles", NavigationTestsSceneIndices::RANDOM_OBSTACLES);
        add_button_definition("RandomRotatedObstacles", NavigationTestsSceneIndices::RANDOM_ROTATED_OBSTACLES);
        add_button_definition("Spiral", NavigationTestsSceneIndices::SPIRAL);
        add_button_definition("ManualAgentController", NavigationTestsSceneIndices::MANUAL_AGENT_CONTROLLER);
        add_button_definition("PathsRendering", NavigationTestsSceneIndices::PATHS_RENDERING);
        add_button_definition("HeadOnPair", NavigationTestsSceneIndices::HEAD_ON_PAIR);
        add_button_definition("OpposingCorridor", NavigationTestsSceneIndices::OPPOSING_CORRIDOR);
        add_button_definition("BuildingDetour", NavigationTestsSceneIndices::BUILDING_DETOUR);
        add_button_definition("DenseCrowdCrossing", NavigationTestsSceneIndices::DENSE_CROWD_CROSSING);

        // New showcase scenes (bottom of left column)
        add_button_definition("MultiPassBattlefield", NavigationTestsSceneIndices::MULTI_PASS_BATTLEFIELD);
        add_button_definition("DynamicTownAndGates", NavigationTestsSceneIndices::DYNAMIC_TOWN_AND_GATES);
        add_button_definition("MixedRadiusRally", NavigationTestsSceneIndices::MIXED_RADIUS_RALLY);
        add_button_definition("StreamingTerrainWindow", NavigationTestsSceneIndices::STREAMING_TERRAIN);
        add_button_definition("LargeScaleBattlefield", NavigationTestsSceneIndices::LARGE_SCALE_BATTLEFIELD);

        // Controls section (right column)
        controls_start_index = scene_indices.size();
        add_button_definition("Pause", BUTTON_PAUSE_TOGGLE);
        add_button_definition("Step 1 Frame", BUTTON_STEP_ONCE);
        add_button_definition("Reset Scene", BUTTON_RESET_SCENE);
        slider_after_button_index = (int)scene_indices.size() - 1;
        add_button_definition("Control: Camera", BUTTON_CONTROL_MODE_TOGGLE);
        add_button_definition("Solver: Flow", BUTTON_CROWD_SOLVER_TOGGLE);
        add_button_definition("NavMesh: Tiled", BUTTON_NAVMESH_BUILDER_TOGGLE);
        add_button_definition("Show Paths", BUTTON_PATHS_TOGGLE);
        add_button_definition("Hide NavMesh", BUTTON_NAVMESH_TOGGLE);
        add_button_definition("Hide Obstacles", BUTTON_OBSTACLES_TOGGLE);
        add_button_definition("Record", BUTTON_RECORD_SNAPSHOTS_TOGGLE);
        add_button_definition("Clear Recordings", BUTTON_CLEAR_RECORDINGS);
        add_button_definition("FileSave", NavigationTestsSceneIndices::FILE_SAVE);
        add_button_definition("FileLoad", NavigationTestsSceneIndices::FILE_LOAD);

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
        const string labels[15] = {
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
        return labels[clamped_step];
    }

    float NavigationTestsUISystem::compute_scene_scale_from_step(int step)
    {
        const float scales[15] = {
            0.1f, 0.15f, 0.2f, 0.25f, 0.35f, 0.5f, 0.75f,
            1.0f,
            1.5f, 2.0f, 3.0f, 4.0f, 5.0f, 7.5f, 10.0f};
        int clamped_step = MathUtils::clamp(step, SCENE_SCALE_MIN_STEP, SCENE_SCALE_MAX_STEP);
        return scales[clamped_step];
    }

    string NavigationTestsUISystem::format_scene_scale_label(int step, float scale)
    {
        const string labels[15] = {
            "[center]Scale: 0.1x[/center]",
            "[center]Scale: 0.15x[/center]",
            "[center]Scale: 0.2x[/center]",
            "[center]Scale: 0.25x[/center]",
            "[center]Scale: 0.35x[/center]",
            "[center]Scale: 0.5x[/center]",
            "[center]Scale: 0.75x[/center]",
            "[center]Scale: 1.0x[/center]",
            "[center]Scale: 1.5x[/center]",
            "[center]Scale: 2.0x[/center]",
            "[center]Scale: 3.0x[/center]",
            "[center]Scale: 4.0x[/center]",
            "[center]Scale: 5.0x[/center]",
            "[center]Scale: 7.5x[/center]",
            "[center]Scale: 10.0x[/center]"};
        int clamped_step = MathUtils::clamp(step, SCENE_SCALE_MIN_STEP, SCENE_SCALE_MAX_STEP);
        return labels[clamped_step];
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

        scene_scale_slider.create(
            ui_renderer,
            SCENE_SCALE_MIN_STEP,
            SCENE_SCALE_MAX_STEP,
            SCENE_SCALE_DEFAULT_STEP);
        float initial_scale = compute_scene_scale_from_step(SCENE_SCALE_DEFAULT_STEP);
        scene_scale_slider.set_label(ui_renderer, format_scene_scale_label(SCENE_SCALE_DEFAULT_STEP, initial_scale));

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

    void NavigationTestsUISystem::create_telemetry_hud(GodotUIRenderer &ui_renderer)
    {
        telemetry_background.create(ui_renderer);
        telemetry_background.set_bounds(ui_renderer, Float2(8.0f, 8.0f), Float2(342.0f, 114.0f));
        telemetry_background.set_color(ui_renderer, Rgba(0.08f, 0.10f, 0.13f, 0.78f));

        telemetry_label.create(ui_renderer);
        telemetry_label.set_bounds(ui_renderer, Float2(16.0f, 14.0f), Float2(334.0f, 110.0f));
        telemetry_label.set_use_text_bbcode(ui_renderer, false);
        telemetry_label.set_horizontal_alignment_left(ui_renderer);
        telemetry_label.set_vertical_alignment_top(ui_renderer);
        telemetry_label.set_font_size(ui_renderer, 13);
        telemetry_label.set_text_color(ui_renderer, Rgba(0.95f, 0.97f, 1.0f, 1.0f));
        telemetry_label.set_text(ui_renderer, "Telemetry initializing...");
    }

    void NavigationTestsUISystem::update_telemetry(
        GodotUIRenderer &ui_renderer,
        NavigationSystem &navigation_system,
        float delta,
        bool force_refresh)
    {
        telemetry_fps_accum += delta;
        telemetry_fps_frames++;
        if (telemetry_fps_accum >= 0.5f)
        {
            telemetry_last_fps = MathUtils::round_to_int((float)telemetry_fps_frames / telemetry_fps_accum);
            telemetry_fps_accum = 0.0f;
            telemetry_fps_frames = 0;
        }

        telemetry_timer += delta;
        if (!force_refresh && telemetry_timer < 0.2f)
        {
            return;
        }
        telemetry_timer = 0.0f;

        int agents_count = navigation_system.agents.size();
        int dynamic_count = 0;
        int settled_count = 0;
        int agent_types_count = navigation_system.agentTypes.size();
        for (int i = 0; i < agents_count; i++)
        {
            int type_idx = navigation_system.agents[i].agentTypeIndex;
            if (type_idx >= 0 && type_idx < agent_types_count && !navigation_system.agentTypes[type_idx].isStatic)
            {
                dynamic_count++;
                if (!navigation_system.agents[i].followingPath &&
                    !navigation_system.agents[i].searchPathLater &&
                    !navigation_system.agents[i].destinationUpdateNeeded)
                {
                    settled_count++;
                }
            }
        }
        int settled_pct = dynamic_count > 0 ? MathUtils::round_to_int((100.0f * (float)settled_count) / (float)dynamic_count) : 0;

        int active_tris = navigation_system.navMesh.GetActiveTrianglesCount();
        int active_flow_fields = 0;
        int fields_count = navigation_system.agentsMover.hierarchical_crowd_solver.flow_field_manager.flow_fields.size();
        for (int i = 0; i < fields_count; i++)
        {
            if (navigation_system.agentsMover.hierarchical_crowd_solver.flow_field_manager.flow_fields[i].active_agents_count > 0)
            {
                active_flow_fields++;
            }
        }

        string solver_name = "Legacy";
        string solver_count_label = "Flow Fields: " + to_string(active_flow_fields);
        if (navigation_system.agentsMover.crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_GROUPS)
        {
            solver_name = "Groups";
            solver_count_label = "Active Groups: " + to_string(navigation_system.agentsMover.hierarchical_group_crowd_solver.GetActiveGroupsCount());
        }
        else if (navigation_system.agentsMover.crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW)
        {
            solver_name = "Flow";
        }
        else if (navigation_system.agentsMover.crowd_solver_mode == CrowdSolverMode::PBD_CPA)
        {
            solver_name = "PBD";
        }
        else if (navigation_system.agentsMover.crowd_solver_mode == CrowdSolverMode::DAMPED_FORCE)
        {
            solver_name = "Damped";
        }

        string builder_name = "Legacy";
        if (navigation_system.navMesh.builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            builder_name = "Tiled";
        }
        else if (navigation_system.navMesh.builder_mode == NavMeshBuilderMode::FIXED_POINT_GRID)
        {
            builder_name = "FixedPt";
        }

        string tile_line = "Tiles: non-tiled";
        if (navigation_system.navMesh.builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            int dirty_count = navigation_system.navMesh.tiled_fixed_point_builder.last_dirty_tiles_count;
            int walk_count = navigation_system.navMesh.tiled_fixed_point_builder.last_walkability_only_tiles_count;
            int reused_count = navigation_system.navMesh.tiled_fixed_point_builder.last_reused_tiles_count;
            tile_line =
                "Tiles: " + to_string(dirty_count) + " dirty | " +
                to_string(walk_count) + " walk | " +
                to_string(reused_count) + " reused";
        }

        string text =
            "FPS: " + to_string(telemetry_last_fps) + " | " + solver_name + " | " + builder_name + "\n" +
            "Agents: " + to_string(dynamic_count) + " | Settled: " + to_string(settled_count) + " (" + to_string(settled_pct) + "%)\n" +
            "NavMesh Tris: " + to_string(active_tris) + " | " + solver_count_label + "\n" +
            tile_line + "\n" +
            "Tint: Amber=Dirty  Cyan=Walk  Green=Reused";
        telemetry_label.set_text(ui_renderer, text);
    }

    void NavigationTestsUISystem::reset_game_speed(GodotUIRenderer &ui_renderer, float &game_speed)
    {
        game_speed_slider.set_step(ui_renderer, GAME_SPEED_DEFAULT_STEP);
        game_speed = compute_game_speed_from_step(GAME_SPEED_DEFAULT_STEP);
        game_speed_slider.set_label(
            ui_renderer,
            format_game_speed_label(GAME_SPEED_DEFAULT_STEP, game_speed));
    }

    void NavigationTestsUISystem::reset_scene_scale(GodotUIRenderer &ui_renderer)
    {
        scene_scale_slider.set_step(ui_renderer, SCENE_SCALE_DEFAULT_STEP);
        float default_scale = compute_scene_scale_from_step(SCENE_SCALE_DEFAULT_STEP);
        scene_scale_slider.set_label(
            ui_renderer,
            format_scene_scale_label(SCENE_SCALE_DEFAULT_STEP, default_scale));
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
        float &game_speed,
        float delta)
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

        bool force_telemetry = navigation_tests_system.scene_just_loaded || navigation_system.navMesh.last_build_changed;

        if (scene_scale_slider.update(ui_renderer, mouse_motion))
        {
            float new_scale = compute_scene_scale_from_step(scene_scale_slider.current_step);
            scene_scale_slider.set_label(
                ui_renderer,
                format_scene_scale_label(scene_scale_slider.current_step, new_scale));
            navigation_tests_system.rescale_current_scene(
                new_scale,
                navigation_system,
                godot_world,
                multimeshes_system,
                demo_interaction_system.selected_agents);
            force_telemetry = true;
        }

        int press_mode = UIButtonPressMode::UNPRESSED;
        int index = -1;
        if (!game_speed_slider.is_dragging && !scene_scale_slider.is_dragging)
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
            else if (scene_index == BUTTON_STEP_ONCE)
            {
                demo_interaction_system.is_paused = true;
                demo_interaction_system.step_once_requested = true;
            }
            else if (scene_index == BUTTON_RESET_SCENE)
            {
                navigation_tests_system.set_scene_to_load(navigation_tests_system.current_scene_index, navigation_system, godot_world, multimeshes_system);
                force_telemetry = true;
            }
            else if (scene_index == BUTTON_CONTROL_MODE_TOGGLE)
            {
                demo_interaction_system.control_selected_agents = !demo_interaction_system.control_selected_agents;
            }
            else if (scene_index == BUTTON_CROWD_SOLVER_TOGGLE)
            {
                navigation_system.agentsMover.crowd_solver_mode =
                    (navigation_system.agentsMover.crowd_solver_mode + 1) % CrowdSolverMode::COUNT;
                force_telemetry = true;
            }
            else if (scene_index == BUTTON_NAVMESH_BUILDER_TOGGLE)
            {
                navigation_system.navMesh.builder_mode =
                    (navigation_system.navMesh.builder_mode + 1) % NavMeshBuilderMode::COUNT;
                navigation_tests_system.refresh_navmesh(navigation_system, godot_world);
                navigation_tests_system.set_nav_mesh_visible(godot_world, demo_interaction_system.show_nav_mesh);
                navigation_system.agentsMover.force_walkable_check_next_step = true;
                force_telemetry = true;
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
                force_telemetry = true;
            }
        }

        snapshot_recorder.update(godot_screen_system, godot_world);
        update_telemetry(ui_renderer, navigation_system, delta, force_telemetry);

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
        Rgba solver_groups_color = Rgba(0.58f, 0.92f, 0.80f, 1.0f);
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
            else if (button_id == BUTTON_STEP_ONCE || button_id == BUTTON_RESET_SCENE)
            {
                button_colors.ui_elements[i].set_color(ui_renderer, default_color);
            }
            else if (button_id == BUTTON_CONTROL_MODE_TOGGLE)
            {
                button_colors.ui_elements[i].set_color(ui_renderer, control_selected_agents ? control_agents_color : default_color);
                string label = control_selected_agents ? "[center]Control: Agents[/center]" : "[center]Control: Camera[/center]";
                button_texts.set_text(ui_renderer, label, i);
            }
            else if (button_id == BUTTON_CROWD_SOLVER_TOGGLE)
            {
                if (crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_GROUPS)
                {
                    button_colors.ui_elements[i].set_color(ui_renderer, solver_groups_color);
                    button_texts.set_text(ui_renderer, "[center]Solver: Groups[/center]", i);
                }
                else if (crowd_solver_mode == CrowdSolverMode::HIERARCHICAL_FLOW)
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
        float window_height = godot_screen_system.to_absolute_height(1.0f);
        float button_width = godot_screen_system.to_absolute_width(0.2f);

        // Left column: scene scale slider + flat scenes list below telemetry HUD
        int left_buttons_count = controls_start_index;
        float left_top_y = 122.0f;
        float left_bottom_margin = 8.0f;
        float left_available_height = MathUtils::max(1.0f, window_height - left_top_y - left_bottom_margin);

        float left_button_height = godot_screen_system.to_absolute_height(0.028f);
        float left_button_gap = godot_screen_system.to_absolute_height(0.003f);
        float left_slider_height = godot_screen_system.to_absolute_height(0.046f);
        float left_total_height =
            left_slider_height +
            left_button_gap +
            left_buttons_count * left_button_height +
            left_buttons_count * left_button_gap;

        if (left_total_height > left_available_height && left_total_height > 0.0f)
        {
            float scale = left_available_height / left_total_height;
            left_button_height *= scale;
            left_button_gap *= scale;
            left_slider_height *= scale;
        }

        int left_font_size = MathUtils::max(9, MathUtils::round_to_int(left_button_height * 0.52f));
        float left_begin_x = 0.0f;
        float left_cursor_y = left_top_y;

        Float2 scale_slider_begin = Float2(left_begin_x, left_cursor_y);
        Float2 scale_slider_end = scale_slider_begin + Float2(button_width, left_slider_height);
        scene_scale_slider.set_bounds(ui_renderer, scale_slider_begin, scale_slider_end, left_font_size);
        left_cursor_y += left_slider_height + left_button_gap;

        for (int i = 0; i < left_buttons_count; i++)
        {
            button_colors.set_element_visible(ui_renderer, i, is_visible);
            button_texts.set_element_visible(ui_renderer, i, is_visible);
            buttons.set_element_visible(i, is_visible);

            Float2 elem_begin = Float2(left_begin_x, left_cursor_y);
            Float2 elem_end = elem_begin + Float2(button_width, left_button_height);

            button_colors.ui_elements[i].set_bounds(ui_renderer, elem_begin, elem_end);
            button_texts.ui_elements[i].set_bounds(ui_renderer, elem_begin, elem_end);
            button_texts.ui_elements[i].set_font_size(ui_renderer, left_font_size);
            buttons.ui_elements[i].set_bounds(elem_begin, elem_end);

            left_cursor_y += left_button_height + left_button_gap;
        }

        // Right column: controls & settings + game speed slider (vertically centered with top-right exit clearance)
        int right_buttons_count = number_of_buttons - controls_start_index;
        float right_button_height = godot_screen_system.to_absolute_height(0.032f);
        float right_button_gap = godot_screen_system.to_absolute_height(0.004f);
        float right_slider_height = godot_screen_system.to_absolute_height(0.048f);
        float right_total_height =
            right_buttons_count * right_button_height +
            right_buttons_count * right_button_gap +
            right_slider_height;

        float right_max_allowed_height = window_height * 0.88f;
        if (right_total_height > right_max_allowed_height && right_total_height > 0.0f)
        {
            float scale = right_max_allowed_height / right_total_height;
            right_button_height *= scale;
            right_button_gap *= scale;
            right_slider_height *= scale;
            right_total_height = right_max_allowed_height;
        }

        int right_font_size = MathUtils::max(9, MathUtils::round_to_int(right_button_height * 0.52f));
        float right_begin_x = godot_screen_system.to_absolute_width(1.0f) - button_width;
        float right_cursor_y = window_height * 0.5f - 0.5f * right_total_height;

        for (int i = controls_start_index; i < number_of_buttons; i++)
        {
            button_colors.set_element_visible(ui_renderer, i, is_visible);
            button_texts.set_element_visible(ui_renderer, i, is_visible);
            buttons.set_element_visible(i, is_visible);

            Float2 elem_begin = Float2(right_begin_x, right_cursor_y);
            Float2 elem_end = elem_begin + Float2(button_width, right_button_height);

            button_colors.ui_elements[i].set_bounds(ui_renderer, elem_begin, elem_end);
            button_texts.ui_elements[i].set_bounds(ui_renderer, elem_begin, elem_end);
            button_texts.ui_elements[i].set_font_size(ui_renderer, right_font_size);
            buttons.ui_elements[i].set_bounds(elem_begin, elem_end);

            right_cursor_y += right_button_height + right_button_gap;

            if (i == slider_after_button_index)
            {
                Float2 slider_begin = Float2(right_begin_x, right_cursor_y);
                Float2 slider_end = slider_begin + Float2(button_width, right_slider_height);
                game_speed_slider.set_bounds(ui_renderer, slider_begin, slider_end, right_font_size);
                right_cursor_y += right_slider_height + right_button_gap;
            }
        }
    }

    void NavigationTestsUISystem::set_visible(GodotUIRenderer &ui_renderer, bool visible, GodotScreenSystem &godot_screen_system)
    {
        is_visible = visible;
        button_colors.set_visible(ui_renderer, visible);
        button_texts.set_visible(ui_renderer, visible);
        buttons.set_visible(visible);
        game_speed_slider.set_visible(ui_renderer, visible);
        scene_scale_slider.set_visible(ui_renderer, visible);
        telemetry_background.set_visible(ui_renderer, visible);
        telemetry_label.set_visible(ui_renderer, visible);

        if (visible)
        {
            highlights_initialized = false;
            update_buttons_size(ui_renderer, godot_screen_system);
        }
        else
        {
            reset_scene_scale(ui_renderer);
            if (snapshot_recorder.is_recording)
            {
                snapshot_recorder.stop_recording();
            }
        }
    }

    bool NavigationTestsUISystem::is_pointer_over_ui(const Float2 &screen_position)
    {
        if (!is_visible)
        {
            return false;
        }

        return buttons.is_any_button_hovered(screen_position) ||
               game_speed_slider.is_interacting(screen_position) ||
               scene_scale_slider.is_interacting(screen_position);
    }
}
