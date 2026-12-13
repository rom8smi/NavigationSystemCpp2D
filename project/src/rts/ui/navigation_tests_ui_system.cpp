#include "navigation_tests_ui_system.hpp"
#include "ui_button_press_mode.hpp"
#include "rts/godot_wrapper/godot_utils.hpp"
#include "rts/math/rgba_presets.hpp"
#include "rts/navigation/navigation_file_export.hpp"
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
        last_highlighted_show_paths = false;
        highlights_initialized = false;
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
        button_names.push_back("Pause");
        button_names.push_back("Show Paths");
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
        scene_indices.push_back(BUTTON_PAUSE_TOGGLE);
        scene_indices.push_back(BUTTON_PATHS_TOGGLE);
        scene_indices.push_back(NavigationTestsSceneIndices::FILE_SAVE);
        scene_indices.push_back(NavigationTestsSceneIndices::FILE_LOAD);

        number_of_buttons = scene_indices.size();
    }

    void NavigationTestsUISystem::create_buttons(
        GodotUIRenderer &ui_renderer,
        GodotScreenSystem &godot_screen_system)
    {
        button_colors.create(ui_renderer, number_of_buttons);
        button_texts.create(ui_renderer, number_of_buttons);
        buttons.create(number_of_buttons);
        update_buttons_size(ui_renderer, godot_screen_system);

        Rgba button_color = Rgba(0.8f, 0.8f, 0.8f, 1.0f);
        button_colors.set_color(ui_renderer, button_color);

        int button_names_count = button_names.size();
        for (int i = 0; i < button_names_count; i++)
        {
            string name = "[center]" + button_names[i] + "[/center]";
            button_texts.set_text(ui_renderer, name, i);
        }

        button_texts.set_use_text_bbcode(ui_renderer, true);

        Rgba text_color = RgbaPresets::black();
        button_texts.set_text_color(ui_renderer, text_color);
    }

    void NavigationTestsUISystem::process(
        GodotUIRenderer &ui_renderer,
        NavigationTestsSystem &navigation_tests_system,
        GodotScreenSystem &godot_screen_system,
        NavigationSystem &navigation_system,
        GodotWorld &godot_world,
        MultimeshesSystem &multimeshes_system,
        const MouseMotion &mouse_motion,
        bool &is_paused,
        bool &show_paths)
    {
        if (MathUtils::abs(last_window_width - godot_screen_system.window_width) > 0.01f ||
            MathUtils::abs(last_window_height - godot_screen_system.window_height) > 0.01f)
        {
            update_buttons_size(ui_renderer, godot_screen_system);
            last_window_width = godot_screen_system.window_width;
            last_window_height = godot_screen_system.window_height;
        }

        int press_mode;
        int index;
        buttons.process(mouse_motion, press_mode, index);

        if (index != -1 && press_mode == UIButtonPressMode::PRESSED_DOWN)
        {
            int scene_index = scene_indices[index];
            if (scene_index == NavigationTestsSceneIndices::FILE_SAVE)
            {
                NavigationFileExport::save(navigation_system.obstacles, navigation_system.paddedWorldBounds);
            }
            else if (scene_index == BUTTON_PAUSE_TOGGLE)
            {
                is_paused = !is_paused;
            }
            else if (scene_index == BUTTON_PATHS_TOGGLE)
            {
                show_paths = !show_paths;
            }
            else
            {
                navigation_tests_system.set_scene_to_load(scene_index, navigation_system, godot_world, multimeshes_system);
            }
        }

        update_button_visuals(
            ui_renderer,
            navigation_tests_system.current_scene_index,
            is_paused,
            show_paths);
    }

    void NavigationTestsUISystem::update_button_visuals(
        GodotUIRenderer &ui_renderer,
        int current_scene_index,
        bool is_paused,
        bool show_paths)
    {
        if (highlights_initialized &&
            last_highlighted_scene_index == current_scene_index &&
            last_highlighted_paused == is_paused &&
            last_highlighted_show_paths == show_paths)
        {
            return;
        }

        Rgba default_color = Rgba(0.8f, 0.8f, 0.8f, 1.0f);
        Rgba active_scene_color = Rgba(0.65f, 0.82f, 1.0f, 1.0f);
        Rgba paused_color = Rgba(0.95f, 0.72f, 0.4f, 1.0f);
        Rgba paths_on_color = Rgba(0.62f, 0.9f, 0.72f, 1.0f);

        for (int i = 0; i < number_of_buttons; i++)
        {
            int button_id = scene_indices[i];
            if (button_id == BUTTON_PAUSE_TOGGLE)
            {
                button_colors.ui_elements[i].set_color(ui_renderer, is_paused ? paused_color : default_color);
                string label = is_paused ? "[center]Resume[/center]" : "[center]Pause[/center]";
                button_texts.set_text(ui_renderer, label, i);
            }
            else if (button_id == BUTTON_PATHS_TOGGLE)
            {
                button_colors.ui_elements[i].set_color(ui_renderer, show_paths ? paths_on_color : default_color);
                string label = show_paths ? "[center]Hide Paths[/center]" : "[center]Show Paths[/center]";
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
        last_highlighted_show_paths = show_paths;
        highlights_initialized = true;
    }

    void NavigationTestsUISystem::update_buttons_size(GodotUIRenderer &ui_renderer, GodotScreenSystem &godot_screen_system)
    {
        float button_width = godot_screen_system.to_absolute_width(0.2f);
        float button_height = godot_screen_system.to_absolute_height(0.036f);
        float button_gap = godot_screen_system.to_absolute_height(0.004f);
        float button_height_with_gap = button_height + button_gap;

        Float2 begin = Float2(
            godot_screen_system.to_absolute_width(1.0f) - button_width,
            godot_screen_system.to_absolute_height(0.5f) - 0.5f * button_height_with_gap * number_of_buttons);
        Float2 size = Float2(button_width, button_height);
        Float2 gap = Float2(0.0f, button_height_with_gap);

        button_colors.set_positions(ui_renderer, begin, size, gap);
        button_texts.set_positions(ui_renderer, begin, size, gap);
        buttons.set_positions(begin, size, gap);

        button_texts.set_font_size(ui_renderer, button_height * 0.5f);
    }

    void NavigationTestsUISystem::set_visible(GodotUIRenderer &ui_renderer, bool visible, GodotScreenSystem &godot_screen_system)
    {
        button_colors.set_visible(ui_renderer, visible);
        button_texts.set_visible(ui_renderer, visible);
        buttons.set_visible(visible);

        if (visible)
        {
            update_buttons_size(ui_renderer, godot_screen_system);
        }
    }

    bool NavigationTestsUISystem::is_pointer_over_ui(const Float2 &screen_position)
    {
        return buttons.is_any_button_hovered(screen_position);
    }
}
