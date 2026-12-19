#ifndef NAVIGATION_TESTS_UI_SYSTEM_HPP
#define NAVIGATION_TESTS_UI_SYSTEM_HPP

#include "rts/navigation_demo/navigation_tests/navigation_tests_system.hpp"
#include "rts/navigation_demo/demo_interaction_system.hpp"
#include "rts/navigation_demo/snapshot_recorder.hpp"
#include "rts/godot_wrapper/godot_screen_system.hpp"
#include "rts/math/float2.hpp"
#include "rts/math/rgba.hpp"
#include "rts/ui/color_rect_ui_directional_group.hpp"
#include "rts/ui/text_ui_directional_group.hpp"
#include "rts/ui/button_ui_directional_group.hpp"
#include "rts/ui/ui_slider.hpp"
#include "rts/ui/ui_color_rect.hpp"
#include "rts/ui/ui_rich_text_label.hpp"

namespace rts
{
    struct NavigationTestsUISystem
    {
        static constexpr int GAME_SPEED_MIN_STEP = 0;
        static constexpr int GAME_SPEED_MAX_STEP = 14;
        static constexpr int GAME_SPEED_DEFAULT_STEP = 7;
        static constexpr int SCENE_SCALE_MIN_STEP = 0;
        static constexpr int SCENE_SCALE_MAX_STEP = 14;
        static constexpr int SCENE_SCALE_DEFAULT_STEP = 7;
        static constexpr int BUTTON_PAUSE_TOGGLE = -10;
        static constexpr int BUTTON_PATHS_TOGGLE = -11;
        static constexpr int BUTTON_CONTROL_MODE_TOGGLE = -12;
        static constexpr int BUTTON_NAVMESH_TOGGLE = -13;
        static constexpr int BUTTON_RECORD_SNAPSHOTS_TOGGLE = -14;
        static constexpr int BUTTON_CLEAR_RECORDINGS = -15;
        static constexpr int BUTTON_CROWD_SOLVER_TOGGLE = -16;
        static constexpr int BUTTON_NAVMESH_BUILDER_TOGGLE = -17;
        static constexpr int BUTTON_OBSTACLES_TOGGLE = -18;
        static constexpr int BUTTON_STEP_ONCE = -19;
        static constexpr int BUTTON_RESET_SCENE = -20;

        ColorRectUIDirectionalGroup button_colors;
        TextUIDirectionalGroup button_texts;
        ButtonUIDirectionalGroup buttons;
        UISlider game_speed_slider;
        UISlider scene_scale_slider;
        UIColorRect telemetry_background;
        UIRichTextLabel telemetry_label;
        SnapshotRecorder snapshot_recorder;

        int number_of_buttons;
        int controls_start_index;
        int slider_after_button_index;
        vector<string> button_names;
        vector<int> scene_indices;
        bool scene_scale_pending_apply;
        float last_window_width;
        float last_window_height;
        int last_highlighted_scene_index;
        bool last_highlighted_paused;
        bool last_highlighted_control_agents;
        bool last_highlighted_show_paths;
        bool last_highlighted_show_nav_mesh;
        bool last_highlighted_show_obstacles;
        bool last_highlighted_recording;
        int last_highlighted_crowd_solver_mode;
        int last_highlighted_nav_mesh_builder_mode;
        bool highlights_initialized;
        bool is_visible;
        float telemetry_timer;
        float telemetry_fps_accum;
        int telemetry_fps_frames;
        int telemetry_last_fps;

        void create(
            GodotUIRenderer &ui_renderer,
            GodotScreenSystem &godot_screen_system);
        void add_button_definition(const string &label, int scene_index);
        void set_button_and_scene_references();
        void create_buttons(
            GodotUIRenderer &ui_renderer,
            GodotScreenSystem &godot_screen_system);
        void create_telemetry_hud(GodotUIRenderer &ui_renderer);
        void update_telemetry(
            GodotUIRenderer &ui_renderer,
            NavigationSystem &navigation_system,
            float delta,
            bool force_refresh);
        void reset_game_speed(GodotUIRenderer &ui_renderer, float &game_speed);
        void reset_scene_scale(GodotUIRenderer &ui_renderer);
        void update(
            GodotUIRenderer &ui_renderer,
            NavigationTestsSystem &navigation_tests_system,
            GodotScreenSystem &godot_screen_system,
            NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system,
            const MouseMotion &mouse_motion,
            DemoInteractionSystem &demo_interaction_system,
            float &game_speed,
            float delta);
        static float compute_game_speed_from_step(int step);
        static string format_game_speed_label(int step, float speed);
        static float compute_scene_scale_from_step(int step);
        static string format_scene_scale_label(int step, float scale);
        void update_button_visuals(
            GodotUIRenderer &ui_renderer,
            int current_scene_index,
            bool is_paused,
            bool control_selected_agents,
            bool show_paths,
            bool show_nav_mesh,
            bool show_obstacles,
            bool is_recording,
            int crowd_solver_mode,
            int nav_mesh_builder_mode);
        void update_buttons_size(GodotUIRenderer &ui_renderer, GodotScreenSystem &godot_screen_system);
        void set_visible(GodotUIRenderer &ui_renderer, bool visible, GodotScreenSystem &godot_screen_system);
        bool is_pointer_over_ui(const Float2 &screen_position);
    };
}

#endif
