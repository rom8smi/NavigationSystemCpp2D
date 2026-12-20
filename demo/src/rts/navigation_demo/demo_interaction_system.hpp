#ifndef DEMO_INTERACTION_SYSTEM_HPP
#define DEMO_INTERACTION_SYSTEM_HPP

#include <vector>
#include "rts/navigation/navigation_system.hpp"
#include "rts/navigation_demo/navigation_tests/navigation_tests_system.hpp"
#include "rts/navigation_demo/demo_camera_controller.hpp"
#include "rts/godot_wrapper/godot_world.hpp"
#include "rts/godot_wrapper/godot_ui_renderer.hpp"
#include "rts/rendering/multimeshes_system.hpp"
#include "rts/input/mouse_motion.hpp"
#include "rts/input/input_state.hpp"
#include "rts/ui/ui_color_rect.hpp"

using namespace std;

namespace rts
{
    struct DemoInteractionSystem
    {
        int quad_mesh_index;
        int circle_mesh_index;
        int selection_marks_multimesh_index;
        int paths_multimesh_index;
        int target_capsule_mesh_index;
        int target_material_index;
        int target_mesh_instance_index;

        bool has_selection_rect_ui;
        UIColorRect selection_rect_ui;

        vector<int> selected_agents;
        vector<Float2> render_path_points;
        vector<int> render_path_starts;
        vector<int> render_path_counts;
        vector<Float2> trace_waypoint_buffer;
        vector<Float2> cached_path_points;
        vector<int> cached_path_starts;
        vector<int> cached_path_counts;
        vector<Float2> cached_path_destinations;
        int cached_path_solver_mode;
        bool is_selecting;
        bool is_box_selecting;
        bool prev_left_pressed;
        bool prev_right_pressed;
        bool right_started_over_ui;
        Float2 drag_start_screen;

        bool is_paused;
        bool step_once_requested;
        bool control_selected_agents;
        bool show_paths;
        bool show_nav_mesh;
        bool show_obstacles;
        bool has_manual_target;
        Float2 manual_target_position;
        float manual_control_speed;
        float drag_threshold_px;

        DemoInteractionSystem();
        void start(GodotWorld &godot_world, MultimeshesSystem &multimeshes_system);
        void create_selection_rect_ui(GodotUIRenderer &ui_renderer);
        void on_scene_loaded(
            const NavigationTestsSystem &navigation_tests_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system,
            GodotUIRenderer &ui_renderer);
        void on_scene_rescaled(
            float linear_ratio,
            const NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system);
        void reset(
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system,
            GodotUIRenderer &ui_renderer);
        void remap_selected_agents(const vector<int> &new_indices);
        void process_input(
            NavigationSystem &navigation_system,
            NavigationTestsSystem &navigation_tests_system,
            const DemoCameraController &camera_controller,
            GodotWorld &godot_world,
            GodotUIRenderer &ui_renderer,
            MultimeshesSystem &multimeshes_system,
            const MouseMotion &mouse_motion,
            const InputState &input_state,
            bool pointer_over_ui,
            float delta);
        void update_selection_rect_ui(GodotUIRenderer &ui_renderer, const Float2 &a, const Float2 &b, bool visible);
        void select_by_click(
            const Float2 &screen_position,
            NavigationSystem &navigation_system,
            const DemoCameraController &camera_controller,
            GodotWorld &godot_world);
        void select_by_box(
            const Float2 &a,
            const Float2 &b,
            NavigationSystem &navigation_system,
            GodotWorld &godot_world);
        void move_selected_agents(
            const Float2 &world_destination,
            NavigationSystem &navigation_system);
        void update_manual_agent_controls(
            NavigationSystem &navigation_system,
            const NavigationTestsSystem &navigation_tests_system,
            const InputState &input_state,
            float delta);
        void update_visuals(
            const NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system);
        void add_quad_instance(
            MultimeshesSystem &multimeshes_system,
            int multimesh_index,
            int instance_index,
            const Float3 &position,
            const Float3 &scale,
            float rotation_y,
            const Rgba &color);
        static Mesh create_unit_circle_mesh_xz(int segments);
    };
}

#endif
