#ifndef DEMO_CAMERA_CONTROLLER_HPP
#define DEMO_CAMERA_CONTROLLER_HPP

#include "rts/godot_wrapper/godot_world.hpp"
#include "rts/input/mouse_motion.hpp"
#include "rts/input/input_state.hpp"
#include "rts/scene/scene.hpp"
#include "rts/navigation/aabb.hpp"

namespace rts
{
    struct DemoCameraController
    {
        float camera_size;
        float min_camera_size;
        float max_camera_size;
        float pan_drag_threshold_px;

        bool prev_middle_pressed;
        bool prev_right_pressed;
        bool middle_started_over_ui;
        bool right_started_over_ui;
        bool is_middle_panning;
        bool is_right_panning;
        bool rmb_dragged_this_press;
        Float2 middle_drag_start_screen;
        Float2 right_drag_start_screen;
        Float2 last_pan_screen;

        DemoCameraController();
        void reset(GodotWorld &godot_world, const Scene &scene);
        void frame_world_bounds(GodotWorld &godot_world, const Scene &scene, const Aabb &world_bounds);
        void scale_view(GodotWorld &godot_world, float linear_ratio);
        void apply_streaming_follow(GodotWorld &godot_world, const Float2 &delta_xz);
        void clear_pan_state();
        void update(
            GodotWorld &godot_world,
            const MouseMotion &mouse_motion,
            const InputState &input_state,
            bool pointer_over_ui,
            bool control_selected_agents,
            float delta);
    };
}

#endif
