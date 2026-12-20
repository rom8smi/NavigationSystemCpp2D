#include "demo_camera_controller.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    DemoCameraController::DemoCameraController()
    {
        camera_size = 100.0f;
        min_camera_size = 5.0f;
        max_camera_size = 5000.0f;
        pan_drag_threshold_px = 6.0f;

        prev_middle_pressed = false;
        prev_right_pressed = false;
        middle_started_over_ui = false;
        right_started_over_ui = false;
        is_middle_panning = false;
        is_right_panning = false;
        rmb_dragged_this_press = false;
        middle_drag_start_screen = Float2(0.0f, 0.0f);
        right_drag_start_screen = Float2(0.0f, 0.0f);
        last_pan_screen = Float2(0.0f, 0.0f);
    }

    void DemoCameraController::reset(GodotWorld &godot_world, const Scene &scene)
    {
        camera_size = scene.camera_size;
        clear_pan_state();

        godot_world.set_camera_position(scene.camera_position);
        godot_world.set_camera_rotation(scene.camera_rotation);
        godot_world.set_camera_size(camera_size);
    }

    void DemoCameraController::frame_world_bounds(GodotWorld &godot_world, const Scene &scene, const Aabb &world_bounds)
    {
        float span_x = world_bounds.maxX - world_bounds.minX;
        float span_y = world_bounds.maxY - world_bounds.minY;
        float span = MathUtils::max(span_x, span_y);
        float center_x = 0.5f * (world_bounds.minX + world_bounds.maxX);
        float center_y = 0.5f * (world_bounds.minY + world_bounds.maxY);

        camera_size = MathUtils::clamp(span > 1.0f ? span : scene.camera_size, min_camera_size, max_camera_size);
        clear_pan_state();

        godot_world.set_camera_position(Float3(center_x, scene.camera_position.y, center_y));
        godot_world.set_camera_rotation(scene.camera_rotation);
        godot_world.set_camera_size(camera_size);
    }

    void DemoCameraController::scale_view(GodotWorld &godot_world, float linear_ratio)
    {
        camera_size = MathUtils::clamp(camera_size * linear_ratio, min_camera_size, max_camera_size);
        Float3 cam_pos = godot_world.camera_position;
        cam_pos.x *= linear_ratio;
        cam_pos.z *= linear_ratio;
        godot_world.set_camera_position(cam_pos);
        godot_world.set_camera_size(camera_size);
    }

    void DemoCameraController::apply_streaming_follow(GodotWorld &godot_world, const Float2 &delta_xz)
    {
        if (!is_middle_panning && !is_right_panning)
        {
            Float3 cam_pos = godot_world.camera_position;
            cam_pos.x += delta_xz.x;
            cam_pos.z += delta_xz.y;
            godot_world.set_camera_position(cam_pos);
        }
    }

    void DemoCameraController::clear_pan_state()
    {
        prev_middle_pressed = false;
        prev_right_pressed = false;
        middle_started_over_ui = false;
        right_started_over_ui = false;
        is_middle_panning = false;
        is_right_panning = false;
        rmb_dragged_this_press = false;
    }

    void DemoCameraController::update(
        GodotWorld &godot_world,
        const MouseMotion &mouse_motion,
        const InputState &input_state,
        bool pointer_over_ui,
        bool control_selected_agents,
        float delta)
    {
        if (!pointer_over_ui && (mouse_motion.wheel_delta > 0.001f || mouse_motion.wheel_delta < -0.001f))
        {
            Float2 world_before = godot_world.screen_to_world_xz(mouse_motion.screen_position);
            float factor = 1.0f - mouse_motion.wheel_delta * 0.12f;
            float new_size = MathUtils::clamp(camera_size * factor, min_camera_size, max_camera_size);
            if (MathUtils::abs(new_size - camera_size) > 0.0001f)
            {
                camera_size = new_size;
                godot_world.set_camera_size(camera_size);
                Float2 world_after = godot_world.screen_to_world_xz(mouse_motion.screen_position);
                Float2 shift = world_before - world_after;
                Float3 cam_pos = godot_world.camera_position;
                cam_pos.x += shift.x;
                cam_pos.z += shift.y;
                godot_world.set_camera_position(cam_pos);
            }
        }

        // Middle mouse button pan
        if (mouse_motion.middle_mouse_button_pressed)
        {
            if (!prev_middle_pressed)
            {
                middle_started_over_ui = pointer_over_ui;
                is_middle_panning = !middle_started_over_ui;
                middle_drag_start_screen = mouse_motion.screen_position;
                last_pan_screen = mouse_motion.screen_position;
            }
            else if (is_middle_panning)
            {
                Float2 prev_world = godot_world.screen_to_world_xz(last_pan_screen);
                Float2 cur_world = godot_world.screen_to_world_xz(mouse_motion.screen_position);
                Float2 delta_world = prev_world - cur_world;
                Float3 cam_pos = godot_world.camera_position;
                cam_pos.x += delta_world.x;
                cam_pos.z += delta_world.y;
                godot_world.set_camera_position(cam_pos);
                last_pan_screen = mouse_motion.screen_position;
            }
        }
        else
        {
            is_middle_panning = false;
            middle_started_over_ui = false;
        }
        prev_middle_pressed = mouse_motion.middle_mouse_button_pressed;

        // Right mouse button drag pan (> 6px threshold)
        if (mouse_motion.right_mouse_button_pressed)
        {
            if (!prev_right_pressed)
            {
                right_started_over_ui = pointer_over_ui;
                is_right_panning = false;
                rmb_dragged_this_press = false;
                right_drag_start_screen = mouse_motion.screen_position;
                last_pan_screen = mouse_motion.screen_position;
            }
            else if (!right_started_over_ui)
            {
                if (!is_right_panning)
                {
                    float dist_sqr = (mouse_motion.screen_position - right_drag_start_screen).length_squared();
                    if (dist_sqr > pan_drag_threshold_px * pan_drag_threshold_px)
                    {
                        is_right_panning = true;
                        rmb_dragged_this_press = true;
                        last_pan_screen = mouse_motion.screen_position;
                    }
                }
                else
                {
                    Float2 prev_world = godot_world.screen_to_world_xz(last_pan_screen);
                    Float2 cur_world = godot_world.screen_to_world_xz(mouse_motion.screen_position);
                    Float2 delta_world = prev_world - cur_world;
                    Float3 cam_pos = godot_world.camera_position;
                    cam_pos.x += delta_world.x;
                    cam_pos.z += delta_world.y;
                    godot_world.set_camera_position(cam_pos);
                    last_pan_screen = mouse_motion.screen_position;
                }
            }
        }
        else
        {
            is_right_panning = false;
        }
        prev_right_pressed = mouse_motion.right_mouse_button_pressed;

        // WASD / Arrow keyboard pan when controlling camera
        if (!control_selected_agents)
        {
            float pan_x = 0.0f;
            float pan_z = 0.0f;
            if (input_state.key_a || input_state.key_left)
            {
                pan_x -= 1.0f;
            }
            if (input_state.key_d || input_state.key_right)
            {
                pan_x += 1.0f;
            }
            if (input_state.key_w || input_state.key_up)
            {
                pan_z -= 1.0f;
            }
            if (input_state.key_s || input_state.key_down)
            {
                pan_z += 1.0f;
            }

            if (pan_x != 0.0f || pan_z != 0.0f)
            {
                float pan_speed = camera_size * 0.7f * delta;
                Float3 cam_pos = godot_world.camera_position;
                cam_pos.x += pan_x * pan_speed;
                cam_pos.z += pan_z * pan_speed;
                godot_world.set_camera_position(cam_pos);
            }
        }
    }
}
