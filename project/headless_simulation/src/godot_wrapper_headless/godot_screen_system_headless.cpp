#include "rts/godot_wrapper/godot_screen_system.hpp"

namespace rts
{
    void GodotScreenSystem::start(GodotWorld &godot_world)
    {
        update_screen_size(godot_world);
    }

    void GodotScreenSystem::update(GodotWorld &godot_world)
    {
        update_screen_size(godot_world);
    }

    void GodotScreenSystem::update_screen_size(GodotWorld &godot_world)
    {
        width = 1920;
        height = 1080;
        window_width = 1920.0f;
        window_height = 1080.0f;
        mean_size = 1500.0f;
        mean_size_reciprocal = 1.0f / mean_size;
    }

    float GodotScreenSystem::to_absolute_width(float relative_width)
    {
        return relative_width * window_width;
    }

    float GodotScreenSystem::to_absolute_height(float relative_height)
    {
        return relative_height * window_height;
    }

    bool GodotScreenSystem::is_on_screen(
        Float3 &position,
        Float3 &camera_position,
        Float3 &camera_look_direction,
        GodotWorld &godot_world)
    {
        Float2 screen_position = godot_world.world_to_screen_position(position);

        if (screen_position.x >= 0.0f &&
            screen_position.x <= width &&
            screen_position.y >= 0.0f &&
            screen_position.y <= height &&
            !is_behind_camera(position, camera_position, camera_look_direction))
        {
            return true;
        }
        return false;
    }

    bool GodotScreenSystem::is_behind_camera(
        Float3 &position,
        Float3 &camera_position,
        Float3 &camera_look_direction)
    {
        Float3 direction = (position - camera_position).normalized();
        if (camera_look_direction.dot(direction) < 0.0f)
        {
            return true;
        }

        return false;
    }

    bool GodotScreenSystem::save_screenshot(GodotWorld &godot_world, const string &file_path)
    {
        return false;
    }
}
