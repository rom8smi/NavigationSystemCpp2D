#include "navigation_tests_scene_loader.hpp"
#include "rts/math/angle_utils.hpp"

namespace rts
{
    void NavigationTestsSceneLoader::setup(Scene &scene)
    {
        scene.camera_position = Float3(0.0f, 1000.0f, 0.0f);
        scene.camera_rotation = Float3(AngleUtils::degrees_to_radians(-90.0f), AngleUtils::degrees_to_radians(0.0f), 0.0f);
        scene.perspective_camera = false;
        scene.camera_size = 100.0f;
        scene.camera_fov = 60.0f;

        scene.show_terrain = false;

        scene.run_navigation_tests = true;
    }
}
