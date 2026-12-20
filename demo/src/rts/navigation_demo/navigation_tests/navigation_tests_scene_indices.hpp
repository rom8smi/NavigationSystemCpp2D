#ifndef NAVIGATION_TESTS_SCENE_INDICES_HPP
#define NAVIGATION_TESTS_SCENE_INDICES_HPP

namespace rts
{
    struct NavigationTestsSceneIndices
    {
        static constexpr int BLOCKED_DESTINATION = 0;
        static constexpr int BLOCKED_DESTINATION_WITH_BRIDGE = 1;
        static constexpr int CENTRAL_PASSAGE = 2;
        static constexpr int CHAINED_OBSTACLES = 3;
        static constexpr int CIRCLES = 4;
        static constexpr int RECTANGLE_SPAWNERS = 5;
        static constexpr int RECTANGLE_SPAWNERS_CIRCLE_OBSTACLES = 6;
        static constexpr int RECTANGLE_SPAWNERS_WITH_OBSTACLES = 7;
        static constexpr int RANDOM_DYNAMIC_OBSTACLES = 8;
        static constexpr int RANDOM_OBSTACLES = 9;
        static constexpr int RANDOM_ROTATED_OBSTACLES = 10;
        static constexpr int SPIRAL = 11;
        static constexpr int MANUAL_AGENT_CONTROLLER = 12;
        static constexpr int PATHS_RENDERING = 13;
        static constexpr int FILE_SAVE = 14;
        static constexpr int FILE_LOAD = 15;
        static constexpr int HEAD_ON_PAIR = 16;
        static constexpr int OPPOSING_CORRIDOR = 17;
        static constexpr int BUILDING_DETOUR = 18;
        static constexpr int DENSE_CROWD_CROSSING = 19;
        static constexpr int LARGE_SCALE_10K = 20;
        static constexpr int LARGE_SCALE_20K = 21;
        static constexpr int LARGE_SCALE_DYNAMIC_OBSTACLES = 22;
        static constexpr int STREAMING_TERRAIN = 23;
        static constexpr int MULTI_PASS_BATTLEFIELD = 24;
        static constexpr int DYNAMIC_TOWN_AND_GATES = 25;
        static constexpr int MIXED_RADIUS_RALLY = 26;
        static constexpr int LARGE_SCALE_BATTLEFIELD = 27;
        static constexpr int MAZE = 28;
    };
}

#endif
