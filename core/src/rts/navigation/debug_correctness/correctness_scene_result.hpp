#ifndef RTS_CORRECTNESS_SCENE_RESULT_HPP
#define RTS_CORRECTNESS_SCENE_RESULT_HPP

#include <string>
#include "correctness_nav_mesh_report.hpp"
#include "correctness_pathfinding_report.hpp"
#include "correctness_agents_report.hpp"

using namespace std;

namespace rts
{
    struct CorrectnessSceneResult
    {
        string scene_name;
        int scene_index;
        CorrectnessNavMeshReport nav_mesh;
        CorrectnessPathfindingReport pathfinding;
        CorrectnessAgentsReport agents;

        CorrectnessSceneResult();
    };
}

#endif
