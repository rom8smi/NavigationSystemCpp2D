#ifndef MAZE_AGENT_GROUP_DEFINITION_HPP
#define MAZE_AGENT_GROUP_DEFINITION_HPP

#include "rts/math/rgba.hpp"

namespace rts
{
    struct MazeAgentGroupDefinition
    {
        Rgba color;
        int agent_type;
        int escape_side;
        int number_to_spawn;
    };
}

#endif
