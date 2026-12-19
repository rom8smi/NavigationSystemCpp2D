#ifndef MAZE_AGENT_STATE_HPP
#define MAZE_AGENT_STATE_HPP

namespace rts
{
    struct MazeAgentState
    {
        int group_index;
        int escape_side;
        bool has_escaped;
        float wait_time_remaining;
    };
}

#endif
