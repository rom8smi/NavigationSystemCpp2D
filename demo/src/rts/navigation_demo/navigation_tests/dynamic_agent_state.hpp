#ifndef DYNAMIC_AGENT_STATE_HPP
#define DYNAMIC_AGENT_STATE_HPP

namespace rts
{
    struct DynamicAgentState
    {
        int spawner_index;
        bool has_arrived;
        float wait_time_remaining;
    };
}

#endif
