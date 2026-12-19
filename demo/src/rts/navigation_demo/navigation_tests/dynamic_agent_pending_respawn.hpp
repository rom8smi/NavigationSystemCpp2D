#ifndef DYNAMIC_AGENT_PENDING_RESPAWN_HPP
#define DYNAMIC_AGENT_PENDING_RESPAWN_HPP

namespace rts
{
    struct DynamicAgentPendingRespawn
    {
        int spawner_index;
        float delay_remaining;
    };
}

#endif
