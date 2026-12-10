#ifndef RTS_AGENT_TYPE_HPP
#define RTS_AGENT_TYPE_HPP

namespace rts
{
    struct AgentType
    {
        float radius;
        bool isStatic;
        float speed;
        bool softLocalAvoidance;
    };
}

#endif
