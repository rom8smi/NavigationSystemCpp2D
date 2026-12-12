#ifndef GODOT_NODE_WRAPPER_HPP
#define GODOT_NODE_WRAPPER_HPP

#ifndef RTS_HEADLESS
#include <godot_cpp/classes/node.hpp>

using namespace godot;
#endif

namespace rts
{
    struct GodotNodeWrapper
    {
#ifndef RTS_HEADLESS
        Node *node;
#else
        void *node;
#endif
    };
}

#endif
