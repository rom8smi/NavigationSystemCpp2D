#ifndef RTS_KD_TREE_NODE_HPP
#define RTS_KD_TREE_NODE_HPP

namespace rts
{
    struct KdTreeNode
    {
        float split_value;
        int axis;
        int start_or_right_child;
        int count;
    };
}

#endif
