#include "input_state.hpp"

namespace rts
{
    InputState::InputState()
    {
        reset();
    }

    void InputState::reset()
    {
        key_w = false;
        key_a = false;
        key_s = false;
        key_d = false;
        key_up = false;
        key_down = false;
        key_left = false;
        key_right = false;
        key_shift = false;
    }
}
