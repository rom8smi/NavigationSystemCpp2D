#ifndef NAVIGATION_SYSTEM_INPUT_STATE_HPP
#define NAVIGATION_SYSTEM_INPUT_STATE_HPP

namespace rts
{
    struct InputState
    {
        static constexpr int KEY_CODE_W = 0;
        static constexpr int KEY_CODE_A = 1;
        static constexpr int KEY_CODE_S = 2;
        static constexpr int KEY_CODE_D = 3;
        static constexpr int KEY_CODE_LEFT = 4;
        static constexpr int KEY_CODE_UP = 5;
        static constexpr int KEY_CODE_RIGHT = 6;
        static constexpr int KEY_CODE_DOWN = 7;
        static constexpr int KEY_CODE_SHIFT = 8;

        bool key_w;
        bool key_a;
        bool key_s;
        bool key_d;
        bool key_up;
        bool key_down;
        bool key_left;
        bool key_right;
        bool key_shift;

        InputState();
        void reset();
    };
}

#endif
