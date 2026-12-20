#ifndef RTS_PBD_CONTACT_PAIR_HPP
#define RTS_PBD_CONTACT_PAIR_HPP

namespace rts
{
    struct PbdContactPair
    {
        int agent_a;
        int agent_b;
        float radii_sum;
        float inv_radii_sum;
        float radii_sum_sqr;
        unsigned char flags;
    };
}

#endif
