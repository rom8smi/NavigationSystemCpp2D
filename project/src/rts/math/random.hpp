#ifndef RANDOM_HPP
#define RANDOM_HPP

#include <cstdint>

namespace rts
{
	// Linear congruential generator based on https://stackoverflow.com/questions/10198758/how-to-get-current-seed-from-c-rand
	struct Random
	{
		uint64_t seed;
		float random_max;
		static bool use_fixed_time_seed;
		static uint64_t fixed_time_seed_value;

		Random();
		Random(uint64_t p_seed);
		int next_int();
		int next_int(int min, int max);
		float next_float();
		float next_float(float min, float max);
		uint64_t get_seed();
		void set_seed(uint64_t p_seed);
		void set_seed_to_current_time(uint64_t p_seed_offset);
		static void set_fixed_time_seed(bool enabled, uint64_t seed_value);
	};
}

#endif
