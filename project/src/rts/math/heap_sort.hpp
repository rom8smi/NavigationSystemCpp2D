#ifndef RTS_HEAP_SORT_HPP
#define RTS_HEAP_SORT_HPP

#include <vector>

using namespace std;

namespace rts
{
	struct HeapSort
	{
		static void Sort(vector<int> &indices, vector<float> &data);
		static void Sort(vector<int> &indices, vector<double> &data);
		static void Sort(vector<int> &data);
	};
}

#endif
