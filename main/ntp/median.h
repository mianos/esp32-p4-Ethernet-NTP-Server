/* Order statistics for the small fixed arrays this module sorts: the TxLag
 * probe's ring, the reply-cost ring and ServePath's per-client halves. Four
 * hand-rolled insertion sorts and two median conventions lived in two files
 * before this, and neither said why it took the lower or the upper middle. */
#pragma once

#include <cstddef>
#include <cstdint>

namespace order {

/* Insertion sort in place. These arrays are 15 to 32 entries. */
inline void sort(int64_t *v, std::size_t n)
{
    for (std::size_t i = 1; i < n; ++i) {
        const int64_t x = v[i];
        std::size_t   j = i;
        while (j > 0 && v[j - 1] > x) {
            v[j] = v[j - 1];
            --j;
        }
        v[j] = x;
    }
}

/* The median of an already-sorted array. `upper` selects the later element of an
 * even count and `lower` the earlier one; a caller that cares must say which. */
inline int64_t middle(const int64_t *sorted, std::size_t n, bool upper)
{
    if (n == 0) {
        return 0;
    }
    return upper ? sorted[n / 2] : sorted[(n - 1) / 2];
}

}  // namespace order
