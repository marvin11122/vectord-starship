// CUDA sm_61-compatible snapshot distance screening.
//
// IMPORTANT: this is an instantaneous Cartesian nearest-distance kernel.
// It is NOT a time-of-closest-approach / conjunction-probability propagator.
// Inputs must use the same Cartesian frame and distance unit.

#include <math.h>
#include <stddef.h>

extern "C" __global__ void conjunction_screen_kernel(
    const float* __restrict__ sat_pos,   // [n][x,y,z]
    const float* __restrict__ deb_pos,   // [m][x,y,z]
    float* __restrict__ min_dist,        // [n], same distance unit as inputs
    unsigned n, unsigned m)
{
    const unsigned i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;

    // Empty debris catalog has no finite nearest neighbour.
    if (m == 0U) {
        min_dist[i] = INFINITY;
        return;
    }

    const size_t si = static_cast<size_t>(i) * 3U;
    const float sx = sat_pos[si + 0U];
    const float sy = sat_pos[si + 1U];
    const float sz = sat_pos[si + 2U];

    float best_sq = INFINITY;
    for (unsigned j = 0; j < m; ++j) {
        const size_t dj = static_cast<size_t>(j) * 3U;
        const float dx = sx - deb_pos[dj + 0U];
        const float dy = sy - deb_pos[dj + 1U];
        const float dz = sz - deb_pos[dj + 2U];
        const float d2 = dx * dx + dy * dy + dz * dz;
        if (d2 < best_sq) best_sq = d2;
    }

    min_dist[i] = sqrtf(best_sq);
}
