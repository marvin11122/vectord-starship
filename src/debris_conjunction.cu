// vectord-starship debris conjunction screening kernel (CUDA sm_61 Pascal)
// Purpose: pairwise distance screening for up to 1M Starlink satellites
// Computes minimum conjunction distance per satellite against debris catalog

extern "C" __global__ void conjunction_screen_kernel(
    const float* __restrict__ sat_pos,   // [n*3] satellite positions
    const float* __restrict__ deb_pos,   // [m*3] debris positions
    float* __restrict__ min_dist,       // [n] output min distances
    unsigned n, unsigned m)
{
    unsigned i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;

    float best = 1e30f;
    const float* s = sat_pos + i * 3;

    for (unsigned j = 0; j < m; ++j) {
        const float* d = deb_pos + j * 3;
        float dx = s[0] - d[0];
        float dy = s[1] - d[1];
        float dz = s[2] - d[2];
        float dist = sqrtf(dx*dx + dy*dy + dz*dz);
        if (dist < best) best = dist;
    }
    min_dist[i] = best;
}
