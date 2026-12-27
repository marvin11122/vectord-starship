#include <cuda_runtime.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <vector>

extern "C" __global__ void conjunction_screen_kernel(
    const float* __restrict__ sat_pos,
    const float* __restrict__ deb_pos,
    float* __restrict__ min_dist,
    unsigned n, unsigned m);

#define CUDA_CHECK(call) do { \
    const cudaError_t e_ = (call); \
    if (e_ != cudaSuccess) { \
        std::fprintf(stderr, "CUDA failure at %s:%d: %s\n", \
                     __FILE__, __LINE__, cudaGetErrorString(e_)); \
        return 1; \
    } \
} while (0)

static unsigned next_random(unsigned& state) {
    state = state * 1664525U + 1013904223U;
    return state;
}

static double cpu_nearest(const float* sat, const float* debris, unsigned m) {
    if (m == 0U) return std::numeric_limits<double>::infinity();
    double best_sq = std::numeric_limits<double>::infinity();
    for (unsigned j = 0; j < m; ++j) {
        const double dx = static_cast<double>(sat[0]) - debris[3U*j + 0U];
        const double dy = static_cast<double>(sat[1]) - debris[3U*j + 1U];
        const double dz = static_cast<double>(sat[2]) - debris[3U*j + 2U];
        best_sq = std::min(best_sq, dx*dx + dy*dy + dz*dz);
    }
    return std::sqrt(best_sq);
}

int main() {
    constexpr unsigned N = 1000U;
    constexpr unsigned M = 10000U;
    constexpr float ABS_TOL = 2.0e-5f;
    constexpr float REL_TOL = 2.0e-5f;

    std::vector<float> sat(static_cast<size_t>(N) * 3U);
    std::vector<float> debris(static_cast<size_t>(M) * 3U);
    std::vector<float> gpu_out(N, 0.0f);

    unsigned rng = 0x51A7B00BU;
    for (float& x : sat)
        x = static_cast<float>(next_random(rng) % 200001U) / 10000.0f - 10.0f;
    for (float& x : debris)
        x = static_cast<float>(next_random(rng) % 200001U) / 10000.0f - 10.0f;

    // Force a known exact nearest neighbour for satellite zero.
    debris[0] = sat[0] + 0.25f;
    debris[1] = sat[1];
    debris[2] = sat[2];

    float *d_sat = nullptr, *d_debris = nullptr, *d_out = nullptr;
    CUDA_CHECK(cudaMalloc(reinterpret_cast<void**>(&d_sat), sat.size() * sizeof(float)));
    CUDA_CHECK(cudaMalloc(reinterpret_cast<void**>(&d_debris), debris.size() * sizeof(float)));
    CUDA_CHECK(cudaMalloc(reinterpret_cast<void**>(&d_out), gpu_out.size() * sizeof(float)));
    CUDA_CHECK(cudaMemcpy(d_sat, sat.data(), sat.size() * sizeof(float), cudaMemcpyHostToDevice));
    CUDA_CHECK(cudaMemcpy(d_debris, debris.data(), debris.size() * sizeof(float), cudaMemcpyHostToDevice));

    constexpr unsigned BLOCK = 256U;
    const unsigned grid = (N + BLOCK - 1U) / BLOCK;
    conjunction_screen_kernel<<<grid, BLOCK>>>(d_sat, d_debris, d_out, N, M);
    CUDA_CHECK(cudaGetLastError());
    CUDA_CHECK(cudaDeviceSynchronize());
    CUDA_CHECK(cudaMemcpy(gpu_out.data(), d_out, gpu_out.size() * sizeof(float),
                          cudaMemcpyDeviceToHost));

    unsigned failures = 0U;
    for (unsigned i = 0; i < N; ++i) {
        const double ref = cpu_nearest(&sat[static_cast<size_t>(i) * 3U],
                                       debris.data(), M);
        const double err = std::fabs(static_cast<double>(gpu_out[i]) - ref);
        const double tol = ABS_TOL + REL_TOL * std::fabs(ref);
        if (!std::isfinite(gpu_out[i]) || err > tol) {
            if (failures < 8U)
                std::fprintf(stderr, "mismatch i=%u gpu=%.9g cpu=%.17g err=%.3g tol=%.3g\n",
                             i, gpu_out[i], ref, err, tol);
            ++failures;
        }
    }

    const unsigned close = static_cast<unsigned>(
        std::count_if(gpu_out.begin(), gpu_out.end(),
                      [](float d) { return d < 1.0f; }));

    CUDA_CHECK(cudaFree(d_sat));
    CUDA_CHECK(cudaFree(d_debris));
    CUDA_CHECK(cudaFree(d_out));

    if (failures != 0U) {
        std::fprintf(stderr, "DEBRIS_SCREEN FAIL: %u/%u mismatches\n", failures, N);
        return 1;
    }

    std::printf("DEBRIS_SCREEN PASS: %u/%u satellites matched CPU double reference; "
                "satellite[0] distance=%.6f; below-1-unit=%u\n",
                N, N, gpu_out[0], close);
    return 0;
}
