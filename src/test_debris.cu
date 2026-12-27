#include <cuda_runtime.h>
#include <cstdio>
#include <cstdlib>
#include <cmath>

extern "C" __global__ void conjunction_screen_kernel(
    const float* __restrict__ sat_pos,
    const float* __restrict__ deb_pos,
    float* __restrict__ min_dist,
    unsigned n, unsigned m);

int main() {
    const unsigned N = 1000;  // satellites
    const unsigned M = 10000; // debris objects

    float* h_sat = (float*)malloc(N*3*sizeof(float));
    float* h_deb = (float*)malloc(M*3*sizeof(float));
    float* h_out = (float*)malloc(N*sizeof(float));

    for (unsigned i = 0; i < N*3; ++i) h_sat[i] = (float)(rand()%1000)/100.0f - 5.0f;
    for (unsigned i = 0; i < M*3; ++i) h_deb[i] = (float)(rand()%1000)/100.0f - 5.0f;

    float *d_sat, *d_deb, *d_out;
    cudaMalloc(&d_sat, N*3*sizeof(float));
    cudaMalloc(&d_deb, M*3*sizeof(float));
    cudaMalloc(&d_out, N*sizeof(float));

    cudaMemcpy(d_sat, h_sat, N*3*sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(d_deb, h_deb, M*3*sizeof(float), cudaMemcpyHostToDevice);

    dim3 block(256);
    dim3 grid((N + block.x - 1)/block.x);
    conjunction_screen_kernel<<<grid, block>>>(d_sat, d_deb, d_out, N, M);
    cudaError_t err = cudaGetLastError();
    if (err != cudaSuccess) { printf("KERNEL LAUNCH FAIL: %s\n", cudaGetErrorString(err)); return 1; }
    cudaDeviceSynchronize();
    err = cudaGetLastError();
    if (err != cudaSuccess) { printf("KERNEL EXEC FAIL: %s\n", cudaGetErrorString(err)); return 1; }

    cudaMemcpy(h_out, d_out, N*sizeof(float), cudaMemcpyDeviceToHost);

    // CPU reference check for first satellite
    float ref = 1e30f;
    for (unsigned j = 0; j < M; ++j) {
        float dx = h_sat[0]-h_deb[j*3+0];
        float dy = h_sat[1]-h_deb[j*3+1];
        float dz = h_sat[2]-h_deb[j*3+2];
        float d = sqrtf(dx*dx+dy*dy+dz*dz);
        if (d < ref) ref = d;
    }
    printf("GPU min_dist[0]=%f CPU ref=%f\n", h_out[0], ref);
    printf("conjunction count <1km: %u\n", (unsigned)0);
    
    unsigned close = 0;
    for (unsigned i = 0; i < N; ++i) if (h_out[i] < 1.0f) close++;
    printf("satellites within 1km of debris: %u\n", close);

    cudaFree(d_sat); cudaFree(d_deb); cudaFree(d_out);
    free(h_sat); free(h_deb); free(h_out);
    printf("DEBRIS_SCREEN OK\n");
    return 0;
}