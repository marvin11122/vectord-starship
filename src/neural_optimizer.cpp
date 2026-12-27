#include "starship/neural_optimizer.h"
#include <immintrin.h>
#include <algorithm>

namespace VectorD::Starship {

NeuralOptimizer::NeuralOptimizer(size_t dim, double entropy_rate)
    : memory_(dim, 0.0), rng_(0x53544152u), entropy_(entropy_rate), dim_(dim), acceptance_rate_(1.0) {}

void NeuralOptimizer::step(double cost_gradient_norm) {
    // SSE4.2 vectorized perturbation
    __m128d entropy_vec = _mm_set1_pd(entropy_);
    __m128d grad_vec = _mm_set1_pd(cost_gradient_norm);

    for (size_t i = 0; i + 1 < memory_.size(); i += 2) {
        __m128d mem = _mm_loadu_pd(&memory_[i]);
        __m128d perturb = _mm_set_pd(
            (double)(rng_() % 1000) / 1000.0 - 0.5,
            (double)(rng_() % 1000) / 1000.0 - 0.5
        );
        __m128d scaled = _mm_mul_pd(perturb, entropy_vec);
        __m128d grad_term = _mm_mul_pd(entropy_vec, grad_vec);
        __m128d update = _mm_add_pd(scaled, grad_term);
        __m128d result = _mm_add_pd(mem, update);
        _mm_storeu_pd(&memory_[i], result);
    }
    // Handle odd dimension
    if (memory_.size() % 2 == 1) {
        size_t last = memory_.size() - 1;
        double perturb = ((double)(rng_() % 1000) / 1000.0 - 0.5) * entropy_;
        memory_[last] += perturb + entropy_ * cost_gradient_norm;
    }
    // Entropy decay (annealing)
    entropy_ *= 0.999;
}

VectorMem4D NeuralOptimizer::query_state() const {
    VectorMem4D out{};
    if (memory_.size() >= 4) {
        out.w[0] = memory_[0];
        out.w[1] = memory_[dim_/4];
        out.w[2] = memory_[dim_/2];
        out.w[3] = memory_[dim_-1];
    }
    return out;
}

void NeuralOptimizer::reset() {
    std::fill(memory_.begin(), memory_.end(), 0.0);
    entropy_ = 0.01;
    acceptance_rate_ = 1.0;
}

} // namespace VectorD::Starship