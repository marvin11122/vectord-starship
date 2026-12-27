// Deterministic greedy list scheduler for precedence-constrained tasks.
// This is a heuristic, NOT an optimal makespan solver.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <stdexcept>
#include <vector>

namespace VectorD::SupplyChain {

struct ProdTask {
    std::uint32_t id;
    double duration;
    std::vector<std::uint32_t> deps; // dependency task IDs; IDs must be [0, tasks.size())
};

struct ScheduleOut {
    std::vector<double> start_times;
    std::vector<double> finish_times;
    double makespan;
};

ScheduleOut schedule_production(const std::vector<ProdTask>& tasks, unsigned machines) {
    const std::size_t n = tasks.size();
    if (n == 0U) return {{}, {}, 0.0};
    if (machines == 0U)
        throw std::invalid_argument("schedule_production: machines must be > 0");

    std::vector<unsigned> remaining(n, 0U);
    std::vector<std::vector<std::uint32_t>> dependents(n);
    std::vector<double> start(n, 0.0), finish(n, 0.0);

    for (std::size_t i = 0; i < n; ++i) {
        if (tasks[i].id != i)
            throw std::invalid_argument("schedule_production: task IDs must be contiguous indices");
        if (!std::isfinite(tasks[i].duration) || tasks[i].duration < 0.0)
            throw std::invalid_argument("schedule_production: durations must be finite and >= 0");

        remaining[i] = static_cast<unsigned>(tasks[i].deps.size());
        for (const std::uint32_t dep : tasks[i].deps) {
            if (dep >= n)
                throw std::invalid_argument("schedule_production: dependency ID out of range");
            if (dep == i)
                throw std::invalid_argument("schedule_production: task cannot depend on itself");
            dependents[dep].push_back(static_cast<std::uint32_t>(i));
        }

        auto deps = tasks[i].deps;
        std::sort(deps.begin(), deps.end());
        if (std::adjacent_find(deps.begin(), deps.end()) != deps.end())
            throw std::invalid_argument("schedule_production: duplicate dependency");
    }

    // Min-ID priority makes ties deterministic across runs and standard libraries.
    std::priority_queue<std::uint32_t, std::vector<std::uint32_t>,
                        std::greater<std::uint32_t>> ready;
    for (std::size_t i = 0; i < n; ++i)
        if (remaining[i] == 0U) ready.push(static_cast<std::uint32_t>(i));

    std::vector<double> machine_free(machines, 0.0);
    std::size_t scheduled = 0U;

    while (!ready.empty()) {
        const std::uint32_t u = ready.top();
        ready.pop();

        double earliest = 0.0;
        for (const std::uint32_t dep : tasks[u].deps)
            earliest = std::max(earliest, finish[dep]);

        unsigned best_machine = 0U;
        for (unsigned k = 1U; k < machines; ++k) {
            if (machine_free[k] < machine_free[best_machine])
                best_machine = k;
        }

        const double s = std::max(earliest, machine_free[best_machine]);
        const double f = s + tasks[u].duration;
        if (!std::isfinite(f))
            throw std::overflow_error("schedule_production: finish time overflow");

        start[u] = s;
        finish[u] = f;
        machine_free[best_machine] = f;
        ++scheduled;

        for (const std::uint32_t v : dependents[u]) {
            if (--remaining[v] == 0U) ready.push(v);
        }
    }

    if (scheduled != n)
        throw std::invalid_argument("schedule_production: dependency graph contains a cycle");

    const double makespan = *std::max_element(finish.begin(), finish.end());
    return {start, finish, makespan};
}

} // namespace VectorD::SupplyChain
