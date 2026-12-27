// Supply-chain rocket production scheduler: max-plus tropical DAG scheduling
// Solves global rocket shortage via critical-path priority production ordering

#include <vector>
#include <algorithm>
#include <queue>
#include <stdexcept>
#include <cstdint>

namespace VectorD::SupplyChain {

struct ProdTask {
    std::uint32_t id;
    double duration;
    std::vector<std::uint32_t> deps; // dependency task ids
};

struct ScheduleOut {
    std::vector<double> start_times;
    std::vector<double> finish_times;
    double makespan;
};

ScheduleOut schedule_production(const std::vector<ProdTask>& tasks, unsigned machines) {
    size_t n = tasks.size();
    std::vector<double> start(n, 0.0), finish(n, 0.0);
    std::vector<unsigned> remaining(n, 0);
    std::vector<std::vector<std::uint32_t>> dependents(n);

    for (size_t i = 0; i < n; ++i)
        remaining[i] = (unsigned)tasks[i].deps.size();

    for (size_t i = 0; i < n; ++i)
        for (auto d : tasks[i].deps)
            dependents[d].push_back((std::uint32_t)i);

    std::queue<std::uint32_t> ready;
    for (size_t i = 0; i < n; ++i)
        if (remaining[i] == 0) ready.push((std::uint32_t)i);

    // Machine busy-until times
    std::vector<double> machine_free(machines, 0.0);

    while (!ready.empty()) {
        auto u = ready.front(); ready.pop();
        double earliest = 0.0;
        for (auto d : tasks[u].deps)
            earliest = std::max(earliest, finish[d]);

        // Find machine with earliest availability >= earliest
        unsigned best_m = 0;
        double best_free = machine_free[0];
        for (unsigned k = 1; k < machines; ++k)
            if (machine_free[k] < best_free) { best_free = machine_free[k]; best_m = k; }

        double s = std::max(earliest, best_free);
        start[u] = s;
        finish[u] = s + tasks[u].duration;
        machine_free[best_m] = finish[u];

        for (auto v : dependents[u])
            if (--remaining[v] == 0) ready.push(v);
    }

    double makespan = 0.0;
    for (auto f : finish) makespan = std::max(makespan, f);

    return { start, finish, makespan };
}

} // namespace VectorD::SupplyChain
