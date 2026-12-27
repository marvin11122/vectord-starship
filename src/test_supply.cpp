#include "supply_chain_sched.cpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace VectorD::SupplyChain;

static void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

template <typename Fn>
static void require_invalid(Fn&& fn, const char* label) {
    try {
        fn();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error(std::string("expected invalid_argument: ") + label);
}

int main() {
    try {
        const std::vector<ProdTask> tasks = {
            {0, 10.0, {}},
            {1, 5.0, {0}},
            {2, 8.0, {0}},
            {3, 4.0, {1, 2}},
            {4, 6.0, {3}},
            {5, 3.0, {}}
        };

        const auto out = schedule_production(tasks, 2U);
        require(out.start_times.size() == tasks.size(), "start vector size");
        require(out.finish_times.size() == tasks.size(), "finish vector size");
        require(std::fabs(out.makespan - 28.0) < 1.0e-12, "fixture makespan must be 28");

        for (std::size_t i = 0; i < tasks.size(); ++i) {
            require(out.finish_times[i] >= out.start_times[i], "finish >= start");
            for (const auto dep : tasks[i].deps)
                require(out.start_times[i] >= out.finish_times[dep], "precedence constraint");
        }

        require(schedule_production({}, 0U).makespan == 0.0, "empty graph is valid");

        require_invalid([&] { (void)schedule_production(tasks, 0U); }, "zero machines");
        require_invalid([&] {
            (void)schedule_production({{0, 1.0, {1}}, {1, 1.0, {0}}}, 1U);
        }, "cycle");
        require_invalid([&] {
            (void)schedule_production({{0, 1.0, {7}}}, 1U);
        }, "dependency out of range");
        require_invalid([&] {
            (void)schedule_production({{0, -1.0, {}}}, 1U);
        }, "negative duration");
        require_invalid([&] {
            (void)schedule_production({{0, 1.0, {0}}}, 1U);
        }, "self dependency");
        require_invalid([&] {
            (void)schedule_production({{0, 1.0, {}}, {1, 1.0, {0, 0}}}, 1U);
        }, "duplicate dependency");
        require_invalid([&] {
            (void)schedule_production({{9, 1.0, {}}}, 1U);
        }, "non-contiguous ID");

        std::cout << "SUPPLY_SCHED PASS: makespan=28; precedence and 7 validation cases passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "SUPPLY_SCHED FAIL: " << e.what() << '\n';
        return 1;
    }
}
