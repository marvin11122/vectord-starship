#include "supply_chain_sched.cpp"
#include <iostream>

int main() {
    using namespace VectorD::SupplyChain;
    std::vector<ProdTask> tasks = {
        {0, 10.0, {}},        // engine block machining
        {1, 5.0, {0}},        // engine assembly depends on block
        {2, 8.0, {0}},        // tank fabrication depends on block
        {3, 4.0, {1, 2}},     // integration depends on 1,2
        {4, 6.0, {3}},        // static fire depends on integration
        {5, 3.0, {}}          // independent avionics
    };
    auto out = schedule_production(tasks, 2);
    std::cout << "makespan: " << out.makespan << "\n";
    for (size_t i = 0; i < tasks.size(); ++i)
        std::cout << "task " << i << " start=" << out.start_times[i] << " finish=" << out.finish_times[i] << "\n";
    return 0;
}