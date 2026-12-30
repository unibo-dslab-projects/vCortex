#include "vcortex/model/min_cut.hpp"

#include <algorithm>
#include <limits>
#include <queue>

namespace vcortex {

namespace {

// below this a pipe counts as full: rounding would leave drops that never run out
constexpr double kFull = 1e-9;

/// A one-way pipe of the flow network; pipe i ^ 1 is the way back along pipe i.
struct Pipe {
    std::size_t to = 0;
    double capacity_left = 0.0;
};

struct Network {
    std::vector<Pipe> pipes;
    std::vector<std::vector<std::size_t>> pipes_from;  // per node, indices into pipes

    void connect(std::size_t a, std::size_t b, double a_to_b, double b_to_a) {
        pipes_from[a].push_back(pipes.size());
        pipes.push_back({b, a_to_b});
        pipes_from[b].push_back(pipes.size());
        pipes.push_back({a, b_to_a});
    }
};

constexpr std::size_t kNotReached = std::numeric_limits<std::size_t>::max();

// the pipe that first reached each node, walking from start through pipes with room left
std::vector<std::size_t> reach(const Network& network, std::size_t start) {
    std::vector<std::size_t> pipe_into(network.pipes_from.size(), kNotReached);
    std::vector<bool> reached(network.pipes_from.size(), false);
    reached[start] = true;
    std::queue<std::size_t> to_visit;
    to_visit.push(start);
    while (!to_visit.empty()) {
        const std::size_t node = to_visit.front();
        to_visit.pop();
        for (const std::size_t i : network.pipes_from[node]) {
            const Pipe& pipe = network.pipes[i];
            if (reached[pipe.to] || pipe.capacity_left <= kFull) continue;
            reached[pipe.to] = true;
            pipe_into[pipe.to] = i;
            to_visit.push(pipe.to);
        }
    }
    return pipe_into;
}

}  // namespace

// max flow, min cut (Edmonds-Karp): water runs from a source tied to the inside to a sink tied
// to the outside; the pipes it fills are the cheapest cut between the two
std::vector<bool> find_inside(const std::vector<double>& inside_cost,
                              const std::vector<double>& outside_cost,
                              const std::vector<ItemPair>& pairs) {
    const std::size_t item_count = inside_cost.size();
    const std::size_t source = item_count, sink = item_count + 1;
    Network network;
    network.pipes_from.resize(item_count + 2);
    for (std::size_t i = 0; i < item_count; ++i) {
        network.connect(source, i, outside_cost[i], 0.0);
        network.connect(i, sink, inside_cost[i], 0.0);
    }
    for (const ItemPair& pair : pairs) {
        network.connect(pair.first, pair.second, pair.split_cost, pair.split_cost);
    }

    std::vector<std::size_t> pipe_into = reach(network, source);
    while (pipe_into[sink] != kNotReached) {
        double flow = std::numeric_limits<double>::infinity();
        for (std::size_t node = sink; node != source;
             node = network.pipes[pipe_into[node] ^ 1].to) {
            flow = std::min(flow, network.pipes[pipe_into[node]].capacity_left);
        }
        for (std::size_t node = sink; node != source;
             node = network.pipes[pipe_into[node] ^ 1].to) {
            network.pipes[pipe_into[node]].capacity_left -= flow;
            network.pipes[pipe_into[node] ^ 1].capacity_left += flow;
        }
        pipe_into = reach(network, source);
    }

    std::vector<bool> is_inside(item_count);
    for (std::size_t i = 0; i < item_count; ++i) is_inside[i] = pipe_into[i] != kNotReached;
    return is_inside;
}

}  // namespace vcortex
