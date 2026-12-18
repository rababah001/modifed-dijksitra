#pragma once
#include <iostream>
#include <vector>
#include <string>
#include <fstream>
#include <algorithm>
#include "graph.hpp"

struct PathResult {
    bool found = false;
    int slot_id = -1;
    int total_cost = 0;
    std::vector<int> nodes;
};

inline std::vector<PathResult> results;

inline void record_worker_path(int slot_id, int start_node, int goal, int cost, const std::vector<int>& parent) {
    if (slot_id < 0 || slot_id >= static_cast<int>(results.size())) return;

    PathResult res;
    res.found = true;
    res.slot_id = slot_id;
    res.total_cost = cost;

    for (int curr = goal; curr != -1; curr = parent[curr]) {
        res.nodes.push_back(curr);
        if (curr == start_node) break;
    }
    std::reverse(res.nodes.begin(), res.nodes.end());

    results[slot_id] = std::move(res);
}

inline void export_results(const std::string& csv_filename, const Graph& g) {
    // 1. Find the single winning worker with the lowest total_cost
    const PathResult* winner = nullptr;
    for (const auto& r : results) {
        if (r.found && !r.nodes.empty()) {
            if (winner == nullptr || r.total_cost < winner->total_cost) {
                winner = &r;
            }
        }
    }

    if (winner == nullptr) {
        std::cout << "\n[M_DIK] No worker reached the goal.\n";
        return;
    }

    // 2. Build the "n1 -> n2 -> n53" path string
    std::string chain;
    for (size_t i = 0; i < winner->nodes.size(); ++i) {
        chain += "n" + std::to_string(winner->nodes[i]);
        if (i + 1 < winner->nodes.size()) chain += " -> ";
    }
    int hops = static_cast<int>(winner->nodes.size()) - 1;

    // 3. Declare the winner in the console
    std::cout << "\n========================================\n"
              << "[M_DIK] WINNER: Worker " << winner->slot_id << "\n"
              << "Lowest Cost : " << winner->total_cost << " km\n"
              << "Hops        : " << hops << "\n"
              << "Winning Lane: " << chain << "\n"
              << "========================================\n";

    // 4. Write ONLY the winning lane to the CSV
    std::ofstream out(csv_filename);
    if (!out.is_open()) {
        std::cerr << "[ERROR] Could not open " << csv_filename << " for writing.\n";
        return;
    }

    out << "winner_worker,lowest_km,hops,winning_lane\n";
    out << "Worker " << winner->slot_id << ","
        << winner->total_cost << ","
        << hops << ","
        << chain << "\n";

    std::cout << "[M_DIK] Winning lane exported to " << csv_filename << ".\n";
}