#pragma once
#include <iostream>
#include <vector>
#include <queue>
#include <thread>
#include <atomic>
#include <mutex>
#include <unordered_set>
#include <unordered_map>
#include <cmath>
#include <chrono>
#include <algorithm>
#include <limits>
#include "graph.hpp"
#include "bfs_clock.hpp"
#include "exporter.hpp"

struct WorkerState {
    std::vector<int> dist;
    std::vector<int> parent;
    std::vector<std::pair<int, int>> banned_edges;
};

// Shared thread-pool & rate-limit state
inline std::vector<std::thread> active_workers;
inline std::atomic<int> thread_count{1};

// Rule 1: At most 8 workers spawned per 1 ms window
inline std::atomic<long long> window_start_ns{0};
inline std::atomic<int> spawns_in_window{0};

// Rule 2: Track how many times each node has split
inline std::vector<std::atomic<int>> node_split_count;

// NEW: Route collision tracker (only active once workers start forking)
inline std::atomic<bool> route_tracking_active{false};
inline std::atomic<int> cancelled_workers{0};
inline std::mutex route_mutex;
// Stores packed directed edge (u -> v) -> worker_id that claimed it first
inline std::vector<std::unordered_map<int, int>> route_table;

inline void init_splitter_limits(int num_nodes) {
    window_start_ns.store(0);
    spawns_in_window.store(0);
    route_tracking_active.store(false);
    cancelled_workers.store(0);

    route_table.clear();
    route_table.resize(num_nodes);

    node_split_count = std::vector<std::atomic<int>>(num_nodes);
    for (int i = 0; i < num_nodes; ++i) {
        node_split_count[i].store(0);
    }
}

// Returns false if another worker already crossed the exact same 2 points (u -> v)
inline bool claim_route_segment(int u, int v, int worker_id) {
    if (!route_tracking_active.load(std::memory_order_relaxed)) {
        return true; // Inactive until first fork happens
    }

    std::lock_guard<std::mutex> lock(route_mutex);
    auto& edges_from_u = route_table[u];
    auto it = edges_from_u.find(v);
    if (it == edges_from_u.end()) {
        edges_from_u[v] = worker_id;
        return true; // First worker to cross (u -> v), safe to continue
    }
    if (it->second == worker_id) {
        return true; // Same worker re-checking its own segment
    }
    return false; // Collision: another worker already crossed (u -> v)
}

inline bool try_acquire_1ms_budget(int max_per_ms = 8) {
    using namespace std::chrono;
    long long now_ns = duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
    long long w_start = window_start_ns.load(std::memory_order_relaxed);

    if (now_ns - w_start >= 1'000'000LL) {
        if (window_start_ns.compare_exchange_strong(w_start, now_ns)) {
            spawns_in_window.store(1, std::memory_order_relaxed);
            return true;
        }
    }

    int current = spawns_in_window.fetch_add(1, std::memory_order_relaxed);
    return (current < max_per_ms);
}

inline double heading_change_deg(const Graph& g, int prev, int u, int v) {
    if (prev < 0 || prev >= g.num_nodes || u < 0 || v < 0) return 0.0;
    double dx1 = g.nodes[u].x - g.nodes[prev].x;
    double dy1 = g.nodes[u].y - g.nodes[prev].y;
    double dx2 = g.nodes[v].x - g.nodes[u].x;
    double dy2 = g.nodes[v].y - g.nodes[u].y;

    constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;
    double a1 = std::atan2(dy1, dx1) * RAD2DEG;
    double a2 = std::atan2(dy2, dx2) * RAD2DEG;
    double diff = std::fabs(a2 - a1);
    if (diff > 180.0) diff = 360.0 - diff;
    return diff;
}

inline int clock_sway(int c1, int c2) {
    int d = std::abs(c1 - c2);
    return std::min(d, 12 - d);
}

inline void run_worker(int slot_id, int start_node, int goal, int max_threads,
                       const Graph& g, const ClockMap& cmap, WorkerState state) {
    using HeapItem = std::pair<int, int>;
    std::priority_queue<HeapItem, std::vector<HeapItem>, std::greater<HeapItem>> pq;

    if (slot_id == 0) {
        state.dist[start_node] = 0;
        pq.push({0, start_node});
    } else {
        for (int i = 0; i < g.num_nodes; ++i) {
            if (state.dist[i] < std::numeric_limits<int>::max()) {
                pq.push({state.dist[i], i});
            }
        }
    }

    while (!pq.empty()) {
        auto [d, u] = pq.top();
        pq.pop();

        // Gate 1: Pop-time guard
        if (d > state.dist[u]) continue;
        if (u == goal) {
            std::cout << "[M_DIK] Worker " << slot_id << " reached goal! Total cost: " << d << "\n";
            record_worker_path(slot_id, start_node, goal, d, state.parent);
            return;
        }

        // Gate 2: Find the primary compass-aligned outgoing edge from u
        int target_c = cmap.target_clock[u];
        int v_aligned = -1;
        int best_sway = 99;
        for (size_t i = 0; i < g.adj[u].size(); ++i) {
            int sw = clock_sway(cmap.edge_clock[u][i], target_c);
            if (sw < best_sway) {
                best_sway = sw;
                v_aligned = g.adj[u][i].to;
            }
        }

        for (size_t i = 0; i < g.adj[u].size(); ++i) {
            int v = g.adj[u][i].to;
            int w = g.adj[u][i].weight;

            // Gate 3: Skip banned edges
            bool is_banned = false;
            for (const auto& be : state.banned_edges) {
                if (be.first == u && be.second == v) {
                    is_banned = true;
                    break;
                }
            }
            if (is_banned) continue;

            // Gate 4: Relax & check collision + sway split
            if (state.dist[u] + w < state.dist[v]) {
                // Check if another worker already crossed these exact 2 points (u -> v)
                if (!claim_route_segment(u, v, slot_id)) {
                    cancelled_workers.fetch_add(1, std::memory_order_relaxed);
                    std::cout << "[M_DIK] Worker " << slot_id
                              << " cancelled (crossed same segment n" << u << " -> n" << v << ").\n";
                    return;
                }

                state.dist[v] = state.dist[u] + w;
                state.parent[v] = u;
                pq.push({state.dist[v], v});

                int sw = clock_sway(cmap.edge_clock[u][i], target_c);
                if (sw > 1 && v != v_aligned && thread_count.load(std::memory_order_relaxed) < max_threads) {
                    int already = node_split_count[u].load(std::memory_order_relaxed);
                    double turn_deg = heading_change_deg(g, state.parent[u], u, v);
                    bool allowed_by_node = (already < 2) || (turn_deg >= 15.0);

                    if (allowed_by_node && try_acquire_1ms_budget(8)) {
                        int child_slot = thread_count.fetch_add(1);
                        if (child_slot < max_threads) {
                            node_split_count[u].fetch_add(1, std::memory_order_relaxed);

                            // Activate the route-tracking array on the first fork
                            route_tracking_active.store(true, std::memory_order_relaxed);

                            WorkerState child_state = state;
                            child_state.banned_edges.push_back({u, v_aligned});

                            std::cout << "[M_DIK] Worker " << slot_id << " forked Worker " << child_slot
                                      << " at node " << u << " (sway: " << sw << " hrs, turn: "
                                      << static_cast<int>(turn_deg) << " deg)\n";

                            active_workers[child_slot] = std::thread(
                                run_worker, child_slot, start_node, goal, max_threads,
                                std::cref(g), std::cref(cmap), std::move(child_state)
                            );
                        }
                    }
                }
            }
        }
    }

    std::cout << "[M_DIK] Worker " << slot_id << " finished (dead-end / queue empty).\n";
}