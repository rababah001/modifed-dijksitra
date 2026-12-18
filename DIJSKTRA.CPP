#include <iostream>
#include <vector>
#include <queue>
#include <limits>
#include <cmath>
#include <chrono>
#include "graph.hpp"
#include "bfs_clock.hpp"
#include "thread_splitter.hpp"
#include "exporter.hpp"

// --- 1. OS Peak Memory Helper (Top of DIJSKTRA.CPP, above baseline_dijkstra) ---
#ifdef _WIN32
  #ifndef NOMINMAX
    #define NOMINMAX
  #endif
  #include <windows.h>
  #include <psapi.h>
  #pragma comment(lib, "psapi.lib")
  double get_peak_memory_mb() {
      PROCESS_MEMORY_COUNTERS pmc;
      if (GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc))) {
          return static_cast<double>(pmc.PeakWorkingSetSize) / (1024.0 * 1024.0);
      }
      return 0.0;
  }
#else
  #include <sys/resource.h>
  double get_peak_memory_mb() {
      struct rusage usage;
      if (getrusage(RUSAGE_SELF, &usage) == 0) {
          return static_cast<double>(usage.ru_maxrss) / 1024.0;
      }
      return 0.0;
  }
#endif

const int INF = std::numeric_limits<int>::max();

std::vector<int> baseline_dijkstra(int start, const Graph& g) {
    std::vector<int> dist(g.num_nodes, INF);
    using HeapItem = std::pair<int, int>;
    std::priority_queue<HeapItem, std::vector<HeapItem>, std::greater<HeapItem>> pq;

    dist[start] = 0;
    pq.push({0, start});

    while (!pq.empty()) {
        int d = pq.top().first;
        int u = pq.top().second;
        pq.pop();

        if (d > dist[u]) continue;

        for (const auto& edge : g.adj[u]) {
            int v = edge.to;
            int weight = edge.weight;

            if (dist[u] + weight < dist[v]) {
                dist[v] = dist[u] + weight;
                pq.push({dist[v], v});
            }
        }
    }

    return dist;
}

int main() {
    auto t_total_start = std::chrono::steady_clock::now();
    // 1. Load CSV graph (change to "graph_10k.csv" and goal = 10000 for the 10k test)
    Graph g;
    try {
        g.load_csv("graph_10k.csv");
    } catch (const std::exception& e) {
        std::cerr << "[ERROR] " << e.what() << "\n";
        return 1;
    }

    int start = 500;
    int goal = 8500;

    // 2. Build BFS clock-sector compass map
    ClockMap cmap;
    cmap.build(start, goal, g);

    // 3. Measure single-threaded baseline Dijkstra
    auto t_base_start = std::chrono::high_resolution_clock::now();
    std::vector<int> distances = baseline_dijkstra(start, g);
    auto t_base_end = std::chrono::high_resolution_clock::now();
    double baseline_ms = std::chrono::duration<double, std::milli>(t_base_end - t_base_start).count();

    std::cout << "[M_DIK] Baseline Dijkstra finished. Optimal cost ("
              << start << " -> " << goal << "): " << distances[goal]
              << " (" << baseline_ms << " ms)\n\n";

    // 4. Configure and measure M_DIK parallel thread splitter
   unsigned int hw = std::thread::hardware_concurrency();
    int sqrt_limit = static_cast<int>(std::floor(std::sqrt(g.num_nodes))) + 1;
    int max_threads = std::min((hw > 0 ? static_cast<int>(hw) : 8), sqrt_limit);
    std::cout << "[M_DIK] Starting parallel search (max_threads = " << max_threads << ")...\n";
   
    active_workers.clear();
    active_workers.resize(max_threads);
    results.assign(max_threads, PathResult{});
    thread_count.store(1);

    WorkerState init_state;
    init_state.dist.assign(g.num_nodes, INF);
    init_state.parent.assign(g.num_nodes, -1);

    auto t_par_start = std::chrono::high_resolution_clock::now();

init_splitter_limits(g.num_nodes);   // <-- Must run FIRST so node_split_count is allocated
run_worker(0, start, goal, max_threads, g, cmap, std::move(init_state));

for (int i = 1; i < max_threads; ++i) {
    if (active_workers[i].joinable()) {
        active_workers[i].join();
    }
}
    auto t_par_end = std::chrono::high_resolution_clock::now();
    double parallel_ms = std::chrono::duration<double, std::milli>(t_par_end - t_par_start).count();

    std::cout << "[M_DIK] All parallel workers finished and joined. Ready to go.\n";
    export_results("paths_output.csv", g);

    // 5. Print Time & Memory Report (right before return 0;)
    int spawned = std::min(thread_count.load(), max_threads);
    size_t per_worker_bytes = static_cast<size_t>(g.num_nodes) * 2 * sizeof(int);
    double est_worker_mem_mb = (static_cast<double>(spawned) * per_worker_bytes) / (1024.0 * 1024.0);
    double peak_os_mem_mb = get_peak_memory_mb();

    auto t_total_end = std::chrono::steady_clock::now();
    double total_ms = std::chrono::duration<double, std::milli>(t_total_end - t_total_start).count();

    std::cout << "\n--- [M_DIK] Time & Memory Report ---\n"
              << "Baseline Time        : " << baseline_ms << " ms\n"
              << "M_DIK Parallel Time  : " << parallel_ms << " ms\n"
              << "Total Program Time   : " << total_ms << " ms\n"
              << "Workers Spawned      : " << spawned << " / " << max_threads << " max\n"
              << "Workers Cancelled    : " << cancelled_workers.load() << "\n"
              << "Worker State Needed  : " << est_worker_mem_mb << " MB ("
              << (per_worker_bytes / 1024.0) << " KB per worker)\n"
              << "Total Peak OS RAM    : " << peak_os_mem_mb << " MB\n"
              << "------------------------------------\n";

    return 0;
}