#pragma once
#include <vector>
#include <queue>
#include <cmath>
#include <algorithm>
#include <cstdio>
#include <string>
#include "graph.hpp"

struct ClockMap {
    std::vector<int> target_clock;              // Clock sector (1..12) from u -> goal
    std::vector<std::vector<int>> edge_clock;   // Clock sector (1..12) for each outgoing edge of u

    // Convert (dx, dy) in SVG/screen coords (y down, x right) to clock sector 1..12
    static int vec_to_clock(double dx, double dy) {
        constexpr double PI = 3.14159265358979323846;
        // atan2(dy, dx): 0 deg = 3 o'clock (right), 90 deg = 6 o'clock (down)
        double deg = std::atan2(dy, dx) * (180.0 / PI);
        if (deg < 0.0) deg += 360.0;

        // Shift so 0 deg (right) maps to 3 o'clock, rounding to nearest 30-deg sector
        int sector = static_cast<int>(std::round(deg / 30.0)) + 3;
        sector = ((sector - 1) % 12 + 12) % 12 + 1; // Wrap cleanly into 1..12
        return sector;
    }

    // Circular distance in clock hours (0..6), where 1 hour = 30 degrees
    static int clock_diff(int c1, int c2) {
        int d = std::abs(c1 - c2);
        return std::min(d, 12 - d);
    }

    // Upfront BFS pass to flag every reachable node and outgoing edge with clock sectors
    void build(int start, int goal, const Graph& g) {
        target_clock.assign(g.num_nodes, 0);
        edge_clock.assign(g.num_nodes, {});

        std::vector<bool> visited(g.num_nodes, false);
        std::queue<int> q;

        visited[start] = true;
        q.push(start);

        while (!q.empty()) {
            int u = q.front();
            q.pop();

            // 1. Flag node u with the clock direction toward the goal
            target_clock[u] = vec_to_clock(g.nodes[goal].x - g.nodes[u].x,
                                           g.nodes[goal].y - g.nodes[u].y);

            // 2. Flag each outgoing edge of u with its clock direction
            edge_clock[u].resize(g.adj[u].size());
            for (size_t i = 0; i < g.adj[u].size(); ++i) {
                int v = g.adj[u][i].to;
                edge_clock[u][i] = vec_to_clock(g.nodes[v].x - g.nodes[u].x,
                                                g.nodes[v].y - g.nodes[u].y);

                if (!visited[v]) {
                    visited[v] = true;
                    q.push(v);
                }
            }
        }

        std::puts("[M_DIK] BFS clock-sector map is ready to go.");
    }
};