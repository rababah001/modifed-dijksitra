#pragma once
#include <iostream>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <algorithm>
#include <queue>
#include <cctype>

struct Node {
    int id = 0;
    double x = 0.0;
    double y = 0.0;
};

struct Edge {
    int to;
    int weight;
};

struct Graph {
    int num_nodes = 0;
    std::vector<Node> nodes;
    std::vector<std::vector<Edge>> adj;
    bool has_coordinates = false;

    // Synthesize 2D coordinates via 2-Landmark BFS when input is an edge-only list
    void synthesize_coordinates() {
        if (num_nodes == 0) return;

        auto bfs_dists = [&](int src) {
            std::vector<int> d(num_nodes, -1);
            std::queue<int> q;
            d[src] = 0;
            q.push(src);
            int farthest = src;
            while (!q.empty()) {
                int u = q.front();
                q.pop();
                farthest = u;
                for (const auto& e : adj[u]) {
                    if (d[e.to] == -1) {
                        d[e.to] = d[u] + 1;
                        q.push(e.to);
                    }
                }
            }
            return std::make_pair(d, farthest);
        };

        // Pick first active node as seed, find diameter endpoints A and B
        int seed = 0;
        for (int i = 0; i < num_nodes; ++i) {
            if (!adj[i].empty()) { seed = i; break; }
        }
        int landmark_a = bfs_dists(seed).second;
        auto [dist_a, landmark_b] = bfs_dists(landmark_a);
        auto [dist_b, _] = bfs_dists(landmark_b);

        for (int i = 0; i < num_nodes; ++i) {
            nodes[i].id = i;
            nodes[i].x = (dist_a[i] == -1) ? 0.0 : static_cast<double>(dist_a[i]) * 50.0;
            nodes[i].y = (dist_b[i] == -1) ? 0.0 : static_cast<double>(dist_b[i]) * 50.0;
        }
    }

    void load_csv(const std::string& filename, bool undirected = true) {
        std::ifstream file(filename);
        if (!file.is_open()) {
            throw std::runtime_error("Could not open file: " + filename);
        }

        std::string line;
        while (std::getline(file, line)) {
            if (line.empty() || line[0] == '#') continue;

            // Replace commas with spaces so both "E,1,30,68" and "1 30 68" parse identically
            for (char& c : line) {
                if (c == ',') c = ' ';
            }

            std::stringstream ss(line);
            std::string first_tok;
            if (!(ss >> first_tok)) continue;

            if (first_tok == "N") {
                int id;
                double x, y;
                if (ss >> id >> x >> y) {
                    if (id >= num_nodes) {
                        num_nodes = id + 1;
                        nodes.resize(num_nodes);
                        adj.resize(num_nodes);
                    }
                    nodes[id] = {id, x, y};
                    has_coordinates = true;
                }
            } else {
                int u, v, w;
                if (first_tok == "E") {
                    if (!(ss >> u >> v >> w)) continue;
                } else {
                    // Raw edge line: "1 30 68"
                    u = std::stoi(first_tok);
                    if (!(ss >> v >> w)) continue;
                }

                int max_id = std::max(u, v);
                if (max_id >= num_nodes) {
                    num_nodes = max_id + 1;
                    nodes.resize(num_nodes);
                    adj.resize(num_nodes);
                }

                adj[u].push_back({v, w});
                if (undirected) {
                    adj[v].push_back({u, w});
                }
            }
        }

        if (!has_coordinates) {
            synthesize_coordinates();
            std::cout << "[M_DIK] Synthesized 2D landmark coordinates for edge-only graph.\n";
        }

        std::cout << "[M_DIK] Data is ready to go (" << num_nodes << " nodes loaded from " << filename << ").\n";
    }
};