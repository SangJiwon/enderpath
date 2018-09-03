/*
  EnderPath — Grid Navigation Engine (2018 revival)

  I revisited this because BFS is only "optimal" on unweighted grids.
  A* gives speed and optimality (with an admissible heuristic) and scales
  to larger maps without pretending that every terrain tile costs the same.

  Features added in 2018:
  - A* with configurable diagonal movement
  - Weighted terrain: digits '1'..'9' represent extra movement cost
  - Constants: '.' cost 1, '#' wall
  - ans-like output isn't needed here; correctness and traceability are.

  Input format:
    R C
    <R lines grid>
    sr sc gr gc
    diag (0/1)

  Grid legend:
    '.' open cell (cost 1)
    '#' wall
    '1'..'9' open cell with additional cost (1 + digit)

  — Jiwon Sang
*/

#include <iostream>
#include <vector>
#include <queue>
#include <string>
#include <cmath>
#include <limits>
#include <algorithm>

struct Pt { int r, c; };

static bool in_bounds(int r, int c, int R, int C) {
    return r >= 0 && r < R && c >= 0 && c < C;
}

static int tile_cost(char ch) {
    if (ch == '.') return 1;
    if (ch >= '1' && ch <= '9') return 1 + (ch - '0');
    return 1;
}

static double heuristic(Pt a, Pt b, bool diag) {
    int dr = std::abs(a.r - b.r);
    int dc = std::abs(a.c - b.c);
    if (!diag) return (double)(dr + dc);                 // Manhattan
    return (double)std::max(dr, dc);                     // Chebyshev (diag-friendly)
}

struct Node {
    double f;
    double g;
    Pt p;
};

struct Cmp {
    bool operator()(const Node& A, const Node& B) const { return A.f > B.f; }
};

static std::vector<Pt> astar(const std::vector<std::string>& g, Pt s, Pt t, bool diag, double& out_cost) {
    const int R = (int)g.size();
    const int C = (int)g[0].size();

    const int dr4[4] = {-1, 0, 1, 0};
    const int dc4[4] = {0, 1, 0, -1};

    const int dr8[8] = {-1,-1,-1, 0, 0, 1, 1, 1};
    const int dc8[8] = {-1, 0, 1,-1, 1,-1, 0, 1};

    std::vector<std::vector<double>> dist(R, std::vector<double>(C, std::numeric_limits<double>::infinity()));
    std::vector<std::vector<Pt>> parent(R, std::vector<Pt>(C, {-1, -1}));
    std::vector<std::vector<int>> closed(R, std::vector<int>(C, 0));

    std::priority_queue<Node, std::vector<Node>, Cmp> pq;

    dist[s.r][s.c] = 0.0;
    pq.push({heuristic(s, t, diag), 0.0, s});

    while (!pq.empty()) {
        Node cur = pq.top(); pq.pop();
        Pt p = cur.p;

        if (closed[p.r][p.c]) continue;
        closed[p.r][p.c] = 1;

        if (p.r == t.r && p.c == t.c) break;

        int kmax = diag ? 8 : 4;
        for (int k = 0; k < kmax; k++) {
            int nr = p.r + (diag ? dr8[k] : dr4[k]);
            int nc = p.c + (diag ? dc8[k] : dc4[k]);
            if (!in_bounds(nr, nc, R, C)) continue;
            if (g[nr][nc] == '#') continue;

            // Diagonal movement has slightly higher base cost (sqrt(2)) if enabled
            double stepBase = 1.0;
            if (diag && (dr8[k] != 0 && dc8[k] != 0)) stepBase = 1.41421356237;

            double step = stepBase * tile_cost(g[nr][nc]);
            double ng = dist[p.r][p.c] + step;

            if (ng < dist[nr][nc]) {
                dist[nr][nc] = ng;
                parent[nr][nc] = p;
                double nf = ng + heuristic({nr, nc}, t, diag);
                pq.push({nf, ng, {nr, nc}});
            }
        }
    }

    if (!std::isfinite(dist[t.r][t.c])) return {};
    out_cost = dist[t.r][t.c];

    std::vector<Pt> path;
    for (Pt cur = t; !(cur.r == -1 && cur.c == -1); cur = parent[cur.r][cur.c]) {
        path.push_back(cur);
        if (cur.r == s.r && cur.c == s.c) break;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

static void print_with_path(std::vector<std::string> g, const std::vector<Pt>& path, Pt s, Pt t) {
    for (auto p : path) {
        if ((p.r == s.r && p.c == s.c) || (p.r == t.r && p.c == t.c)) continue;
        if (g[p.r][p.c] != '#') g[p.r][p.c] = '*';
    }
    g[s.r][s.c] = 'S';
    g[t.r][t.c] = 'G';
    for (auto& row : g) std::cout << row << "\n";
}

int main() {
    std::cout << "EnderPath (2018 revival)\n";
    int R, C;
    std::cin >> R >> C;

    std::vector<std::string> g(R);
    for (int i = 0; i < R; i++) std::cin >> g[i];

    Pt s, t;
    std::cin >> s.r >> s.c >> t.r >> t.c;

    int diagInt = 0;
    std::cin >> diagInt;
    bool diag = (diagInt != 0);

    if (!in_bounds(s.r, s.c, R, C) || !in_bounds(t.r, t.c, R, C)) {
        std::cout << "Invalid coordinates.\n";
        return 0;
    }
    if (g[s.r][s.c] == '#' || g[t.r][t.c] == '#') {
        std::cout << "Start/goal is a wall.\n";
        return 0;
    }

    double cost = 0.0;
    auto path = astar(g, s, t, diag, cost);
    if (path.empty()) {
        std::cout << "No path.\n";
        return 0;
    }

    std::cout << "Path length (steps): " << (int)path.size() - 1 << "\n";
    std::cout << "Path cost: " << cost << "\n";
    std::cout << "Diagonal: " << (diag ? "ON" : "OFF") << "\n\n";
    print_with_path(g, path, s, t);
    return 0;
}
