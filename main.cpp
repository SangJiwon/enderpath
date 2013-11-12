// EnderPath, Grid Navigation (Base Finder!)
// Made by _Sang/Sangie/Sangoat/BrokeSang/SangularHD

#include <iostream>
#include <vector>
#include <queue>
#include <string>

struct Pt { int r, c; };

static bool in_bounds(int r, int c, int R, int C) {
    return r >= 0 && r < R && c >= 0 && c < C;
}

static bool dfs_exists(const std::vector<std::string>& g, Pt s, Pt t) {
    const int R = (int)g.size();
    const int C = (int)g[0].size();
    std::vector<std::vector<int>> vis(R, std::vector<int>(C, 0));

    const int dr[4] = {-1, 0, 1, 0};
    const int dc[4] = {0, 1, 0, -1};

    std::vector<Pt> st;
    st.push_back(s);
    vis[s.r][s.c] = 1;

    while (!st.empty()) {
        Pt cur = st.back();
        st.pop_back();

        if (cur.r == t.r && cur.c == t.c) return true;

        for (int k = 0; k < 4; k++) {
            int nr = cur.r + dr[k], nc = cur.c + dc[k];
            if (!in_bounds(nr, nc, R, C)) continue;
            if (vis[nr][nc]) continue;
            if (g[nr][nc] == '#') continue;
            vis[nr][nc] = 1;
            st.push_back({nr, nc});
        }
    }
    return false;
}

static std::vector<Pt> bfs_shortest_path(const std::vector<std::string>& g, Pt s, Pt t) {
    const int R = (int)g.size();
    const int C = (int)g[0].size();

    std::vector<std::vector<int>> vis(R, std::vector<int>(C, 0));
    std::vector<std::vector<Pt>> parent(R, std::vector<Pt>(C, {-1, -1}));

    const int dr[4] = {-1, 0, 1, 0};
    const int dc[4] = {0, 1, 0, -1};

    std::queue<Pt> q;
    q.push(s);
    vis[s.r][s.c] = 1;

    while (!q.empty()) {
        Pt cur = q.front(); q.pop();
        if (cur.r == t.r && cur.c == t.c) break;

        for (int k = 0; k < 4; k++) {
            int nr = cur.r + dr[k], nc = cur.c + dc[k];
            if (!in_bounds(nr, nc, R, C)) continue;
            if (vis[nr][nc]) continue;
            if (g[nr][nc] == '#') continue;

            vis[nr][nc] = 1;
            parent[nr][nc] = cur;
            q.push({nr, nc});
        }
    }

    if (!vis[t.r][t.c]) return {}; // no path

    std::vector<Pt> path;
    for (Pt cur = t; !(cur.r == -1 && cur.c == -1); cur = parent[cur.r][cur.c]) {
        path.push_back(cur);
        if (cur.r == s.r && cur.c == s.c) break;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

static void print_with_path(std::vector<std::string> g, const std::vector<Pt>& path) {
    for (size_t i = 0; i < path.size(); i++) {
        Pt p = path[i];
        if (g[p.r][p.c] == '.') g[p.r][p.c] = '*';
    }
    for (auto& row : g) std::cout << row << "\n";
}

int main() {
    std::cout << "EnderPath (2013)\n";
    std::cout << "Enter R C:\n";

    int R, C;
    std::cin >> R >> C;

    std::cout << "Enter grid (" << R << " lines, '.' open, '#' wall):\n";
    std::vector<std::string> g(R);
    for (int i = 0; i < R; i++) std::cin >> g[i];

    std::cout << "Enter start (r c) and goal (r c):\n";
    Pt s, t;
    std::cin >> s.r >> s.c >> t.r >> t.c;

    if (!in_bounds(s.r, s.c, R, C) || !in_bounds(t.r, t.c, R, C)) {
        std::cout << "Invalid coordinates.\n";
        return 0;
    }
    if (g[s.r][s.c] == '#' || g[t.r][t.c] == '#') {
        std::cout << "Start/goal is a wall.\n";
        return 0;
    }

    bool exists = dfs_exists(g, s, t);
    std::cout << "DFS path exists: " << (exists ? "YES" : "NO") << "\n";

    auto path = bfs_shortest_path(g, s, t);
    if (path.empty()) {
        std::cout << "BFS shortest path: none\n";
        return 0;
    }

    std::cout << "BFS shortest path length: " << (int)path.size() - 1 << "\n";
    print_with_path(g, path);
    return 0;
}
