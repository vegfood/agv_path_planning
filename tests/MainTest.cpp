#include "PathPlanning.h"

int main() {
    int width = 10, height = 10;
    vector<pair<int, int>> obstacles = {{1, 1}, {2, 2}, {3, 3}};
    Grid grid(width, height, obstacles);

    vector<pair<int, int>> starts = {{0, 0}, {0, 1}};
    vector<pair<int, int>> goals = {{9, 9}, {9, 8}};

    auto paths = plan_paths(grid, starts, goals);
    for (size_t i = 0; i < paths.size(); ++i) {
        cout << "Path for agent " << i << ": ";
        for (auto& pos : paths[i]) {
            cout << "(" << pos.first << ", " << pos.second << ") ";
        }
        cout << endl;
    }

    return 0;
}
