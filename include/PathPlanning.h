#ifndef PATH_PLANNING_H
#define PATH_PLANNING_H

#include <iostream>
#include <vector>
#include <queue>
#include <unordered_map>
#include <set>
#include <algorithm>
#include <cmath>

using namespace std;

struct AGVReq {
    std::tuple<int, int, int> start; // 起点
    std::tuple<int, int, int> goal;   // 终点
    int robot_id;                // 机器人 ID
};
// 自定义哈希函数
struct pair_hash {
    template <class T1, class T2>
    std::size_t operator()(const std::pair<T1, T2>& pair) const {
        auto hash1 = std::hash<T1>{}(pair.first);
        auto hash2 = std::hash<T2>{}(pair.second);
        return hash1 ^ hash2;  // 使用XOR作为简单的组合
    }
};
struct tuple_hash {
    template <class T1, class T2, class T3>
    std::size_t operator()(const std::tuple<T1, T2, T3>& tuple) const {
        auto hash1 = std::hash<T1>{}(std::get<0>(tuple));
        auto hash2 = std::hash<T2>{}(std::get<1>(tuple));
        auto hash3 = std::hash<T3>{}(std::get<2>(tuple));
        return hash1 ^ hash2 ^ hash3;  // 使用XOR作为简单的组合
    }
};
class Grid {
public:
    int width, height;
    int robot_id;
    set<pair<int, int>> obstacles;
    set<pair<int, int>> path_obstacles_2d;
    set<pair<int, int>> agv_goals; //agv终点
    set<pair<int, int>> full_d_point;//这种格子里的所有状态都有效，agv在格子里可以一直旋转(调头点)
    set<pair<int, int>> crossroad; //这种格子里的所有状态都有效，但是agv在该点只能最多连续旋转90度(十字路口)
//    unordered_map<pair<int, int>, set<int>, pair_hash> crossroad;
    unordered_map<pair<int, int>, set<int>, pair_hash> few_d_point; //这种格子里只有部分状态有效(一般点)， 理论上这三种点都是通过初始化地图时生成

    set<pair<int, int>> watch_dogs; //这种格子用于封锁死胡同,俗称看门🐶
    unordered_map<pair<int, int>, int, pair_hash> dogs_and_owners; //被领养的🐶和对应的主人(robot)
    set<tuple<int, int, int>> path_obstacles_3d; //agv规划的路径点作为障碍物
    set<int> directions; //总共的agv在一个格子中的方向

    Grid(int width, int height,  const vector<pair<int, int>>& obstacles,  const vector<pair<int, int>>& full_d_point,
         const vector<pair<int, int>>& crossroad,  const vector<pair<int, int>>& watch_dogs);
//    Grid(int width, int height, vector<pair<int, int>> obstacles, vector<pair<int, int>> full_d_point,
//         unordered_map<pair<int, int>, set<int>, pair_hash> crossroad, vector<pair<int, int>> watch_dogs);

    bool inBounds(const pair<int, int>& pos) const;
    bool inBounds(tuple<int, int, int> pos);

    bool passable(pair<int, int> pos);
    bool passable(tuple<int, int, int> pos);


    vector<pair<int, int>> neighbors(pair<int, int> pos);
    vector<tuple<int, int, int>> neighbors(tuple<int, int, int> pos);

};

int heuristic(pair<int, int> a, pair<int, int> b);
double heuristic(tuple<int, int, int> a, tuple<int, int, int> b);
double cost_a_b(tuple<int, int, int> a, tuple<int, int, int> b);

vector<pair<int, int>> a_star_search(Grid& grid, pair<int, int> start, pair<int, int> goal);
vector<tuple<int, int, int>> a_star_search(Grid& grid, tuple<int, int, int> start, tuple<int, int, int> goal);

vector<vector<pair<int, int>>> plan_paths(Grid& grid, vector<pair<int, int>> starts, vector<pair<int, int>> goals);
vector<vector<tuple<int, int, int>>> plan_paths(Grid& grid, vector<tuple<int, int, int>> starts, vector<tuple<int, int, int>> goals);
vector<vector<tuple<int, int, int>>> plan_paths(Grid& grid, const std::vector<AGVReq>& agv_reqs);

bool check_path_validity(Grid& grid, vector<tuple<int, int, int>> path);

#endif // PATH_PLANNING_H
