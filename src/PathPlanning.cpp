#include "PathPlanning.h"

// Grid类实现
Grid::Grid(int width, int height,  const vector<pair<int, int>>& obstacles,  const vector<pair<int, int>>& full_d_point,
           const vector<pair<int, int>>& crossroad, const vector<pair<int, int>>& watch_dogs)
        : width(width), height(height), robot_id(0), directions({0, 1, 2, 3, 4, 5, 6, 7}) {
    for (auto& obs : obstacles) {
        this->obstacles.insert(obs);
    }
    for (auto& point : full_d_point) {
        this->full_d_point.insert(point);
    }
    for (auto& cross : crossroad) {
        this->crossroad.insert(cross);
    }
    for (auto& dog : watch_dogs) {
        this->watch_dogs.insert(dog);
    }
}

//Grid::Grid(int width, int height, vector<pair<int, int>> obstacles, vector<pair<int, int>> full_d_point,
//           unordered_map<pair<int, int>, set<int>, pair_hash> crossroad, vector<pair<int, int>> watch_dogs)
//        : width(width), height(height), directions({0, 1, 2, 3, 4, 5, 6, 7}), crossroad(std::move(crossroad)){
//    for (auto& obs : obstacles) {
//        this->obstacles.insert(obs);
//    }
//    for (auto& point : full_d_point) {
//        this->full_d_point.insert(point);
//    }
//    for (auto& dog : watch_dogs) {
//        this->watch_dogs.insert(dog);
//    }
//}
bool Grid::inBounds(const pair<int, int>& pos) const {
    int x = pos.first;
    int y = pos.second;
    return 0 <= x && x <= width && 0 <= y && y <= height;
}

bool Grid::inBounds(tuple<int, int, int> pos) {
    int x = get<0>(pos);
    int y =  get<1>(pos);
    int d = get<2>(pos);
    if (0 > x || x > width || 0 > y || y > height){
        return false;
    }
    if (full_d_point.find({x, y}) != full_d_point.end()){
        return true;
    }
    else if(crossroad.find({x, y}) != crossroad.end()){
//        if (crossroad[{x,y}].find(d) != crossroad[{x,y}].end()){
//            return true;
//        }
        return true;
    }
    else{
        //处理few_d_point
        //理论上每个格子都有对应的有效状态，这里简单处理，认为few_d_point类型的格子里的状态为下面几种
        set<int> valid_d = {0, 1, 2, 3, 4, 5, 6, 7};
        if (valid_d.find(d) != valid_d.end()){
            return true;
        }
    }
    return false;
}

bool Grid::passable(pair<int, int> pos) {
    return obstacles.find(pos) == obstacles.end() && path_obstacles_2d.find(pos) == path_obstacles_2d.end();
}

bool Grid::passable(tuple<int, int, int> pos) {
    pair<int, int> x_y = {get<0>(pos), get<1>(pos)};
//    return obstacles.find(x_y) == obstacles.end() && path_obstacles_3d.find(pos) == path_obstacles_3d.end();
    if (obstacles.find(x_y) != obstacles.end()){
        return false;
    }
    if (agv_goals.find(x_y) != agv_goals.end()){
        return false;
    }
    if (path_obstacles_2d.find(x_y) != path_obstacles_2d.end()){
        if (full_d_point.find(x_y) == full_d_point.end() && crossroad.find(x_y)==crossroad.end()){
            if (path_obstacles_3d.find(pos) == path_obstacles_3d.end()){
                return false;
            }
        }
    }
    if (dogs_and_owners.find(x_y) != dogs_and_owners.end()) {
        if (dogs_and_owners[x_y] != robot_id) {
            return false;
        }
    }
    return true;

//    if (obstacles.find(x_y) == obstacles.end()){
//        if (agv_goals.find(x_y) == agv_goals.end()){
//            if (path_obstacles_2d.find(x_y) != path_obstacles_2d.end()){
//                if (full_d_point.find(x_y) == full_d_point.end()){
//                    if (path_obstacles_3d.find(pos) == path_obstacles_3d.end()){
//                        return false;
//                    }
//                }
//                if (dogs_and_owners.find(x_y) != dogs_and_owners.end()){
//                    if (dogs_and_owners[x_y] != robot_id){
//                        return false;
//                    }
//                }
//            }
//            return true;
//        }
//        return false;
//    }
//    return false;
}

vector<pair<int, int>> Grid::neighbors(pair<int, int> pos) {
    vector<pair<int, int>> results = {
            {pos.first + 1, pos.second},
            {pos.first - 1, pos.second},
            {pos.first, pos.second + 1},
            {pos.first, pos.second - 1}
    };

    vector<pair<int, int>> valid_neighbors;
    for (auto& neighbor : results) {
        if (inBounds(neighbor) && passable(neighbor)) {
            valid_neighbors.push_back(neighbor);
        }
    }
    return valid_neighbors;
}

//vector<tuple<int, int, int>> Grid::neighbors(tuple<int, int, int> pos) {
//    vector<tuple<int, int, int>> results;
//    int x = get<0>(pos);
//    int y = get<1>(pos);
//    int d = get<2>(pos);
//
//    // 定义方向的移动 (x, y) 偏移量
//    vector<pair<int, int>> directions = {
//            {0, -1},  // 向上
//            {1, 0},   // 向右
//            {0, 1},   // 向下
//            {-1, 0}   // 向左
//    };
//
//    // 前进
//    int new_x = x + directions[d].first;
//    int new_y = y + directions[d].second;
////    if (inBounds({new_x, new_y}) && passable({new_x, new_y})) {
////        results.push_back({new_x, new_y, d});
////    }
//    if (inBounds({new_x, new_y}) && passable({new_x, new_y, d})) {
//        results.push_back({new_x, new_y, d});
//    }
//
//    // 左转和右转
//    int left_turn = (d + 3) % 4;
//    int right_turn = (d + 1) % 4;
//
//    if (full_d_point.find({x, y}) != full_d_point.end()){
//        results.push_back({x, y, left_turn});
//        results.push_back({x, y, right_turn});
//    }
//
//    if (crossroad.find({x, y}) != crossroad.end()){
//        results.push_back({x, y, left_turn});
//        results.push_back({x, y, right_turn});
//    }
//
//    return results;
//}

//vector<tuple<int, int, int>> Grid::neighbors(tuple<int, int, int> pos) {
//    vector<tuple<int, int, int>> results;
//    int x = get<0>(pos);
//    int y = get<1>(pos);
//    int d = get<2>(pos);
//
//    // 定义方向的移动 (x, y) 偏移量
//    vector<pair<int, int>> directions = {
//            {0, -1},  // 正上方
//            {1, -1}, //右斜上方
//            {1, 0},   // 向右
//            {1, 1}, //右斜下方
//            {0, 1},   // 向正下方
//            {-1, 1},   // 左斜下方
//            {-1, 0},   // 向左
//            {-1, -1}, //左斜上方
//    };
//
//    // 前进
//    int new_x = x + directions[d].first;
//    int new_y = y + directions[d].second;
////    if (inBounds({new_x, new_y}) && passable({new_x, new_y})) {
////        results.push_back({new_x, new_y, d});
////    }
//    if (inBounds({new_x, new_y}) && passable({new_x, new_y, d})) {
//        results.push_back({new_x, new_y, d});
//    }
//
//    // 左转和右转
//    int left_turn = (d + 7) % 8;
//    int right_turn = (d + 1) % 8;
//
//    if (full_d_point.find({x, y}) != full_d_point.end()){
//        results.push_back({x, y, left_turn});
//        results.push_back({x, y, right_turn});
//    }
//
//    if (crossroad.find({x, y}) != crossroad.end()){
//        results.push_back({x, y, left_turn});
//        results.push_back({x, y, right_turn});
//    }
//
//    return results;
//}
vector<tuple<int, int, int>> Grid::neighbors(tuple<int, int, int> pos) {
    vector<tuple<int, int, int>> results;
    int x = get<0>(pos);
    int y = get<1>(pos);
    int d = get<2>(pos);

    // 定义方向的移动 (x, y) 偏移量
    vector<pair<int, int>> move_directions = {
            {0, -1},  // 正上方
            {1, -1}, //右斜上方
            {1, 0},   // 向右
            {1, 1}, //右斜下方
            {0, 1},   // 向正下方
            {-1, 1},   // 左斜下方
            {-1, 0},   // 向左
            {-1, -1}, //左斜上方
    };

    // 前进
    int new_x = x + move_directions[d].first;
    int new_y = y + move_directions[d].second;

    // 左转和右转
    int left_turn = (d + 7) % 8;
    int right_turn = (d + 1) % 8;

    if (inBounds({x, y, left_turn})){
        results.emplace_back(x, y, left_turn);
    }
    if (inBounds({x, y, right_turn})){
        results.emplace_back(x, y, right_turn);
    }

    if (new_x != x && new_y != y){
        //检查对角线运动时，两侧是否有障碍物，后续还需要添加对agv小车的检查
        if (obstacles.find({x, new_y}) == obstacles.end() && obstacles.find({new_x, y}) == obstacles.end()){
            //前进
            if (inBounds({new_x, new_y, d}) && passable({new_x, new_y, d})) {
                results.emplace_back(new_x, new_y, d);
            }
            // 前进并左传和右转
            if (inBounds({new_x, new_y, left_turn}) && passable({new_x, new_y, left_turn})){
                results.emplace_back(new_x, new_y, left_turn);
            }
            if (inBounds({new_x, new_y, right_turn}) && passable({new_x, new_y, right_turn})){
                results.emplace_back(new_x, new_y, right_turn);
            }
        }
    }
    else{
        if (inBounds({new_x, new_y, d}) && passable({new_x, new_y, d})) {
            results.emplace_back(new_x, new_y, d);
        }
        // 前进并左传和右转
        if (inBounds({new_x, new_y, left_turn}) && passable({new_x, new_y, left_turn})){
            results.emplace_back(new_x, new_y, left_turn);
        }
        if (inBounds({new_x, new_y, right_turn}) && passable({new_x, new_y, right_turn})){
            results.emplace_back(new_x, new_y, right_turn);
        }
    }


    // 左传和右转后再前进
    int new_x_2 = x + move_directions[left_turn].first;
    int new_y_2 = y + move_directions[left_turn].second;
    int new_x_3 = x + move_directions[right_turn].first;
    int new_y_3 = y + move_directions[right_turn].second;
    if (new_x_2 != x && new_y_2 !=y){
        if (obstacles.find({x, new_y_2})==obstacles.end() && obstacles.find({new_x_2, y}) == obstacles.end()){
            if (inBounds({new_x_2, new_y_2, left_turn}) && passable({new_x_2, new_y_2, left_turn})){
                results.emplace_back(new_x_2, new_y_2, left_turn);
            }
        }
    }
    else{
        if (inBounds({new_x_2, new_y_2, left_turn}) && passable({new_x_2, new_y_2, left_turn})){
            results.emplace_back(new_x_2, new_y_2, left_turn);
        }
    }

    if (new_x_3 != x && new_y_3 !=y){
        if (obstacles.find({x, new_y_3})==obstacles.end() && obstacles.find({new_x_3, y}) == obstacles.end()){
            if (inBounds({new_x_3, new_y_3, right_turn}) && passable({new_x_3, new_y_3, right_turn})){
                results.emplace_back(new_x_3, new_y_3, right_turn);
            }
        }
    }
    else{
        if (inBounds({new_x_3, new_y_3, right_turn}) && passable({new_x_3, new_y_3, right_turn})){
            results.emplace_back(new_x_3, new_y_3, right_turn);
        }
    }




    return results;
}
// A*算法和路径规划实现
int heuristic(pair<int, int> a, pair<int, int> b) {
    return abs(a.first - b.first) + abs(a.second - b.second);
}

double heuristic(tuple<int, int, int> a, tuple<int, int, int> b) {
//    int manhattan_distance = abs(get<0>(a) - get<0>(b)) + abs(get<1>(a) - get<1>(b));
// 计算笛卡尔距离
    int dx = get<0>(b) - get<0>(a); // x 坐标的差值
    int dy = get<1>(b) - get<1>(a); // y 坐标的差值
    double cartesian_distance = sqrt(pow(dx, 2) + pow(dy, 2));
    double direction_penalty = (get<2>(a) != get<2>(b)) ? 1 : 0;
//    return manhattan_distance + direction_penalty;
    return cartesian_distance + direction_penalty;
}

double cost_a_b(tuple<int, int, int> a, tuple<int, int, int> b) {
// 计算笛卡尔距离
    int dx = get<0>(b) - get<0>(a); // x 坐标的差值
    int dy = get<1>(b) - get<1>(a); // y 坐标的差值
    double cartesian_distance = sqrt(pow(dx, 2) + pow(dy, 2));
    double scale = 1;
    if (dx!= 0 || dy!=0){
        scale = 0.5;
    }
    double direction_penalty = (get<2>(a) != get<2>(b)) ? 1*scale : 0;
    return cartesian_distance + direction_penalty;
}

vector<pair<int, int>> a_star_search(Grid& grid, pair<int, int> start, pair<int, int> goal) {
    priority_queue<pair<int, pair<int, int>>, vector<pair<int, pair<int, int>>>, greater<>> frontier;
    frontier.emplace(0, start);

//    unordered_map<pair<int, int>, pair<int, int>, hash<pair<int, int>>> came_from;
//    unordered_map<pair<int, int>, int, hash<pair<int, int>>> cost_so_far;
    unordered_map<pair<int, int>, pair<int, int>, pair_hash> came_from;
    unordered_map<pair<int, int>, int, pair_hash> cost_so_far;

    came_from[start] = {-1, -1};
    cost_so_far[start] = 0;

    while (!frontier.empty()) {
        auto current = frontier.top().second;
        frontier.pop();

        if (current == goal) break;

        for (auto& next : grid.neighbors(current)) {
            int new_cost = cost_so_far[current] + 1;
            if (cost_so_far.find(next) == cost_so_far.end() || new_cost < cost_so_far[next]) {
                cost_so_far[next] = new_cost;
                int priority = new_cost + heuristic(goal, next);
                frontier.emplace(priority, next);
                came_from[next] = current;
            }
        }
    }

    vector<pair<int, int>> path;
    auto current = goal;
    if (came_from.find(current) != came_from.end()) {
        while (current != start) {
            path.push_back(current);
            current = came_from[current];
        }
        path.push_back(start);
        reverse(path.begin(), path.end());
    }
    return path;
}

vector<vector<pair<int, int>>> plan_paths(Grid& grid, vector<pair<int, int>> starts, vector<pair<int, int>> goals) {
    vector<vector<pair<int, int>>> paths;
    for (size_t i = 0; i < starts.size(); ++i) {
        auto path = a_star_search(grid, starts[i], goals[i]);
        paths.push_back(path);
        for (auto& pos : path) {
//        grid.obstacles.insert(pos);
        grid.path_obstacles_2d.insert(pos);

        }
    }
    return paths;
}

//vector<tuple<int, int, int>> a_star_search(Grid& grid, tuple<int, int, int> start, tuple<int, int, int> goal) {
//    priority_queue<pair<int, tuple<int, int, int>>, vector<pair<int, tuple<int, int, int>>>, greater<>> frontier;
//    frontier.push({0, start});
//
//    unordered_map<tuple<int, int, int>, tuple<int, int, int>, tuple_hash> came_from;
//    unordered_map<tuple<int, int, int>, pair<int, int>, tuple_hash> cost_so_far;
//
//    came_from[start] = {-1, -1, -1};
////    cost_so_far[start] = 0;
//    cost_so_far[start] = {0, 0};  // Initial cost is 0, and no rotation at the start
//
//    while (!frontier.empty()) {
//        auto current = frontier.top().second;
//        frontier.pop();
//
//        if (current == goal) break;
//
//        for (auto& next : grid.neighbors(current)) {
//            int new_cost = cost_so_far[current].first + 1;
//            int current_rotation_count = cost_so_far[current].second;
//            int next_rotation_count = 0;
//            // Check if the move is a rotation
//            if (get<0>(current) == get<0>(next) && get<1>(current) == get<1>(next)) {
//                // It’s a rotation
//                if (current_rotation_count >= 1) {
//                    // Skip this move if the grid position has already rotated once
//                    continue;
//                }
//                //非可原地旋转点
//                if (grid.full_d_point.find({get<0>(next), get<1>(next)}) == grid.full_d_point.end() ){
//                    next_rotation_count = 1;  // Increment rotation count
//                }
//            } else {
//                // It's a movement to a different grid cell, reset rotation count
//                next_rotation_count = 0;
//            }
//
//            if (cost_so_far.find(next) == cost_so_far.end() || new_cost < cost_so_far[next].first || cost_so_far[next].second == 1) {
//                cost_so_far[next] = {new_cost, next_rotation_count};
//                int priority = new_cost + heuristic(goal, next);
//                frontier.push({priority, next});
//                came_from[next] = current;
//            }
//
//        }
//
//    }

vector<tuple<int, int, int>> a_star_search(Grid& grid, tuple<int, int, int> start, tuple<int, int, int> goal) {
    priority_queue<pair<double, tuple<int, int, int>>, vector<pair<double, tuple<int, int, int>>>, greater<>> frontier;
    frontier.emplace(0, start);

    unordered_map<tuple<int, int, int>, tuple<int, int, int>, tuple_hash> came_from;
    unordered_map<tuple<int, int, int>, pair<double, int>, tuple_hash> cost_so_far;

    came_from[start] = {-1, -1, -1};
//    cost_so_far[start] = 0;
    cost_so_far[start] = {0, 0};  // Initial cost is 0, and no rotation at the start

    while (!frontier.empty()) {
        auto current = frontier.top().second;
        frontier.pop();

        if (current == goal) break;

        for (auto& next : grid.neighbors(current)) {
//            int new_cost = cost_so_far[current].first + 1;
            double new_cost = cost_so_far[current].first + cost_a_b(current, next);
            int current_rotation_count = cost_so_far[current].second;
            int next_rotation_count = 0;
            // Check if the move is a rotation
            if (get<0>(current) == get<0>(next) && get<1>(current) == get<1>(next)) {
                // It’s a rotation
                if (current_rotation_count >= 2) {
                    // Skip this move if the grid position has already rotated once
                    continue;
                }
                //非可原地旋转点
                if (grid.full_d_point.find({get<0>(next), get<1>(next)}) == grid.full_d_point.end() ){
                    next_rotation_count += 1;  // Increment rotation count
                }
            } else {
                // It's a movement to a different grid cell, reset rotation count
                next_rotation_count = 0;
            }

            if (cost_so_far.find(next) == cost_so_far.end() || new_cost < cost_so_far[next].first || cost_so_far[next].second >=2) {
                //cost_so_far[next].second >=2该项是为了限制在crossroad连续旋转超过两次的情况，为了实现这个目的，也可以通过设置连续旋转两次后的每次旋转的cost增加
                //到无穷大来惩罚超过两次的原地旋转
                cost_so_far[next] = {new_cost, next_rotation_count};
                double priority = new_cost + heuristic(goal, next);
                frontier.emplace(priority, next);
                came_from[next] = current;
            }

        }

    }
    vector<tuple<int, int, int>> path;
    auto current = goal;
    std::cout << "cost_total:"<< cost_so_far[current].first << "\n";
    if (came_from.find(current) != came_from.end()) {
        while (current != start) {
            path.push_back(current);
            current = came_from[current];
        }
        path.push_back(start);
        reverse(path.begin(), path.end());
    }
    return path;
}

vector<vector<tuple<int, int, int>>> plan_paths(Grid& grid, vector<tuple<int, int, int>> starts, vector<tuple<int, int, int>> goals) {
    vector<vector<tuple<int, int, int>>> paths;
    for (size_t i = 0; i < starts.size(); ++i) {
        auto path = a_star_search(grid, starts[i], goals[i]);
        paths.push_back(path);
        for (auto& pos : path) {
            grid.path_obstacles_2d.insert({get<0>(pos), get<1>(pos)});
            grid.path_obstacles_3d.insert(pos);
        }
        if (!path.empty()){
            grid.path_obstacles_3d.erase(path.back());
            grid.agv_goals.insert({get<0>(path.back()), get<1>(path.back())});
//            grid.path_obstacles_3d.insert({get<0>(path.back()), get<1>(path.back()), -1});
        }

    }
    return paths;
}

vector<vector<tuple<int, int, int>>> plan_paths(Grid& grid, const std::vector<AGVReq>& agv_reqs) {
    vector<vector<tuple<int, int, int>>> paths;
    for (const auto& agv_req: agv_reqs) {
        grid.robot_id = agv_req.robot_id;
        auto path = a_star_search(grid, agv_req.start, agv_req.goal);
        if (!check_path_validity(grid, path)){
            continue;
        }
        paths.push_back(path);
        for (auto& pos : path) {
            grid.path_obstacles_2d.insert({get<0>(pos), get<1>(pos)});
            grid.path_obstacles_3d.insert(pos);
            if (grid.watch_dogs.find({get<0>(pos), get<1>(pos)}) != grid.watch_dogs.end()){
                grid.dogs_and_owners[{get<0>(pos), get<1>(pos)}] = agv_req.robot_id;
            }
        }
        if (!path.empty()){
            grid.path_obstacles_3d.erase(path.back());
            grid.agv_goals.insert({get<0>(path.back()), get<1>(path.back())});
        }

    }
    return paths;
}

bool check_path_validity(Grid& grid, vector<tuple<int, int, int>> path){
    if (!path.empty()){
        const auto& goal = path.back();
        if (grid.path_obstacles_3d.find(goal) != grid.path_obstacles_3d.end()){
            return false;
        }
    }
    return true;
}