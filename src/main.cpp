#include "PathPlanning.h"
#include <opencv2/opencv.hpp>
#include <tuple>
#include <vector>

using namespace std;
using namespace cv;

void print_grid(Grid& grid, const vector<vector<pair<int, int>>>& paths, const vector<pair<int, int>> starts,
                vector<pair<int, int>> goals) {
    // 打印网格的顶部边框
    cout << "  ";
    for (int x = 0; x < grid.width; ++x) {
        cout << "-----";
    }
    cout << endl;

    // 打印网格的每一行
    for (int y = 0; y < grid.height; ++y) {
        cout << y << " | ";
        for (int x = 0; x < grid.width; ++x) {
            char ch = ' ';
            // 检查每个单元格是否是障碍物
//            if (grid.passable({x, y})) {
            if (grid.obstacles.find({x, y}) == grid.obstacles.end()) {
                // 检查每个单元格是否是起点
                for (const auto& start : starts) {
                    if (start == make_pair(x, y)) ch = 'S';
                }
                // 检查每个单元格是否是终点
                for (const auto& goal : goals) {
                    if (goal == make_pair(x, y)) ch = 'E';
                }
                // 检查路径
                for (const auto& path : paths) {
                    if (path.size() > 2) {
                        for (int i=1; i < path.size()-1; i++){
                            if (path[i] == make_pair(x, y)) ch= '*';
                        }
                    }
//                    for (const auto& pos : path) {
//                        if (pos == make_pair(x, y)) ch = 'P';
//                    }
                }
            } else {
                ch = '#';
            }
            cout << ch << " | ";
        }
        cout << endl;
        // 打印网格的底部边框
        if (y < grid.height - 1) {
            cout << "  ";
            for (int x = 0; x < grid.width; ++x) {
                cout << "-----";
            }
            cout << endl;
        }
    }
}

// 绘制箭头头部的辅助函数
void draw_arrow_head(cv::Mat& img, cv::Point start, cv::Point end, cv::Scalar color) {
    double angle = atan2(end.y - start.y, end.x - start.x);
    double length = 10; // 箭头头部长度
    cv::Point p1 = cv::Point(
            start.x + cos(angle + CV_PI / 4) * length,
            start.y + sin(angle + CV_PI / 4) * length
    );
    cv::Point p2 = cv::Point(
            start.x + cos(angle - CV_PI / 4) * length,
            start.y + sin(angle - CV_PI / 4) * length
    );
    cv::line(img, end, p1, color, 2);
    cv::line(img, end, p2, color, 2);
}
//void visualize_path(const vector<tuple<int, int, int>>& path, const Grid& grid) {
//    // Create an empty image (500x500 for simplicity)
//    int cell_size = 40;  // Size of each cell in the grid
//    int img_width = grid.width * cell_size;
//    int img_height = grid.height * cell_size;
//    Mat img = Mat::zeros(img_height, img_width, CV_8UC3);
//
//    // Draw obstacles
//    for (const auto& obs : grid.obstacles) {
//        int x = obs.first * cell_size;
//        int y = obs.second * cell_size;
//        rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(0, 0, 255), FILLED);
//    }
//
//    // Draw dynamic obstacles
////    for (const auto& dyn_obs : grid.path_obstacles_2d) {
////        int x = dyn_obs.first * cell_size;
////        int y = dyn_obs.second * cell_size;
////        rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(0, 165, 255), FILLED);
////    }
//
//    // Draw the path with direction arrows
//    pair<int, int> last_point(-1, -1);
//    for (size_t i = 0; i < path.size(); ++i) {
//        int x = get<0>(path[i]) * cell_size;
//        int y = get<1>(path[i]) * cell_size;
//        rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(255, 255, 255), FILLED);
//        pair<int, int> current_point = std::make_pair(x,y);
//
//        // Draw direction arrow
//        int d = get<2>(path[i]);  // Direction: 0 = up, 1 = right, 2 = down, 3 = left
//        Point center(x + cell_size / 2, y + cell_size / 2);
//        Point arrow_tip;
//        int x_offset = 0;
//        int y_offset = 0;
//        if(current_point == last_point){
//            x_offset = 6;
//            y_offset = 6;
//        }
//        last_point = current_point;
//        switch (d) {
//            case 0: // Up
//                arrow_tip = Point(center.x, center.y - cell_size / 3 - y_offset);
//                draw_arrow_head(img, center, arrow_tip, Scalar(255, 0, 0));
//                line(img, center, arrow_tip, Scalar(255, 0, 0), 2);
//                break;
//            case 1: // Right
//                arrow_tip = Point(center.x + cell_size / 3 + x_offset, center.y);
//                draw_arrow_head(img, center, arrow_tip, Scalar(0, 255, 0));
//                line(img, center, arrow_tip, Scalar(0, 255, 0), 2);
//                break;
//            case 2: // Down
//                arrow_tip = Point(center.x, center.y + cell_size / 3 + y_offset);
//                draw_arrow_head(img, center, arrow_tip, Scalar(0, 0, 255));
//                line(img, center, arrow_tip, Scalar(0, 0, 255), 2);
//                break;
//            case 3: // Left
//                arrow_tip = Point(center.x - cell_size / 3 - x_offset, center.y);
//                draw_arrow_head(img, center, arrow_tip, Scalar(255, 255, 0));
//                line(img, center, arrow_tip, Scalar(0, 0, 0), 2);
//                break;
//        }
//    }
//
//    // Draw the start point (Green)
//    int start_x = get<0>(path.front()) * cell_size;
//    int start_y = get<1>(path.front()) * cell_size;
//    rectangle(img, Point(start_x, start_y), Point(start_x + cell_size, start_y + cell_size), Scalar(0, 255, 0), FILLED);
//
//    // Draw the goal point (Blue)
//    int goal_x = get<0>(path.back()) * cell_size;
//int goal_y = get<1>(path.back()) * cell_size;
//rectangle(img, Point(goal_x, goal_y), Point(goal_x + cell_size, goal_y + cell_size), Scalar(255, 0, 0), FILLED);
//
//// Display the image
//imshow("Path Visualization", img);
//waitKey(0);
//}

//void visualize_path(const vector<tuple<int, int, int>>& path, const Grid& grid, int cell_size = 40) {
//    int img_width = grid.width * cell_size;
//    int img_height = grid.height * cell_size;
//    Mat img = Mat::zeros(img_height, img_width, CV_8UC3);
//
//    // Draw obstacles
//    for (const auto& obs : grid.obstacles) {
//        int x = obs.first * cell_size;
//        int y = obs.second * cell_size;
//        rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(0, 0, 255), FILLED);
//    }
//
//    // Draw dynamic obstacles
//    for (const auto& dyn_obs : grid.path_obstacles_2d) {
//        int x = dyn_obs.first * cell_size;
//        int y = dyn_obs.second * cell_size;
//        rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(0, 165, 255), FILLED);
//    }
//
//    // Store positions of arrows for cells with multiple directions
//    map<pair<int, int>, vector<int>> direction_map;
//
//    // First, draw the background for the entire path
//    for (const auto& p : path) {
//        int x = get<0>(p) * cell_size;
//        int y = get<1>(p) * cell_size;
//        rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(255, 255, 255), FILLED);
//
//        pair<int, int> cell_coords = {get<0>(p), get<1>(p)};
//        direction_map[cell_coords].push_back(get<2>(p));
//    }
//
//    // Now draw arrows, ensuring they don't overlap
//    for (const auto& entry : direction_map) {
//        int x = entry.first.first * cell_size;
//        int y = entry.first.second * cell_size;
//        const vector<int>& directions = entry.second;
//
//        for (size_t i = 0; i < directions.size(); ++i) {
//            int d = directions[i];  // Direction: 0 = up, 1 = right, 2 = down, 3 = left
//            Point center(x + cell_size / 2, y + cell_size / 2);
//            Point arrow_tip;
//            int offset = 10;  // Offset to adjust arrow length
//
//            switch (d) {
//                case 0: // Up
//                    arrow_tip = Point(center.x, center.y - cell_size / 2 + offset);
//                    break;
//                case 1: // Right
//                    arrow_tip = Point(center.x + cell_size / 2 - offset, center.y);
//                    break;
//                case 2: // Down
//                    arrow_tip = Point(center.x, center.y + cell_size / 2 - offset);
//                    break;
//                case 3: // Left
//                    arrow_tip = Point(center.x - cell_size / 2 + offset, center.y);
//                    break;
//            }
//
//            // Adjust arrow position slightly based on its index
//            Point adjusted_center = center + Point(i * 5 - directions.size() * 2, i * 5 - directions.size() * 2);
//            arrowedLine(img, adjusted_center, arrow_tip, Scalar(0, 0, 0), 2, 8, 0, 0.3);
//        }
//    }
//
//    // Draw the start point (Green)
//    int start_x = get<0>(path.front()) * cell_size;
//    int start_y = get<1>(path.front()) * cell_size;
//    rectangle(img, Point(start_x, start_y), Point(start_x + cell_size, start_y + cell_size), Scalar(0, 255, 0), FILLED);
//
//    // Draw the goal point (Blue)
//    int goal_x = get<0>(path.back()) * cell_size;
//    int goal_y = get<1>(path.back()) * cell_size;
//    rectangle(img, Point(goal_x, goal_y), Point(goal_x + cell_size, goal_y + cell_size), Scalar(255, 0, 0), FILLED);
//
//    // Display the image
//    imshow("Path Visualization", img);
//    waitKey(0);
//}
void visualize_path(const vector<vector<tuple<int, int, int>>>& paths, const Grid& grid, int cell_size = 40) {
    int img_width = grid.width * cell_size;
    int img_height = grid.height * cell_size;
    int axis_offset = cell_size ; // 轴标签的偏移量

    cv::Mat img = cv::Mat::zeros(img_height + axis_offset, img_width + axis_offset, CV_8UC3);

// 绘制 y 轴（垂直线在网格右侧）
    cv::line(img, cv::Point(img_width + axis_offset - 1, cell_size), cv::Point(img_width + axis_offset - 1, img_height+ axis_offset), cv::Scalar(255, 255, 255), 2);

// 绘制 x 轴（水平线在网格上方）
    cv::line(img, cv::Point(0, 0), cv::Point(img_width + axis_offset - 1, 0), cv::Scalar(255, 255, 255), 2);


    // Add labels to the x-axis
    for (int i = 0; i <= grid.width; ++i) {
        int x = i * cell_size;
        line(img, Point(x, 0), Point(x, cell_size/4), Scalar(255, 255, 255), 2);
        putText(img, to_string(i), Point(x, cell_size/2 ), FONT_HERSHEY_SIMPLEX, 0.5, Scalar(255, 255, 255), 1);
    }

    // Add labels to the y-axis
    for (int i = 0; i <= grid.height; ++i) {
        int y = img_height - i * cell_size;
        line(img, Point(img_width + cell_size/2 , y), Point(img_width + axis_offset, y), Scalar(255, 255, 255), 2);
        putText(img, to_string(grid.height - i), Point(img_width + cell_size/6 , y), FONT_HERSHEY_SIMPLEX, 0.5, Scalar(255, 255, 255), 1);
    }

    // Draw obstacles
    for (const auto& obs : grid.obstacles) {
        int x = obs.first * cell_size;
        int y = obs.second * cell_size;
        rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(0, 0, 255), FILLED);
    }

    // Draw dynamic obstacles
    for (const auto& dyn_obs : grid.path_obstacles_2d) {
        int x = dyn_obs.first * cell_size;
        int y = dyn_obs.second * cell_size;
        rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(0, 165, 255), FILLED);
    }

    // Draw full_d_point
    for (const auto& full_d : grid.full_d_point) {
        int x = full_d.first * cell_size;
        int y = full_d.second * cell_size;
        rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(123, 165, 255), FILLED);
    }

    // Draw crossroad
    for (const auto& cross : grid.crossroad) {
        int x = cross.first * cell_size;
        int y = cross.second * cell_size;
        rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(255, 165, 255), FILLED);
    }

    // Draw watch_dogs
    for (const auto& dog : grid.watch_dogs) {
        int x = dog.first * cell_size;
        int y = dog.second * cell_size;
        rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(50, 165, 100), FILLED);
    }

    // Draw dogs and owner
    for (const auto& dog_owner : grid.dogs_and_owners) {
        int x = dog_owner.first.first * cell_size;
        int y = dog_owner.first.second * cell_size;
        int robot_id = dog_owner.second;
        rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(50, 200, 225), FILLED);
        cv::putText(img, to_string(robot_id), cv::Point(x + cell_size /4, y + cell_size / 3), cv::FONT_HERSHEY_SIMPLEX, 0.4, Scalar(0, 0, 255), 1);

    }

    for (const auto& path : paths) {
        if (path.empty()){
            continue;
        }
        // Store positions of arrows for cells with multiple directions
        map<pair<int, int>, vector<int>> direction_map;

        int arrow_counter = 0; // 编号计数器，从 1 开始
        // First, draw the background for the entire path
        for (const auto& p : path) {
            int x = get<0>(p) * cell_size;
            int y = get<1>(p) * cell_size;
            //绘制路径的色块
//            rectangle(img, Point(x, y), Point(x + cell_size, y + cell_size), Scalar(255, 255, 255), FILLED);

            pair<int, int> cell_coords = {get<0>(p), get<1>(p)};
            direction_map[cell_coords].push_back(get<2>(p));
            // Put the number on the image close to the arrow
            string number_str = to_string(arrow_counter++);
            cv::putText(img, number_str, cv::Point(x + cell_size /2, y + cell_size / 3), cv::FONT_HERSHEY_SIMPLEX, 0.4, Scalar(0, 0, 0), 1);
        }
//        // Draw the start point (Green)
        int start_x = get<0>(path.front()) * cell_size;
        int start_y = get<1>(path.front()) * cell_size;
        rectangle(img, Point(start_x, start_y), Point(start_x + cell_size, start_y + cell_size), Scalar(0, 255, 0), FILLED);

        // Draw the goal point (Blue)
        int goal_x = get<0>(path.back()) * cell_size;
        int goal_y = get<1>(path.back()) * cell_size;
        rectangle(img, Point(goal_x, goal_y), Point(goal_x + cell_size, goal_y + cell_size), Scalar(255, 0, 0), FILLED);

        // Now draw arrows, ensuring they don't overlap
        for (const auto& entry : direction_map) {
            int x = entry.first.first * cell_size;
            int y = entry.first.second * cell_size;
            const vector<int>& directions = entry.second;

            for (size_t i = 0; i < directions.size(); ++i) {
                int d = directions[i];  // Direction: 0 = up, 1 = right, 2 = down, 3 = left
                Point center(x + cell_size / 2, y + cell_size / 2);
                Point arrow_tip;
                int offset = 6 ;  // Offset the arrow positions to avoid overlap

//                switch (d) {
//                    case 0: // Up
//                        arrow_tip = Point(center.x, center.y - cell_size / 4 - offset);
//                        break;
//                    case 1: // Right
//                        arrow_tip = Point(center.x + cell_size / 4 + offset, center.y);
//                        break;
//                    case 2: // Down
//                        arrow_tip = Point(center.x, center.y + cell_size / 4 + offset);
//                        break;
//                    case 3: // Left
//                        arrow_tip = Point(center.x - cell_size / 4 - offset, center.y);
//                        break;
//                }
                switch (d) {
                    case 0: // Up
                        arrow_tip = Point(center.x, center.y - cell_size / 4 - offset);
                        break;
                    case 1: // Up-Right (Diagonal)
                        arrow_tip = Point(center.x + cell_size / 4  + offset, center.y - cell_size / 4  - offset);
                        break;
                    case 2: // Right
                        arrow_tip = Point(center.x + cell_size / 4 + offset, center.y);
                        break;
                    case 3: // Down-Right (Diagonal)
                        arrow_tip = Point(center.x + cell_size / 4  + offset, center.y + cell_size / 4  + offset);
                        break;
                    case 4: // Down
                        arrow_tip = Point(center.x, center.y + cell_size / 4 + offset);
                        break;
                    case 5: // Down-Left (Diagonal)
                        arrow_tip = Point(center.x - cell_size / 4  - offset, center.y + cell_size / 4  + offset);
                        break;
                    case 6: // Left
                        arrow_tip = Point(center.x - cell_size / 4 - offset, center.y);
                        break;
                    case 7: // Up-Left (Diagonal)
                        arrow_tip = Point(center.x - cell_size / 4  - offset, center.y - cell_size / 4  - offset);
                        break;
                }
                arrowedLine(img, center, arrow_tip, Scalar(0, 0, 0), 2, 8, 0, 0.3);

            }

        }
    }

    // Display the image
    imshow("Path Visualization", img);
    waitKey(0);
}
int main() {
    int width = 30, height = 13;
    vector<pair<int, int>> obstacles = {{19, 1},{21,2} ,{21,4},{21,6},{21,7},{21,8},{21,11} ,{21,12} ,{21,13},
                                        {22,2},{22,4},{22,6},{22,7},{22,8},{22,11} ,{22,12} ,{22,13},
                                        {23, 6},{23, 7}, {23, 8},{24, 2}, {24, 4}, {24, 6},
                                         {24, 7},{24, 8},{24,11} ,{24,12} ,{24,13},
                                         {25, 2}, {25, 4},{25, 6},{25, 7},{25, 8}, {25,9},{26, 6},
                                        {26, 7},{26,9} ,{26,11} ,{26,12} ,{26,13} ,{27,2},{27,4}, {27,6}, {27,7},{27,9},{28, 2},
                                        {28, 4},{28, 9}, {28, 11}, {28, 12}, {28, 13}};
    vector<pair<int, int>> full_d_point = {  {18,1}, {19,2},{25,10}, {29, 13}};
    vector<pair<int, int>> crossroad = { {23, 3}, {23, 5},{26, 1}, {26, 3},{26, 5},{29,1}, {29,3}, {29,5},{29,10}};
    vector<pair<int, int>> watch_dogs = {{29,11}};

    Grid grid(width, height, obstacles, full_d_point, crossroad, watch_dogs);

    ///二维平面规划
//    vector<pair<int, int>> starts = { {0, 1}, {0,0}};
//    vector<pair<int, int>> goals = {{8, 9}, {0, 9}};
//
//    auto paths = plan_paths(grid, starts, goals);
//    for (size_t i = 0; i < paths.size(); ++i) {
//        cout << "Path for agent " << i << ": ";
//        for (auto& pos : paths[i]) {
//            cout << "(" << pos.first << ", " << pos.second << ") ";
//        }
//        cout << endl;
//    }
//    print_grid(grid, paths, starts, goals);

    ///三维平面规划
    vector<tuple<int, int, int>> starts_3d = { {20, 1, 0}, {26, 1, 0}}; //{6, 1, 0}
    vector<tuple<int, int, int>> goals_3d = {{29, 12, 0}, {29, 2, 4}}; // {5, 9, 0}

    std::vector<AGVReq> agv_reqs;
    agv_reqs.emplace_back(AGVReq{{20, 1, 2}, {29,7, 2}, 1});
    agv_reqs.emplace_back(AGVReq{{18, 1, 3},{29, 8, 6}, 2});

//    vector<tuple<int, int, int>> starts_3d = { {0, 0, 0}};
//    vector<tuple<int, int, int>> goals_3d = {{0, 9, 0}};

//    auto paths_3d = plan_paths(grid, starts_3d, goals_3d);
    auto paths_3d = plan_paths(grid, agv_reqs);

    for (size_t i = 0; i < paths_3d.size(); ++i) {
        cout << "Path for agent " << i+1 << ": ";
        for (auto& pos : paths_3d[i]) {
            cout << "(" << get<0>(pos) << ", " << get<1>(pos) << ", "<< get<2>(pos) << ") ";
        }
        cout << endl;
    }
//    print_grid(grid, paths_3d, starts, goals);
    visualize_path(paths_3d, grid);

    return 0;
}
