cmake_minimum_required(VERSION 3.28)
project(agv_path_planning)

set(CMAKE_CXX_STANDARD 17)
# Find OpenCV package
find_package(OpenCV REQUIRED)

add_executable(agv_path_planning src/main.cpp
        include/PathPlanning.h
        src/PathPlanning.cpp
)

add_executable(main_test tests/MainTest.cpp
        include/PathPlanning.h
        src/PathPlanning.cpp)

target_include_directories(agv_path_planning PRIVATE include ${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
target_include_directories(main_test PRIVATE include ${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})

target_link_libraries(agv_path_planning PRIVATE ${OpenCV_LIBS})
target_link_libraries(main_test PRIVATE ${OpenCV_LIBS})
