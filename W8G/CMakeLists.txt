cmake_minimum_required(VERSION 3.16)
project(W8G LANGUAGES CXX)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(nlohmann_json REQUIRED)

add_library(w8g_core STATIC
    src/w8g.cpp
    src/cover_cost.cpp
    src/cover_representation.cpp
    src/cover_solver.cpp
    src/offset_seeds.cpp
    src/polish.cpp
    src/history_coverage.cpp
    src/adaptive_brush.cpp
    src/straight_priority.cpp
)
add_library(W8G::core ALIAS w8g_core)
target_compile_features(w8g_core PUBLIC cxx_std_17)
target_include_directories(w8g_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(w8g_core PRIVATE Eigen3::Eigen nlohmann_json::nlohmann_json)

add_executable(w8g src/main.cpp)
target_link_libraries(w8g PRIVATE W8G::core nlohmann_json::nlohmann_json)
