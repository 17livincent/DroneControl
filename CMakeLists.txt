cmake_minimum_required(VERSION 3.21)
project(DroneControl LANGUAGES CXX)
set(CMAKE_PROJECT_VERSION 0.1.0)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(drone_sim
    src/main.cpp
)

target_include_directories(drone_sim PRIVATE include)

add_compile_options(-Wall -Werror)
