cmake_minimum_required(VERSION 3.21...3.24)
project(DroneControl VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(project_compile_options INTERFACE)
target_compile_options(project_compile_options INTERFACE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(drone_sim
    src/main.cpp
)

add_subdirectory(src)

target_link_libraries(drone_sim
    PRIVATE
    project_compile_options
    RotationalDynamics
    PIDController)

include(CTest)
if(BUILD_TESTING)
    add_subdirectory(tests)
endif()
