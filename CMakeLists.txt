cmake_minimum_required(VERSION 3.21...3.24)
project(DroneControl LANGUAGES CXX)
set(CMAKE_PROJECT_VERSION 0.1.0)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-Wall -Werror)

add_executable(drone_sim
    src/main.cpp
)

add_subdirectory(src)

target_link_libraries(drone_sim
    PRIVATE
    RotationalDynamics)

include(CTest)
if(BUILD_TESTING)
    add_subdirectory(tests)
endif()
