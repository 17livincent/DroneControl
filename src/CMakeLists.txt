add_library(RotationalDynamics
    EXCLUDE_FROM_ALL
    RotationalDynamics.cpp)

target_link_libraries(RotationalDynamics PRIVATE project_compile_options)

target_include_directories(RotationalDynamics
    PUBLIC
    ./include)

add_library(PIDController
    EXCLUDE_FROM_ALL
    PIDController.cpp)

target_link_libraries(PIDController PRIVATE project_compile_options)

target_include_directories(PIDController
    PUBLIC
    ./include)
