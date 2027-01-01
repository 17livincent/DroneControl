find_package(GTest QUIET)
if(NOT GTest_FOUND)
    include(FetchContent)
    set(BUILD_GMOCK OFF)
    set(INSTALL_GTEST OFF)
    FetchContent_Declare(googletest
        URL https://codeload.github.com/google/googletest/tar.gz/refs/tags/v1.17.0
        URL_HASH SHA256=65fab701d9829d38cb77c14acdc431d2108bfdbf8979e40eb8ae567edf10b27c
    )
    FetchContent_MakeAvailable(googletest)
endif()

include(GoogleTest)

add_executable(Test_RotationalDynamics
    Test_RotationalDynamics.cpp)

target_link_libraries(Test_RotationalDynamics
    PRIVATE
    project_compile_options
    RotationalDynamics
    GTest::gtest_main)

add_executable(Test_PIDController
    Test_PIDController.cpp)

target_link_libraries(Test_PIDController
    PRIVATE
    project_compile_options
    PIDController
    GTest::gtest_main)

gtest_discover_tests(Test_RotationalDynamics)
gtest_discover_tests(Test_PIDController)
