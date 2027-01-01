# DroneControl
A C++ project to explore PID and drone control.

## Development Standards
| Standard | Selection |
|---|---|
| Language | C++23 |
| Compiler | GCC 15+ preferred |
| Build system | CMake |
| Build generator | Ninja |
| Build configuration | CMake presets |
| Compiler warnings | `-Wall -Wextra -Wpedantic -Werror` |
| Code formatter | clang-format 21 |
| Floating-point precision | `double` |
| Physical units | SI, radians |
| Numerical integration | Semi-implicit Euler initially |
| Simulation timestep | Fixed initially |
| Unit testing | GoogleTest |
| Test orchestration | CTest |
| Continuous integration | GitHub Actions |
| Visualization | Python/Matplotlib |
| Production dependencies | None initially |
| Architecture | Independent, reusable library targets |
