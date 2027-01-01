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
| Floating-point precision | `double` |
| Physical units | SI, radians |
| Numerical integration | Semi-implicit Euler initially |
| Unit testing | GoogleTest |
| Test orchestration | CTest |
| Architecture | Independent, reusable library targets |
