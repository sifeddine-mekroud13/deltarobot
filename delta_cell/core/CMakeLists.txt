cmake_minimum_required(VERSION 3.16)
project(delta_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Header-only library: the same headers are compiled into the MCU firmware (T = float),
# the ROS 2 motion node and the Python module.
add_library(delta_core INTERFACE)
target_include_directories(delta_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

enable_testing()
add_executable(test_core tests/test_core.cpp)
target_link_libraries(test_core PRIVATE delta_core)
target_include_directories(test_core PRIVATE tests)
target_compile_options(test_core PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME test_core COMMAND test_core)

add_executable(test_mcu tests/test_mcu.cpp)
target_link_libraries(test_mcu PRIVATE delta_core)
target_compile_options(test_mcu PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME test_mcu COMMAND test_mcu)

add_executable(test_dynamics tests/test_dynamics.cpp)
target_link_libraries(test_dynamics PRIVATE delta_core)
target_compile_options(test_dynamics PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME test_dynamics COMMAND test_dynamics)

add_executable(test_cell_io tests/test_cell_io.cpp)
target_link_libraries(test_cell_io PRIVATE delta_core)
target_compile_options(test_cell_io PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME test_cell_io COMMAND test_cell_io)

add_executable(test_core_original tests/test_core_original.cpp)
target_link_libraries(test_core_original PRIVATE delta_core)
target_include_directories(test_core_original PRIVATE tests)
add_test(NAME test_core_original COMMAND test_core_original)

# T = float as on the MCU: must compile warning-free with double-promotion / float-conversion checks.
add_executable(float_build tests/float_build.cpp)
target_link_libraries(float_build PRIVATE delta_core)
target_compile_options(float_build PRIVATE -Wall -Wextra -Wpedantic -Wdouble-promotion -Wfloat-conversion -Werror)
add_test(NAME float_build COMMAND float_build)

option(DELTA_CORE_PYTHON "Build the Python module (needs pybind11)" ON)
if(DELTA_CORE_PYTHON)
  find_package(Python3 COMPONENTS Interpreter Development.Module REQUIRED)
  execute_process(COMMAND ${Python3_EXECUTABLE} -m pybind11 --cmakedir
                  OUTPUT_VARIABLE pybind11_DIR OUTPUT_STRIP_TRAILING_WHITESPACE)
  find_package(pybind11 CONFIG REQUIRED)
  pybind11_add_module(delta_core_py python/bindings.cpp)
  set_target_properties(delta_core_py PROPERTIES OUTPUT_NAME delta_core)
  target_link_libraries(delta_core_py PRIVATE delta_core)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS delta_core EXPORT delta_coreTargets)
install(EXPORT delta_coreTargets NAMESPACE delta:: DESTINATION lib/cmake/delta_core)
