cmake_minimum_required(VERSION 3.19)
project(solvers LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(Python 3.11 COMPONENTS Interpreter Development.Module REQUIRED)
execute_process(COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
    OUTPUT_VARIABLE nanobind_ROOT OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
find_package(nanobind CONFIG REQUIRED)
nanobind_add_module(ocl_solvers solver.cpp "${CMAKE_BINARY_DIR}/vehicle.c" NOMINSIZE)
target_include_directories(ocl_solvers PRIVATE "${CMAKE_BINARY_DIR}")
