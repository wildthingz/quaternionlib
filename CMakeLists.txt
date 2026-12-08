cmake_minimum_required(VERSION 3.21...3.31)

project(QuaternionLib
        VERSION 1.1.0
        LANGUAGES CXX
        DESCRIPTION "Continuity-aware quaternion to Euler angle conversion"
)

# Tests and Python bindings are on by default only when this is the top-level project,
# so add_subdirectory / FetchContent users get just the header-only library.
option(QUATLIB_BUILD_TESTS "Build the C++ and Python tests" ${PROJECT_IS_TOP_LEVEL})
option(QUATLIB_BUILD_PYTHON "Build the Python module" ${PROJECT_IS_TOP_LEVEL})

include(FetchContent)

# --- Eigen (header-only): use an installed copy, otherwise download headers only ---
find_package(Eigen3 3.4 QUIET NO_MODULE)
if(NOT TARGET Eigen3::Eigen)
    FetchContent_Declare(eigen
            URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
            SOURCE_SUBDIR do-not-build  # download only; skip Eigen's own CMake project
    )
    FetchContent_MakeAvailable(eigen)
    add_library(Eigen3::Eigen INTERFACE IMPORTED)
    target_include_directories(Eigen3::Eigen INTERFACE ${eigen_SOURCE_DIR})
endif()

# --- The library (header-only) ---
add_library(quaternionlib INTERFACE)
add_library(QuaternionLib::QuaternionLib ALIAS quaternionlib)
target_include_directories(quaternionlib INTERFACE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_compile_features(quaternionlib INTERFACE cxx_std_20)
target_link_libraries(quaternionlib INTERFACE Eigen3::Eigen)

# --- Python module: import quaternionlib ---
if(QUATLIB_BUILD_PYTHON OR SKBUILD)
    find_package(Python3 COMPONENTS Interpreter Development.Module REQUIRED)
    find_package(pybind11 CONFIG QUIET)
    if(NOT pybind11_FOUND)
        FetchContent_Declare(pybind11
                URL https://github.com/pybind/pybind11/archive/refs/tags/v2.13.6.tar.gz
        )
        FetchContent_MakeAvailable(pybind11)
    endif()

    # Target name differs from the C++ library target; the file is still quaternionlib.<ext>.
    pybind11_add_module(quaternionlib_py bindings/bindings.cpp)
    target_link_libraries(quaternionlib_py PRIVATE QuaternionLib::QuaternionLib)
    set_target_properties(quaternionlib_py PROPERTIES OUTPUT_NAME quaternionlib)

    if(SKBUILD)
        install(TARGETS quaternionlib_py LIBRARY DESTINATION .)
    endif()
endif()

# --- Tests ---
if(QUATLIB_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
