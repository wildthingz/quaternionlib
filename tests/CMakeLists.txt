FetchContent_Declare(googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.tar.gz
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE) # Windows: keep /MD like the rest of the build
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_executable(unit_tests
        cpp/test_continuity.cpp
        cpp/test_math.cpp
)
target_link_libraries(unit_tests PRIVATE QuaternionLib::QuaternionLib GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(unit_tests)

# Python tests run under pytest against the freshly built module.
if(TARGET quaternionlib_py)
    add_test(NAME python_tests
            COMMAND Python3::Interpreter -m pytest -q ${CMAKE_CURRENT_SOURCE_DIR}/python)
    set_tests_properties(python_tests PROPERTIES
            ENVIRONMENT "PYTHONPATH=$<TARGET_FILE_DIR:quaternionlib_py>")
endif()
