# SPDX-License-Identifier: GPL-3.0-or-later
# Offline only. Reuse the same plant, compiler options and replay arithmetic.
add_library(ot_motion STATIC motion12.cpp)
target_include_directories(ot_motion PUBLIC . PRIVATE ../../runtime/src)
target_link_libraries(ot_motion PUBLIC ot_bench)

add_executable(triplex_motion main12.cpp)
target_link_libraries(triplex_motion PRIVATE ot_motion)
set_target_properties(triplex_motion PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

if(BUILD_TESTING)
    add_executable(test_motion12 test_motion12.cpp)
    target_link_libraries(test_motion12 PRIVATE ot_motion)
    add_test(NAME test_motion12 COMMAND test_motion12)
    add_test(NAME motion_summary COMMAND triplex_motion)
    add_test(NAME motion_trace COMMAND triplex_motion --trace loss0 hold)
    add_test(NAME motion_bad_policy COMMAND triplex_motion --trace gap unknown)
    set_tests_properties(motion_bad_policy PROPERTIES WILL_FAIL TRUE)
    find_package(Python3 3.10 QUIET COMPONENTS Interpreter)
    if(Python3_Interpreter_FOUND)
        add_test(NAME motion_outputs COMMAND "${Python3_EXECUTABLE}" -B
            "${CMAKE_CURRENT_SOURCE_DIR}/check.py" "$<TARGET_FILE:triplex_motion>")
    endif()
endif()
