# SPDX-License-Identifier: GPL-3.0-or-later
cmake_minimum_required(VERSION 3.20)
set(OPENTRIPLEX_ZIG "" CACHE FILEPATH "Optional absolute path to Zig (uses zig cc, ar and ranlib)")
if(OPENTRIPLEX_ZIG)
    if(NOT EXISTS "${OPENTRIPLEX_ZIG}")
        message(FATAL_ERROR "Zig executable not found: ${OPENTRIPLEX_ZIG}")
    endif()
    set(CMAKE_C_COMPILER "${OPENTRIPLEX_ZIG}")
    set(CMAKE_C_COMPILER_ARG1 "cc")
    if(CMAKE_HOST_WIN32 AND NOT CMAKE_USER_MAKE_RULES_OVERRIDE_C)
        # CMake probes the MinGW linker with -Wl,-v. Zig 0.13 rejects
        # that diagnostic option. Keep the ABI probe and compiler checks.
        set(CMAKE_USER_MAKE_RULES_OVERRIDE_C "${CMAKE_BINARY_DIR}/zig-abi.cmake")
        file(WRITE "${CMAKE_USER_MAKE_RULES_OVERRIDE_C}"
            "unset(CMAKE_C_VERBOSE_LINK_FLAG)\n")
    endif()
endif()

project(OpenTriplexFCS LANGUAGES C)
include(CTest)
option(OPENTRIPLEX_REPLAY_MATH "Experimental strict binary64 math for tilt SIL replay" OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(OPENTRIPLEX_ZIG)
    # A Zig installation provides these tools as subcommands.
    set(CMAKE_C_ARCHIVE_CREATE "\"${OPENTRIPLEX_ZIG}\" ar qc <TARGET> <OBJECTS>")
    set(CMAKE_C_ARCHIVE_APPEND "\"${OPENTRIPLEX_ZIG}\" ar q <TARGET> <OBJECTS>")
    set(CMAKE_C_ARCHIVE_FINISH "\"${OPENTRIPLEX_ZIG}\" ranlib <TARGET>")
endif()
if(NOT CMAKE_C_COMPILER_ID MATCHES "^(GNU|Clang|AppleClang)$" OR MSVC)
    message(FATAL_ERROR "Use GCC, Clang with the GNU driver, or -DOPENTRIPLEX_ZIG=<path>")
endif()

# Host-only SIL. The command-line programs and tests have separate mains.
file(GLOB core_sources CONFIGURE_DEPENDS
    engineering/flight/*.c
    engineering/sensors/drivers/*.c
    engineering/sensors/frontend/*.c
    runtime/src/*.c
)
add_library(opentriplex STATIC ${core_sources})
target_include_directories(opentriplex PUBLIC
    engineering/flight
    engineering/sensors/include
    runtime/include
)
target_compile_options(opentriplex PUBLIC
    -Wall -Wextra -Werror -Wconversion -UNDEBUG -fno-fast-math -ffp-contract=off
)
target_link_libraries(opentriplex PUBLIC m)
if(OPENTRIPLEX_REPLAY_MATH)
    target_compile_definitions(opentriplex PUBLIC OTF11_REPLAY_MATH=1)
endif()

add_executable(triplex_sil runtime/cli.c)
target_link_libraries(triplex_sil PRIVATE opentriplex)

add_executable(triplex_schedule runtime/scheduled.c)
target_link_libraries(triplex_schedule PRIVATE opentriplex)

add_executable(triplex_common runtime/common.c)
target_link_libraries(triplex_common PRIVATE opentriplex)

add_executable(triplex_pad runtime/pad.c)
target_link_libraries(triplex_pad PRIVATE opentriplex)

add_executable(triplex_outages runtime/outages.c)
target_link_libraries(triplex_outages PRIVATE opentriplex)

add_executable(triplex_tilt runtime/tilt.c runtime/avionics/host/trajectory11.c)
target_link_libraries(triplex_tilt PRIVATE opentriplex)

if(BUILD_TESTING)
    add_test(NAME triplex_schedule COMMAND triplex_schedule)
    foreach(family IN ITEMS vxworks653 integrity178)
        string(TOUPPER "${family}" selector)
        set(partition "host_${family}")
        add_executable("${partition}" runtime/avionics/apex11.c
            runtime/avionics/sil11.c runtime/avionics/mission_port11.c
            runtime/avionics/host/test_partition11.c runtime/avionics/host/stats11.c
            runtime/avionics/host/trajectory11.c)
        target_compile_definitions("${partition}" PRIVATE P11_HOST=1 "P11_${selector}=1")
        target_include_directories("${partition}" PRIVATE runtime/avionics)
        target_link_libraries("${partition}" PRIVATE opentriplex)
        set(reentry "reentry_${family}")
        add_executable("${reentry}" runtime/avionics/apex11.c runtime/avionics/sil11.c
            runtime/avionics/mission_port11.c runtime/avionics/host/test_reentry11.c)
        target_compile_definitions("${reentry}" PRIVATE P11_HOST=1 "P11_${selector}=1")
        target_include_directories("${reentry}" PRIVATE runtime/avionics)
        target_link_libraries("${reentry}" PRIVATE opentriplex)
        add_test(NAME "${reentry}_prepare" COMMAND "${reentry}" hover cold checked 1 prepare-before)
        add_test(NAME "${reentry}_commit" COMMAND "${reentry}" tilt warm single 2 commit-after)
        add_test(NAME "${reentry}_wait" COMMAND "${reentry}" tilt cold checked 0 wait)
        set(layout "layout_${family}")
        add_executable("${layout}" runtime/avionics/host/layout11.c)
        target_compile_definitions("${layout}" PRIVATE P11_HOST=1 "P11_${selector}=1")
        target_include_directories("${layout}" PRIVATE runtime/avionics)
        target_link_libraries("${layout}" PRIVATE opentriplex)
        add_test(NAME "${layout}" COMMAND "${layout}")
        # Separate checked-start fixture. Reserve the last 3.5 ms of each
        # 4 ms research window by choosing a 0.5 ms release phase.
        set(launch "launch_${family}")
        add_executable("${launch}" runtime/avionics/apex11.c runtime/avionics/sil11.c
            runtime/avionics/epoch11.c runtime/avionics/mission_port11.c
            runtime/avionics/launch11.c runtime/avionics/host/test_launch11.c)
        target_compile_definitions("${launch}" PRIVATE P11_HOST=1 "P11_${selector}=1"
            P11_REVIEW_MAJOR_NS=100000000 P11_REVIEW_PHASE_NS=500000 P11_REVIEW_CLOCK_ERROR_NS=10000)
        target_include_directories("${launch}" PRIVATE runtime/avionics)
        target_link_libraries("${launch}" PRIVATE opentriplex)
        add_test(NAME "${launch}_tilt" COMMAND "${launch}" tilt)
        set_tests_properties("${launch}_tilt" PROPERTIES PASS_REGULAR_EXPRESSION ",5,0,2,2,1,1,17,0,3,3,15,0,0,7095500000")
        add_test(NAME "${launch}_replay" COMMAND "${launch}" stale_input)
        set_tests_properties("${launch}_replay" PROPERTIES PASS_REGULAR_EXPRESSION ",5,0,2,2,1,1,11,5,0,0,1,1,0,7095500000")
        add_test(NAME "${launch}_ambiguous" COMMAND "${launch}" ambiguous)
        set_tests_properties("${launch}_ambiguous" PROPERTIES PASS_REGULAR_EXPRESSION ",3,6,0,2,1,0,0,0,0,0,0,0,0,7095500000")
        set(window "window_${family}")
        add_executable("${window}" runtime/avionics/apex11.c runtime/avionics/sil11.c
            runtime/avionics/epoch11.c runtime/avionics/host/test_window11.c)
        target_compile_definitions("${window}" PRIVATE P11_HOST=1 "P11_${selector}=1")
        target_include_directories("${window}" PRIVATE runtime/avionics)
        target_link_libraries("${window}" PRIVATE opentriplex)
        string(REPEAT "0" 96 empty_journal)
        add_test(NAME "${window}_restart" COMMAND "${window}" --restart 0 "${empty_journal}" 24 0 fresh)
        set_tests_properties("${window}_restart" PROPERTIES PASS_REGULAR_EXPRESSION "^0 1 1 17 0 1 1 0 ")
        add_test(NAME "${window}_checked" COMMAND "${window}" 1 0 0 1400 40 0)
        add_test(NAME "${window}_paused" COMMAND "${window}" 1 0 2200 1400 40 0)
        add_test(NAME "${window}_late" COMMAND "${window}" 1 0 0 3300 210 0)
        add_test(NAME "${window}_shared" COMMAND "${window}" 2 0 2200 1400 40 0)
        set_tests_properties("${window}_checked" PROPERTIES PASS_REGULAR_EXPRESSION ",17,0,4,2,0,2,0,0,0,10")
        set_tests_properties("${window}_paused" PROPERTIES PASS_REGULAR_EXPRESSION ",19,4,2,1,1,1,0,0,1,8")
        set_tests_properties("${window}_late" PROPERTIES PASS_REGULAR_EXPRESSION ",19,7,4,2,0,2,1,8,1,10")
        set_tests_properties("${window}_shared" PROPERTIES PASS_REGULAR_EXPRESSION ",17,0,4,2,0,2,0,12,0,10")
        foreach(spec IN ITEMS "before;1;3;13,3,2,1,1,2,0,0,1,8"
                              "after;1;4;19,7,4,2,0,2,1,8,1,10"
                              "skew;2;2;19,4,2,1,1,1,0,0,1,8"
                              "blind;3;0;17,0,4,2,0,2,0,15,0,10")
            list(GET spec 0 label)
            list(GET spec 1 clock_mode)
            list(GET spec 2 checkpoint)
            list(GET spec 3 expected)
            add_test(NAME "${window}_delay_${label}" COMMAND "${window}" --delay "${clock_mode}" "${checkpoint}" 48241300)
            set_tests_properties("${window}_delay_${label}" PROPERTIES PASS_REGULAR_EXPRESSION ",${expected}")
        endforeach()
        foreach(case IN ITEMS cold warm old_image finish_slow tilt tilt_air tilt_late
                              tilt_supply_late tilt_air_late tilt_height_all tilt_pair
                              tilt_turn tilt_retain tilt_no_exit tilt_checked tilt_checked_pre tilt_checked_post
                              missing_frame missing_point
                              clock_empty_start clock_empty_read clock_empty_prepare
                              clock_empty_finish empty_write_rc empty_direction)
            add_test(NAME "${partition}_${case}" COMMAND "${partition}" "${case}")
        endforeach()
    endforeach()
    file(GLOB tests CONFIGURE_DEPENDS runtime/tests/test_*.c)
    if(NOT tests)
        message(FATAL_ERROR "No runtime tests found")
    endif()
    foreach(source IN LISTS tests)
        get_filename_component(name "${source}" NAME_WE)
        add_executable("${name}" "${source}")
        target_link_libraries("${name}" PRIVATE opentriplex)
        add_test(NAME "${name}" COMMAND "${name}")
    endforeach()
endif()

add_subdirectory(hardware)
add_subdirectory(simulation/continuation)
add_subdirectory(simulation/distributed)
add_executable(triplex_scenario simulation/scenario.c)
target_link_libraries(triplex_scenario PRIVATE ot_bench)
