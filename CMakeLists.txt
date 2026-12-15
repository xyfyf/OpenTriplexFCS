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

# Host-only SIL. The two command-line programs and tests have separate mains.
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

add_executable(triplex_sil runtime/cli.c)
target_link_libraries(triplex_sil PRIVATE opentriplex)

add_executable(triplex_schedule runtime/scheduled.c)
target_link_libraries(triplex_schedule PRIVATE opentriplex)

if(BUILD_TESTING)
    add_test(NAME triplex_schedule COMMAND triplex_schedule)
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
