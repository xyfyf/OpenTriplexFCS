# SPDX-License-Identifier: GPL-3.0-or-later
# Offline bench only. None of the candidate modules has physical I/O.
add_library(ot_bench STATIC logic/guard12.cpp sil/transport12.cpp sil/bench12.cpp sil/cases12.cpp)
target_include_directories(ot_bench PUBLIC logic sil)
target_link_libraries(ot_bench PUBLIC opentriplex)
add_executable(triplex_bench sil/main12.cpp ../runtime/avionics/host/trajectory11.cpp)
target_include_directories(triplex_bench PRIVATE ../runtime/avionics/host)
target_link_libraries(triplex_bench PRIVATE ot_bench)
set_target_properties(triplex_bench PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

add_executable(triplex_wire analysis/wire12.cpp)
target_link_libraries(triplex_wire PRIVATE ot_bench)
set_target_properties(triplex_wire PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

if(BUILD_TESTING)
    add_test(NAME wire_delivery COMMAND triplex_wire)
    foreach(program IN ITEMS test_guard12 test_clock12 test_transport12 test_bench12)
        add_executable("${program}" "test/${program}.cpp")
        target_link_libraries("${program}" PRIVATE ot_bench)
        add_test(NAME "${program}" COMMAND "${program}")
    endforeach()
endif()

if(BUILD_TESTING)
    foreach(family IN ITEMS vxworks653 integrity178)
        string(TOUPPER "${family}" selector)
        set(program "bench_${family}")
        add_executable("${program}" partition/host12.cpp partition/app12.cpp
            ../runtime/avionics/apex11.cpp ../runtime/avionics/epoch11.cpp ../runtime/avionics/launch11.cpp
            ../runtime/avionics/mission_port11.cpp ../runtime/avionics/sil11.cpp
            ../runtime/avionics/host/trajectory11.cpp)
        target_compile_definitions("${program}" PRIVATE P11_HOST=1 "P11_${selector}=1" P11_ENABLE_BENCH12=1
            P11_REVIEW_MAJOR_NS=100000000 P11_REVIEW_PHASE_NS=500000 P11_REVIEW_CLOCK_ERROR_NS=10000)
        target_include_directories("${program}" PRIVATE partition)
        target_include_directories("${program}" PRIVATE ../runtime/avionics ../runtime/avionics/host)
        target_link_libraries("${program}" PRIVATE ot_bench)
        set_target_properties("${program}" PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
        foreach(case IN ITEMS nominal alternate power blind)
            add_test(NAME "bench12_${family}_${case}" COMMAND "${program}" "${case}" --frames 512)
        endforeach()
        add_test(NAME "bench12_${family}_warm" COMMAND "${program}" alternate --frames 512 --warm)
        set_tests_properties("bench12_${family}_warm" PROPERTIES PASS_REGULAR_EXPRESSION ",OK,OK,2,")
    endforeach()
    find_package(Python3 3.10 QUIET COMPONENTS Interpreter)
    if(Python3_Interpreter_FOUND)
        add_test(NAME bench12_partition_prefixes COMMAND "${Python3_EXECUTABLE}" -B
            "${CMAKE_CURRENT_SOURCE_DIR}/test/campaign.py" "$<TARGET_FILE_DIR:triplex_bench>"
            --injections-only)
    endif()
endif()
