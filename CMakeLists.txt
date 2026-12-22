# SPDX-License-Identifier: GPL-3.0-or-later
cmake_minimum_required(VERSION 3.20)
set(OPENTRIPLEX_NAV "24" CACHE STRING "SIL navigation error states (15, 22 or 24)")
set_property(CACHE OPENTRIPLEX_NAV PROPERTY STRINGS 15 22 24)
if(NOT OPENTRIPLEX_NAV MATCHES "^(15|22|24)$")
    message(FATAL_ERROR "OPENTRIPLEX_NAV must be 15, 22 or 24")
endif()
set(ot_rate_default ON)
if(OPENTRIPLEX_NAV STREQUAL "15")
    set(ot_rate_default OFF)
endif()
option(OPENTRIPLEX_RATE_PID "Use the C++20 rate loop with signed allocation feedback" ${ot_rate_default})
option(OPENTRIPLEX_FLIGHT_ONLY "Build just the controller library and sensor-input tests" OFF)
if(OPENTRIPLEX_FLIGHT_ONLY AND NOT OPENTRIPLEX_RATE_PID)
    message(FATAL_ERROR "The flight library requires OPENTRIPLEX_RATE_PID=ON")
endif()
set(OPENTRIPLEX_ZIG "" CACHE FILEPATH "Optional absolute path to Zig (uses zig c++, ar and ranlib)")
if(OPENTRIPLEX_ZIG)
    if(NOT EXISTS "${OPENTRIPLEX_ZIG}")
        message(FATAL_ERROR "Zig executable not found: ${OPENTRIPLEX_ZIG}")
    endif()
    set(CMAKE_CXX_COMPILER "${OPENTRIPLEX_ZIG}")
    set(CMAKE_CXX_COMPILER_ARG1 "c++")
    foreach(lang IN ITEMS CXX)
        # CMake probes the MinGW linker with -Wl,-v. Zig 0.13 rejects
        # that diagnostic option. Keep the ABI probe and compiler checks.
        if(CMAKE_HOST_WIN32 AND NOT CMAKE_USER_MAKE_RULES_OVERRIDE_${lang})
            set(CMAKE_USER_MAKE_RULES_OVERRIDE_${lang} "${CMAKE_BINARY_DIR}/zig-abi-${lang}.cmake")
            file(WRITE "${CMAKE_USER_MAKE_RULES_OVERRIDE_${lang}}"
                "unset(CMAKE_${lang}_VERBOSE_LINK_FLAG)\n")
        endif()
    endforeach()
endif()

project(OpenTriplexFCS LANGUAGES CXX)
include(CTest)
option(OPENTRIPLEX_REPLAY_MATH "Experimental strict binary64 math for tilt SIL replay" OFF)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# Partial aggregates in public C-layout records zero all omitted fields.
add_compile_options(
    -Wall -Wextra -Werror -Wconversion -Wno-missing-field-initializers
    -fno-exceptions -fno-rtti -UNDEBUG -fno-fast-math -ffp-contract=off
)

if(OPENTRIPLEX_ZIG)
    # A Zig installation provides these tools as subcommands.
    foreach(lang IN ITEMS CXX)
        set(CMAKE_${lang}_ARCHIVE_CREATE "\"${OPENTRIPLEX_ZIG}\" ar qc <TARGET> <OBJECTS>")
        set(CMAKE_${lang}_ARCHIVE_APPEND "\"${OPENTRIPLEX_ZIG}\" ar q <TARGET> <OBJECTS>")
        set(CMAKE_${lang}_ARCHIVE_FINISH "\"${OPENTRIPLEX_ZIG}\" ranlib <TARGET>")
    endforeach()
endif()
if(NOT CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang|AppleClang)$" OR MSVC)
    message(FATAL_ERROR "Use GCC, Clang with the GNU driver, or -DOPENTRIPLEX_ZIG=<path>")
endif()

# Host-only SIL. The command-line programs and tests have separate mains.
file(GLOB core_sources CONFIGURE_DEPENDS
    engineering/flight/*.cpp
    engineering/sensors/drivers/*.cpp
    engineering/sensors/frontend/*.cpp
    runtime/src/*.cpp
)
if(OPENTRIPLEX_RATE_PID)
    # One implementation of the laws and voter for standalone consumers
    # and the SIL. No simulated peripherals or plant objects in this archive.
    include(engineering/control/FlightSources.cmake)
    list(TRANSFORM flight_sources PREPEND "${CMAKE_CURRENT_SOURCE_DIR}/")
    list(REMOVE_ITEM core_sources ${flight_sources})
    add_library(opentriplex_flight STATIC ${flight_sources})
    add_library(OpenTriplex::Flight ALIAS opentriplex_flight)
    target_compile_features(opentriplex_flight PUBLIC cxx_std_20)
    set_target_properties(opentriplex_flight PROPERTIES EXPORT_NAME Flight)
    target_compile_definitions(opentriplex_flight PUBLIC OT_RATE_PID=1
                               PRIVATE OT_NAV_DIM=${OPENTRIPLEX_NAV})
    if(OPENTRIPLEX_REPLAY_MATH)
        target_compile_definitions(opentriplex_flight PRIVATE OTF11_REPLAY_MATH=1)
    endif()
    target_include_directories(opentriplex_flight PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/runtime/include>"
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/engineering/control>"
        "$<INSTALL_INTERFACE:include/opentriplex>"
        PRIVATE engineering/sensors/include engineering/navigation engineering/flight)
    target_link_libraries(opentriplex_flight PUBLIC m)
    install(TARGETS opentriplex_flight EXPORT FlightTargets
            ARCHIVE DESTINATION lib COMPONENT Flight)
    install(FILES runtime/include/pilot11.h runtime/include/flight11.h runtime/include/control10.h
            runtime/include/vote11.h engineering/control/wing.h engineering/control/rate.h
            engineering/control/route.h engineering/control/modes.h engineering/control/FlightController.hpp
            engineering/control/FlightInputs.hpp engineering/control/AirDataMonitor.hpp
            engineering/control/RecoveryController.hpp
            engineering/control/ActuatorResponse.hpp engineering/control/DynamicRecovery.hpp
            engineering/control/RateRecovery.hpp
            engineering/control/FaultIsolation.hpp engineering/control/EmergencyCruise.hpp
            engineering/control/TerminalRecovery.hpp engineering/control/ThermalNetwork.hpp
            engineering/control/LiftAssist.hpp
            engineering/control/HighVoltage.hpp engineering/control/LaneWindow.hpp
            engineering/control/RecoveryGuard.hpp
            engineering/control/FlightEnvelope.hpp
            engineering/control/PowerBudget.hpp engineering/control/CruiseReview.hpp
            engineering/control/PowerEnvelope.hpp
            engineering/control/AirPathPower.hpp engineering/control/ClimbPower.hpp
            engineering/control/slip.h engineering/control/SlipDamper.hpp
            engineering/control/RotorSupport.hpp engineering/control/RotorDirector.hpp
            engineering/control/FinalApproach.hpp engineering/control/WindTriangle.hpp
            engineering/control/wind_trend.h engineering/control/WindTrend.hpp
            engineering/control/WindKinematics.hpp
            engineering/control/attitude_profile.h engineering/control/AttitudeProfile.hpp
            engineering/control/rate_schedule.h engineering/control/RateSchedule.hpp
            engineering/control/Departure.hpp engineering/control/TrackCapture.hpp
            engineering/control/RollBudget.hpp engineering/control/TurnWind.hpp
            engineering/control/SpeedChange.hpp
            engineering/control/TurnSchedule.hpp
            engineering/control/PropulsionAxes.hpp engineering/control/DirectionalAuthority.hpp
            engineering/control/VectorCollective.hpp engineering/control/VectorSupport.hpp
            engineering/control/TiltReach.hpp engineering/control/ForceWindow.hpp
            engineering/control/ForceFeedback.hpp
            engineering/control/SurfaceReserve.hpp engineering/control/MomentReserve.hpp
            engineering/control/AxisReserve.hpp
            engineering/control/MomentRay.hpp engineering/control/CombinedMoments.hpp
            engineering/control/IntegralBudget.hpp
            engineering/control/SupportBalance.hpp
            engineering/control/EnergyProtection.hpp engineering/control/CorridorProtection.hpp
            engineering/control/VerticalPath.hpp
            engineering/control/Reload.hpp
            engineering/control/TangentBrake.hpp engineering/control/YawReference.hpp
            DESTINATION include/opentriplex COMPONENT Flight)
    if(NOT OPENTRIPLEX_NAV STREQUAL "15")
        # The same sensor drivers and ESKF objects serve the standalone
        # computer and the optional workstation integrations.
        include(engineering/navigation/Computer.cmake)
    endif()
    install(EXPORT FlightTargets FILE OpenTriplexConfig.cmake NAMESPACE OpenTriplex::
            DESTINATION lib/cmake/OpenTriplex COMPONENT Flight)
    install(FILES LICENSE NOTICE.md DESTINATION share/opentriplex COMPONENT Flight)
    if(BUILD_TESTING)
        foreach(name IN ITEMS rate wing wing_load rotor_support route pilot attitude controller
                              modes single_fault dynamic_recovery actuator_response rate_recovery contingency terminal
                              assistance
                              flight_envelope power_budget cruise_review air_data turn_preview rotor_director
                              flow_protection final_approach wind_triangle wind_director power_allocation
                              wind_trend wind_kinematics wind_response wind_release wind_publication
                              attitude_profile attitude_release
                              rate_gains rate_schedule rate_release
                              track_capture energy_protection departure corridor vertical_path reload
                              yaw_reference tangent_brake roll_budget turn_wind speed_change
                              turn_schedule turn_director turn_release turn_vote reference_profile
                              propulsion_axes directional_authority tilt_reach vector_collective
                              vector_support vector_transfer vector_release
                              moment_reserve surface_reserve axis_reserve moment_transfer moment_vote
                              moment_ray integral_budget combined_moments
                              support_balance balance_release
                              command_feedback force_window force_feedback
                              slip_damper power_envelope air_path_power climb_power)
            set(test_name test_${name})
            if(name STREQUAL "rate")
                set(test_name test_rate_pid)
            endif()
            add_executable(${test_name} engineering/control/test_${name}.cpp)
            target_link_libraries(${test_name} PRIVATE opentriplex_flight)
            add_test(NAME ${test_name} COMMAND ${test_name})
            set_tests_properties(${test_name} PROPERTIES LABELS controller)
        endforeach()
        # Independent actuator integration in this test only, never in Flight.
        target_sources(test_rate_recovery PRIVATE runtime/src/tilt_plant11.cpp)
        target_include_directories(test_rate_recovery PRIVATE engineering/navigation engineering/sensors/include)
        target_compile_definitions(test_rate_recovery PRIVATE OT_NAV_DIM=${OPENTRIPLEX_NAV})
        foreach(scenario IN ITEMS cruise faults terminal assisted)
            set(driver recovery_${scenario})
            add_executable(${driver} simulation/recovery/${scenario}.cpp runtime/src/tilt_plant11.cpp)
            target_include_directories(${driver} PRIVATE runtime/src engineering/navigation engineering/sensors/include)
            target_compile_definitions(${driver} PRIVATE OT_NAV_DIM=${OPENTRIPLEX_NAV})
            target_link_libraries(${driver} PRIVATE opentriplex_flight)
            add_test(NAME ${driver} COMMAND ${driver})
            set_tests_properties(${driver} PROPERTIES LABELS controller)
        endforeach()
    endif()
    if(OPENTRIPLEX_FLIGHT_ONLY)
        return()
    endif()
endif()

add_library(opentriplex STATIC ${core_sources})
target_compile_definitions(opentriplex PUBLIC OT_NAV_DIM=${OPENTRIPLEX_NAV})
if(OPENTRIPLEX_RATE_PID)
    target_link_libraries(opentriplex PUBLIC opentriplex_flight)
endif()
message(STATUS "SIL configuration: NAV=${OPENTRIPLEX_NAV}, RATE_PID=${OPENTRIPLEX_RATE_PID}")
if(TARGET opentriplex_computer)
    target_link_libraries(opentriplex PUBLIC opentriplex_computer)
elseif(NOT OPENTRIPLEX_NAV STREQUAL "15")
    target_sources(opentriplex PRIVATE engineering/navigation/eskf.cpp
                                       engineering/navigation/LocalProjection.cpp)
    target_include_directories(opentriplex PUBLIC engineering/navigation)
endif()
target_include_directories(opentriplex PUBLIC
    engineering/flight
    engineering/sensors/include
    runtime/include
)
target_link_libraries(opentriplex PUBLIC m)
if(OPENTRIPLEX_REPLAY_MATH)
    target_compile_definitions(opentriplex PUBLIC OTF11_REPLAY_MATH=1)
endif()

add_executable(triplex_sil runtime/cli.cpp)
target_link_libraries(triplex_sil PRIVATE opentriplex)

add_executable(triplex_nav engineering/navigation/benchmark.cpp)
target_link_libraries(triplex_nav PRIVATE opentriplex)
add_executable(triplex_control engineering/control/benchmark.cpp)
target_link_libraries(triplex_control PRIVATE opentriplex)

add_executable(triplex_schedule runtime/scheduled.cpp)
target_link_libraries(triplex_schedule PRIVATE opentriplex)

add_executable(triplex_common runtime/common.cpp)
target_link_libraries(triplex_common PRIVATE opentriplex)

add_executable(triplex_pad runtime/pad.cpp)
target_link_libraries(triplex_pad PRIVATE opentriplex)

add_executable(triplex_outages runtime/outages.cpp)
target_link_libraries(triplex_outages PRIVATE opentriplex)

add_executable(triplex_tilt runtime/tilt.cpp runtime/avionics/host/trajectory11.cpp)
target_link_libraries(triplex_tilt PRIVATE opentriplex)

if(BUILD_TESTING)
    if(OPENTRIPLEX_RATE_PID)
        add_executable(test_managed11 engineering/control/test_managed11.cpp)
        target_include_directories(test_managed11 PRIVATE runtime/src)
        target_link_libraries(test_managed11 PRIVATE opentriplex)
        add_test(NAME test_managed11 COMMAND test_managed11)
        add_test(NAME managed_conversion COMMAND triplex_tilt nominal --managed
                 --wing-climb 6 --turn 20 --wind-e 3 --summary)
        set_tests_properties(managed_conversion PROPERTIES
            PASS_REGULAR_EXPRESSION "WING accepted_frames=[1-9][0-9]* requested_return=0 last_mode=rotor"
            FAIL_REGULAR_EXPRESSION "outcome=(STOP|MISS|ABORT)")
    endif()
    add_test(NAME triplex_nav COMMAND triplex_nav)
    add_test(NAME triplex_control COMMAND triplex_control)
    if(NOT OPENTRIPLEX_NAV STREQUAL "15")
        add_executable(test_recovery engineering/control/test_recovery.cpp)
        target_link_libraries(test_recovery PRIVATE opentriplex)
        add_test(NAME test_recovery COMMAND test_recovery)
    endif()
    if(NOT OPENTRIPLEX_NAV STREQUAL "15")
        foreach(name IN ITEMS test_eskf test_frontend)
            add_executable(${name} engineering/navigation/${name}.cpp)
            target_link_libraries(${name} PRIVATE opentriplex)
            add_test(NAME ${name} COMMAND ${name})
        endforeach()
    endif()
    add_test(NAME triplex_schedule COMMAND triplex_schedule)
    foreach(family IN ITEMS vxworks653 integrity178)
        string(TOUPPER "${family}" selector)
        set(partition "host_${family}")
        add_executable("${partition}" runtime/avionics/apex11.cpp
            runtime/avionics/sil11.cpp runtime/avionics/mission_port11.cpp
            runtime/avionics/host/test_partition11.cpp runtime/avionics/host/stats11.cpp
            runtime/avionics/host/trajectory11.cpp)
        target_compile_definitions("${partition}" PRIVATE P11_HOST=1 "P11_${selector}=1")
        target_include_directories("${partition}" PRIVATE runtime/avionics)
        target_link_libraries("${partition}" PRIVATE opentriplex)
        set(reentry "reentry_${family}")
        add_executable("${reentry}" runtime/avionics/apex11.cpp runtime/avionics/sil11.cpp
            runtime/avionics/mission_port11.cpp runtime/avionics/host/test_reentry11.cpp)
        target_compile_definitions("${reentry}" PRIVATE P11_HOST=1 "P11_${selector}=1")
        target_include_directories("${reentry}" PRIVATE runtime/avionics)
        target_link_libraries("${reentry}" PRIVATE opentriplex)
        add_test(NAME "${reentry}_prepare" COMMAND "${reentry}" hover cold checked 1 prepare-before)
        add_test(NAME "${reentry}_commit" COMMAND "${reentry}" tilt warm single 2 commit-after)
        add_test(NAME "${reentry}_wait" COMMAND "${reentry}" tilt cold checked 0 wait)
        set(layout "layout_${family}")
        add_executable("${layout}" runtime/avionics/host/layout11.cpp)
        target_compile_definitions("${layout}" PRIVATE P11_HOST=1 "P11_${selector}=1")
        target_include_directories("${layout}" PRIVATE runtime/avionics)
        target_link_libraries("${layout}" PRIVATE opentriplex)
        add_test(NAME "${layout}" COMMAND "${layout}")
        # Separate checked-start fixture. Reserve the last 3.5 ms of each
        # 4 ms research window by choosing a 0.5 ms release phase.
        set(launch "launch_${family}")
        add_executable("${launch}" runtime/avionics/apex11.cpp runtime/avionics/sil11.cpp
            runtime/avionics/epoch11.cpp runtime/avionics/mission_port11.cpp
            runtime/avionics/launch11.cpp runtime/avionics/host/test_launch11.cpp)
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
        add_executable("${window}" runtime/avionics/apex11.cpp runtime/avionics/sil11.cpp
            runtime/avionics/epoch11.cpp runtime/avionics/host/test_window11.cpp)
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
    file(GLOB tests CONFIGURE_DEPENDS runtime/tests/test_*.cpp)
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
add_executable(triplex_scenario simulation/scenario.cpp)
target_link_libraries(triplex_scenario PRIVATE ot_bench)
