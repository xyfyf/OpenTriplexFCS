# SPDX-License-Identifier: GPL-3.0-or-later
list(TRANSFORM computer_sources PREPEND "${CMAKE_CURRENT_SOURCE_DIR}/")
list(REMOVE_ITEM core_sources ${computer_sources})
add_library(opentriplex_computer STATIC ${computer_sources})
add_library(OpenTriplex::Computer ALIAS opentriplex_computer)
set_target_properties(opentriplex_computer PROPERTIES EXPORT_NAME Computer)
target_include_directories(opentriplex_computer PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/engineering/navigation>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/engineering/sensors/include>"
    "$<INSTALL_INTERFACE:include/opentriplex>")
target_compile_definitions(opentriplex_computer PUBLIC OT_NAV_DIM=${OPENTRIPLEX_NAV})
target_link_libraries(opentriplex_computer PUBLIC opentriplex_flight)
install(TARGETS opentriplex_computer EXPORT FlightTargets ARCHIVE DESTINATION lib COMPONENT Flight)
install(FILES
    engineering/navigation/FlightComputer.hpp engineering/navigation/NavigationLane.hpp
    engineering/navigation/ActuatorMonitor.hpp engineering/navigation/FlightExecutive.hpp
    engineering/navigation/ActuatorLink.hpp
    engineering/navigation/SensorAcquisition.hpp engineering/navigation/eskf.h
    engineering/navigation/InertialSampler.hpp
    engineering/navigation/AirDataComputer.hpp
    engineering/navigation/LocalProjection.hpp
    engineering/sensors/include/nav15.h engineering/sensors/include/sensors.h
    engineering/sensors/include/EnvironmentSensors.hpp
    engineering/sensors/include/fcc.h
    DESTINATION include/opentriplex COMPONENT Flight)
if(BUILD_TESTING)
    foreach(name IN ITEMS acquisition air_computer environment navigation_lane computer
                          actuator_monitor actuator_link executive projection inertial_sampler
                          power_release guidance_review)
        add_executable(test_${name} engineering/navigation/test_${name}.cpp)
        target_link_libraries(test_${name} PRIVATE opentriplex_computer)
        add_test(NAME test_${name} COMMAND test_${name})
        set_tests_properties(test_${name} PROPERTIES LABELS controller)
    endforeach()
    target_sources(test_acquisition PRIVATE engineering/tests/device_model.cpp)
    target_include_directories(test_acquisition PRIVATE engineering/tests)
endif()
