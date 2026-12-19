# SPDX-License-Identifier: GPL-3.0-or-later
# Authoritative implementation source lists for the two standalone host libraries.
# tools/source_count.py reads these same paths. Keep one source per line.
set(flight_sources
    runtime/src/collective11.cpp
    runtime/src/control10.cpp
    runtime/src/hover11.cpp
    runtime/src/pilot11.cpp
    runtime/src/publication11.cpp
    runtime/src/supply11.cpp
    runtime/src/tilt_alloc11.cpp
    runtime/src/tilt_law11.cpp
    runtime/src/tilt_recheck11.cpp
    runtime/src/vote11.cpp
    engineering/control/rate.cpp
    engineering/control/track.cpp
    engineering/control/attitude.cpp
    engineering/control/FlightController.cpp
    engineering/control/plan.cpp
    engineering/control/route.cpp
    engineering/control/FixedWingModes.cpp
    engineering/control/conversion.cpp
    engineering/control/energy.cpp
)
set(computer_sources
    engineering/sensors/drivers/bmp280.cpp
    engineering/sensors/drivers/icm42688p.cpp
    engineering/sensors/drivers/lis3mdl.cpp
    engineering/sensors/drivers/ms4525do.cpp
    engineering/sensors/drivers/ubx_nav.cpp
    engineering/sensors/frontend/calibration.cpp
    engineering/navigation/SensorAcquisition.cpp
    engineering/navigation/eskf.cpp
    engineering/navigation/NavigationLane.cpp
    engineering/navigation/FlightComputer.cpp
)
