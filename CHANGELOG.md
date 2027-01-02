# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Changed

- **Breaking**: the headers are in the folders that all drivers have: `flight_base_hardware.hpp`, `light_base_hardware.hpp`, `battery_base_hardware.hpp` are in `srf_drone_swarm/hardware/`. Classes are unchanged.
- **Breaking**: one pattern for the names of all drivers: `FlightDevice` → `FlightBaseHardware`, `LightDevice` → `LightBaseHardware`, `BatteryDevice` → `BatteryBaseHardware`, `MavlinkFlight` → `MavlinkFlightHardware`, `MavlinkBattery` → `MavlinkBatteryHardware`, `SimulatedFlight` → `SimulatedFlightHardware`, `SimulatedLight` → `SimulatedLightHardware`, `SimulatedBattery` → `SimulatedBatteryHardware`, and their files likewise (`..._hardware`, `..._sensor`).

### Added

- **Breaking**: `FlightBaseHardware::flying()`: whether the motors run.
- `Plan`, `Flight`, `assign` and `preview`, `SwarmLeaderNode`, `SwarmMemberNode`, and the device interfaces `FlightDevice`, `LightDevice`, `BatteryDevice`, moved out of [srf-examples](https://github.com/dooboostore-robotics/srf-examples) `tests/swarm`.
- Each drone holds the plan and flies it by itself. Without its leader it goes on for `Plan::alone` seconds (10); then it stops, and the others stop at the same moment of the plan.
- A drone that hears nothing assumes that the others are where the plan puts them.

### Fixed

- A stop (`freeze`) is taken when some of its drones are silent, unknown, named twice or outside the fence. Before, one silent drone made the leader refuse the whole stop, and nobody stopped.
- A drone stops where it is when it hears the stop. Before, it flew to the place where the leader had last seen it: back through the drones that stood already, up from the ground after a new start, or anywhere when its GPS had jumped. A drone whose motors are off is not told to move at all.
- An order also wins over a plan of a leader whose clock is ahead. Before, the leader said "taken" and the drones did not listen.
- Places and leader messages that a blocked radio delivers late count as old: they carry the time when they were measured. Before, a leader could take a place from two seconds ago for the current one and stop the show.
- An older order that was paused and goes on again no longer takes drones back from a newer order.
- One leader at a time decides when a flight stops and goes on: the one that changed the plan last, or another one when that is silent for 1 s. Before, two leaders wrote over each other and their drones ended up metres apart in the plan.
- Closing a leader or a drone no longer crashes when a message arrives at that moment.
