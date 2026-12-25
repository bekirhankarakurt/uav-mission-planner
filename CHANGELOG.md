# Changelog

All notable changes to this project are documented in this file. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the project uses
[Semantic Versioning](https://semver.org/).

## [Unreleased]

### Added
- Survey (lawnmower) missions: `uav-plan survey`, `planSurvey` in C++ and `plan_survey` in Python cover a polygon with parallel lines at a given spacing, heading and height above ground. Legs that touch a no-fly zone are reported and nothing is exported.
- `uav-planner survey` in the Python command line, with the same conflict and ceiling behaviour as `uav-plan survey`, and `parse_geojson_area` in Python (`parseGeoJsonArea` in C++).
- Takeoff, landing and return-to-launch items: `--takeoff` and `--end land|rtl` for `plan` and `survey` in both command lines, `addEndpoints` in C++ and `add_endpoints` in Python. The straight way back to launch is checked against no-fly zones and the altitude ceiling, and the lowest safe return altitude is printed.
- Wind and battery energy estimate: `--airspeed` (with `--wind`, rates, power, `--battery-wh` and `--reserve`) on `plan` and `survey` in both command lines, `estimateEnergy` in C++ and `estimate_energy` in Python. The estimate covers takeoff, landing and return to launch, refuses a mission that cannot be flown in the wind or does not fit the usable battery, and writes no files in those cases.

### Fixed
- `uav-plan plan`, `benchmark`, `gen` and `info` reject unknown options with exit code 2. They used to ignore them, so a mistyped no-fly zone option produced a mission without that zone.
- No-fly zones with NaN or infinite coordinates are rejected. They used to be accepted and then never matched.
- `plan` and `benchmark` reject NaN, infinite and negative values for the zone margin, height above ground, cost weights, RRT* step and sampling distance, gradient limits that are not positive and finite, an RRT* goal bias outside 0 to 1, and a NaN ceiling, in C++ and Python. A NaN margin used to switch off every no-fly zone, and a NaN or negative `--max-alt` the ceiling. `--max-alt 0` still means no ceiling.
- QGroundControl `.plan` export tags MSL waypoints (global frame) as absolute altitude mode 2. Mode 1 is height above home, so QGC was adding the home elevation on top of the planned MSL altitude. Relative-frame items stay mode 1, terrain-frame items use mode 4, and a mix of frames sets the plan-wide mode to mixed (0).

## [1.0.0] - 2026-11-05

### Added
- C++17 core library with no external dependencies.
- SRTM `.hgt` loader (1-arc-second and 3-arc-second tiles, big-endian int16) with void filling.
- Seeded diamond-square synthetic terrain generator.
- No-fly zones as circles and polygons, with a GeoJSON parser (Polygon, MultiPolygon, Point with radius).
- Grid A*, Theta* (any-angle) and RRT* (with rewiring) planners that account for terrain and climb cost.
- Path smoothing by greedy shortcutting with line-of-sight checks.
- Terrain-following altitude profile with minimum AGL clearance and climb / descent gradient limits.
- Great-circle (haversine) helpers and local ENU conversion.
- Export to QGroundControl WPL 110, QGroundControl `.plan`, a MAVLink-style mission item list, GeoJSON and KML.
- `uav-plan` command line tool (`plan`, `benchmark`, `gen`, `info`).
- `uav_planner` Python package (pybind11) with a CLI and an optional matplotlib plot.
- Benchmark comparing the three planners on seeded synthetic maps.
- C++ unit tests (CTest), pytest suite, and CI with GCC, Clang, ASan/UBSan and Python jobs.
