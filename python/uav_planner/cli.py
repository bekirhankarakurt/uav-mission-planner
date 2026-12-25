"""Command line interface: ``uav-planner plan | survey | benchmark``."""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

from . import (
    PLANNERS,
    Mission,
    PlannerConfig,
    PlannerError,
    EnergyConfig,
    ProfileConfig,
    RrtParams,
    Terrain,
    Zones,
    __version__,
    add_endpoints,
    check_energy_config,
    estimate_energy,
    benchmark_csv,
    benchmark_markdown,
    parse_geojson_area,
    plan_mission,
    plan_survey,
    render_ascii,
    run_benchmark,
    to_geojson,
    to_kml,
    to_mavlink_items_json,
    to_qgc_plan,
    to_wpl,
)


def _numbers(text: str, name: str) -> Tuple[float, ...]:
    try:
        return tuple(float(part) for part in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError(f"--{name}: expected numbers separated by commas") from None


def _floats(text: str, count: int, name: str) -> Tuple[float, ...]:
    values = _numbers(text, name)
    if len(values) != count:
        raise argparse.ArgumentTypeError(f"--{name}: expected {count} comma-separated numbers")
    return values


def _add_mission_options(p: argparse.ArgumentParser) -> None:
    """Options shared by ``plan`` and ``survey``."""
    terrain = p.add_argument_group("terrain")
    terrain.add_argument("--hgt", help="SRTM .hgt tile (file name like N47E008.hgt)")
    terrain.add_argument("--downsample", type=int, default=1, help="keep every Nth sample of an .hgt tile")
    terrain.add_argument("--synthetic", type=int, default=7, metavar="EXP", help="synthetic map of 2^EXP+1 cells")
    terrain.add_argument("--seed", type=int, default=1)
    terrain.add_argument("--cell", type=float, default=30.0, help="synthetic cell size in metres")
    terrain.add_argument("--max-height", type=float, default=1500.0)
    zones = p.add_argument_group("no-fly zones")
    zones.add_argument("--zones", action="append", default=[], help="GeoJSON no-fly zones (repeatable)")
    zones.add_argument("--circle", action="append", default=[], metavar="LAT,LON,R")
    zones.add_argument("--circle-xy", action="append", default=[], metavar="X,Y,R")
    profile = p.add_argument_group("clearance and gradients")
    profile.add_argument("--agl", type=float, default=50.0, help="minimum height above ground (m)")
    profile.add_argument("--margin", type=float, default=0.0, help="stand-off distance around zones (m)")
    profile.add_argument("--max-climb", type=float, default=0.35)
    profile.add_argument("--max-descent", type=float, default=0.35)
    phases = p.add_argument_group("takeoff and landing")
    phases.add_argument("--takeoff", action="store_true", help="start with a takeoff item")
    phases.add_argument(
        "--end", choices=("none", "land", "rtl"), default="none", help="land at the last waypoint or return to launch"
    )
    energy = p.add_argument_group("energy estimate")
    energy.add_argument("--airspeed", type=float, metavar="M/S", help="enable the wind and battery energy estimate")
    energy.add_argument("--wind", metavar="SPEED,FROMDEG", help="constant wind, meteorological from-direction")
    energy.add_argument("--climb-rate", type=float, metavar="M/S", help="climb rate (3)")
    energy.add_argument("--descent-rate", type=float, metavar="M/S", help="descent rate (2)")
    energy.add_argument("--power", type=float, metavar="W", help="cruise electrical power")
    energy.add_argument("--climb-power", type=float, metavar="W", help="climb power (defaults to --power)")
    energy.add_argument("--descent-power", type=float, metavar="W", help="descent power (defaults to --power)")
    energy.add_argument("--battery-wh", type=float, metavar="WH", help="pack energy, needs --power")
    energy.add_argument("--reserve", type=float, metavar="PCT", help="unused battery share, percent (20)")
    out = p.add_argument_group("output")
    out.add_argument("--out-wpl")
    out.add_argument("--out-plan")
    out.add_argument("--out-geojson")
    out.add_argument("--out-kml")
    out.add_argument("--out-items")
    out.add_argument("--ascii", action="store_true", help="print an ASCII map")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="uav-planner", description="Terrain-aware UAV mission planner.")
    parser.add_argument("--version", action="version", version=f"uav-planner {__version__}")
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("plan", help="plan a mission and export it")
    _add_mission_options(p)
    ends = p.add_argument_group("endpoints")
    ends.add_argument("--start", metavar="LAT,LON")
    ends.add_argument("--goal", metavar="LAT,LON")
    ends.add_argument("--start-xy", metavar="X,Y")
    ends.add_argument("--goal-xy", metavar="X,Y")
    planning = p.add_argument_group("planning")
    planning.add_argument("--planner", choices=PLANNERS, default="thetastar")
    planning.add_argument("--rrt-iterations", type=int, default=3000)
    planning.add_argument("--smooth", action="store_true", help="shortcut the path with line-of-sight checks")
    out = p.add_argument_group("plot")
    out.add_argument("--plot", metavar="IMAGE", help="save a matplotlib figure (needs the 'plot' extra)")
    out.add_argument("--show", action="store_true", help="open an interactive matplotlib window")

    v = sub.add_parser("survey", help="cover a polygon with parallel lines and export the mission")
    _add_mission_options(v)
    area = v.add_argument_group("survey", "exactly one of --area, --polygon and --polygon-xy is needed")
    area.add_argument("--area", action="append", default=[], metavar="FILE", help="GeoJSON file with one polygon")
    area.add_argument("--polygon", action="append", default=[], metavar="LAT,LON,...", help="polygon corners")
    area.add_argument("--polygon-xy", action="append", default=[], metavar="X,Y,...", help="same, in map metres")
    area.add_argument("--spacing", type=float, required=True, help="largest distance between lines (m)")
    area.add_argument("--heading", type=float, default=0.0, help="compass direction of the lines (degrees)")
    area.add_argument("--max-alt", type=float, default=0.0, help="MSL ceiling (m), 0 for none")

    b = sub.add_parser("benchmark", help="compare A*, Theta* and RRT* on seeded synthetic maps")
    b.add_argument("--maps", type=int, default=10)
    b.add_argument("--size", type=int, default=7, metavar="EXP")
    b.add_argument("--seed", type=int, default=1)
    b.add_argument("--rrt-iterations", type=int, default=3000)
    b.add_argument("--csv", action="store_true")
    return parser


def _load_terrain(args: argparse.Namespace) -> Terrain:
    if args.hgt:
        terrain = Terrain.from_hgt(args.hgt)
        return terrain.downsample(args.downsample) if args.downsample > 1 else terrain
    return Terrain.synthetic(exponent=args.synthetic, seed=args.seed, cell_m=args.cell, max_height_m=args.max_height)


def _point(terrain: Terrain, geo: Optional[str], xy: Optional[str], fraction: float, name: str):
    if geo:
        lat, lon = _floats(geo, 2, name)
        return terrain.to_xy(lat, lon)
    if xy:
        x, y = _floats(xy, 2, f"{name}-xy")
        return (x, y)
    return (fraction * terrain.width_m, fraction * terrain.height_m)


def _write(path: str, text: str) -> None:
    Path(path).write_text(text, encoding="utf-8")


def _load_zones(args: argparse.Namespace, terrain: Terrain) -> Zones:
    zones = Zones()
    for name in args.zones:
        extra = Zones.from_geojson(Path(name).read_text(encoding="utf-8"), terrain)
        for x, y, r in extra.circles:
            zones.add_circle_xy(x, y, r)
        for pts in extra.polygons:
            zones.add_polygon_xy(pts)
    for text in args.circle:
        lat, lon, r = _floats(text, 3, "circle")
        zones.add_circle(terrain, lat, lon, r)
    for text in args.circle_xy:
        x, y, r = _floats(text, 3, "circle-xy")
        zones.add_circle_xy(x, y, r)
    return zones


_ENERGY_OPTIONS = (
    "wind",
    "climb_rate",
    "descent_rate",
    "power",
    "climb_power",
    "descent_power",
    "battery_wh",
    "reserve",
)


def _energy_requested(args: argparse.Namespace) -> bool:
    if args.airspeed is not None:
        if args.battery_wh is not None and args.power is None:
            raise argparse.ArgumentTypeError("--battery-wh needs --power")
        if args.power is None:
            raise argparse.ArgumentTypeError("--airspeed needs --power")
        return True
    for name in _ENERGY_OPTIONS:
        if getattr(args, name) is not None:
            raise argparse.ArgumentTypeError(f"--{name.replace('_', '-')} needs --airspeed")
    return False


def _energy_config(args: argparse.Namespace) -> EnergyConfig:
    wind_speed = 0.0
    wind_from = 0.0
    if args.wind:
        wind_speed, wind_from = _floats(args.wind, 2, "wind")
    cfg = EnergyConfig(
        airspeed_mps=args.airspeed,
        climb_rate_mps=3.0 if args.climb_rate is None else args.climb_rate,
        descent_rate_mps=2.0 if args.descent_rate is None else args.descent_rate,
        wind_speed_mps=wind_speed,
        wind_from_deg=wind_from,
        cruise_power_w=args.power,
        climb_power_w=0.0 if args.climb_power is None else args.climb_power,
        descent_power_w=0.0 if args.descent_power is None else args.descent_power,
        battery_wh=0.0 if args.battery_wh is None else args.battery_wh,
        reserve_fraction=(20.0 if args.reserve is None else args.reserve) / 100.0,
    )
    check_energy_config(cfg)
    return cfg


def _report_energy(args: argparse.Namespace, mission: Mission, terrain: Terrain, return_alt_m: float) -> bool:
    if not _energy_requested(args):
        return True
    est = estimate_energy(mission, terrain, _energy_config(args), return_alt_m)
    if not est.flyable:
        print(f"energy:   not flyable: {est.message}; nothing exported")
        return False
    total = int(round(est.time_s))
    print(
        f"energy:   {total // 60}:{total % 60:02d}, {est.distance_m:.1f} m, "
        f"ground speed {est.min_ground_speed_mps:.1f}..{est.max_ground_speed_mps:.1f} m/s, {est.energy_wh:.1f} Wh"
    )
    if args.battery_wh is not None:
        print(f"battery:  {est.remaining_percent:.1f}% remaining, usable {est.usable_wh:.1f} Wh")
        if not est.fits:
            print(
                f"battery:  mission needs {est.energy_wh:.1f} Wh, usable {est.usable_wh:.1f} Wh "
                f"(exceeded at item {est.exceed_item}); nothing exported"
            )
            return False
    return True


def _apply_endpoints(
    args: argparse.Namespace, mission: Mission, terrain: Terrain, zones: Zones, profile: ProfileConfig
) -> Tuple[bool, float]:
    """Add the takeoff and end items and report the return leg. False when it cannot be flown."""
    res = add_endpoints(
        mission,
        terrain,
        zones,
        takeoff=args.takeoff,
        end=args.end,
        zone_margin_m=args.margin,
        profile_config=profile,
    )
    if not res.return_clear:
        print("return:   the straight line back to launch touches a no-fly zone; nothing exported")
        return False, res.return_alt_m
    if not res.within_ceiling:
        print("return:   the way back to launch exceeds the altitude ceiling; nothing exported")
        return False, res.return_alt_m
    if args.end == "rtl":
        height = math.ceil(res.return_alt_m - mission.home_alt)
        print(f"return:   set the autopilot return altitude to at least {height} m above home")
    return True, res.return_alt_m


def _write_exports(args: argparse.Namespace, mission: Mission, terrain: Terrain, zones: Zones) -> None:
    if args.out_wpl:
        _write(args.out_wpl, to_wpl(mission))
    if args.out_plan:
        _write(args.out_plan, to_qgc_plan(mission, terrain, zones))
    if args.out_geojson:
        _write(args.out_geojson, to_geojson(mission, terrain, zones))
    if args.out_kml:
        _write(args.out_kml, to_kml(mission, terrain, zones))
    if args.out_items:
        _write(args.out_items, to_mavlink_items_json(mission))


def _cmd_plan(args: argparse.Namespace) -> int:
    _energy_requested(args)
    terrain = _load_terrain(args)
    zones = _load_zones(args, terrain)
    start = _point(terrain, args.start, args.start_xy, 0.08, "start")
    goal = _point(terrain, args.goal, args.goal_xy, 0.92, "goal")
    profile = ProfileConfig(
        agl_m=args.agl, max_climb_gradient=args.max_climb, max_descent_gradient=args.max_descent
    )
    mp = plan_mission(
        terrain,
        zones,
        start,
        goal,
        planner=args.planner,
        planner_config=PlannerConfig(zone_margin_m=args.margin),
        profile_config=profile,
        rrt=RrtParams(max_iterations=args.rrt_iterations, seed=args.seed),
        smooth=args.smooth,
    )
    res = mp.result
    print(
        f"terrain:  {terrain.cols}x{terrain.rows} cells, {terrain.cell_x:.1f} m spacing, "
        f"elevation {terrain.min_elevation:.1f}..{terrain.max_elevation:.1f} m"
    )
    print(f"planner:  {res.planner}{' + smoothing' if args.smooth else ''}")
    if not res.found:
        print(f"status:   no path ({res.message})")
        return 1
    print("status:   path found")
    print(f"path:     {len(mp.path)} vertices, {res.length_m:.1f} m horizontal")
    print(f"cost:     {res.cost:.1f}")
    print(f"runtime:  {res.runtime_ms:.2f} ms, {res.nodes} nodes")
    print(
        f"altitude: min AGL {mp.min_agl:.2f} m, max climb gradient {mp.max_climb:.2f}, "
        f"max descent gradient {mp.max_descent:.2f}, {len(mp.mission.items)} waypoints"
    )

    ok, return_alt_m = _apply_endpoints(args, mp.mission, terrain, zones, profile)
    if not ok:
        return 1
    if not _report_energy(args, mp.mission, terrain, return_alt_m):
        return 1
    _write_exports(args, mp.mission, terrain, zones)
    if args.ascii:
        print()
        print(render_ascii(terrain, zones, mp.path, start, goal), end="")
    if args.plot or args.show:
        from .viz import plot_mission

        plot_mission(terrain, zones, mp, start=start, goal=goal, save=args.plot, show=args.show)
    return 0


def _survey_polygon(args: argparse.Namespace, terrain: Terrain) -> List[Tuple[float, float]]:
    if len(args.area) + len(args.polygon) + len(args.polygon_xy) != 1:
        raise argparse.ArgumentTypeError("survey needs exactly one of --area, --polygon and --polygon-xy")
    if args.area:
        corners = parse_geojson_area(Path(args.area[0]).read_text(encoding="utf-8"))
        return [terrain.to_xy(lat, lon) for lat, lon in corners]
    name = "polygon" if args.polygon else "polygon-xy"
    values = _numbers((args.polygon or args.polygon_xy)[0], name)
    if len(values) % 2:
        raise argparse.ArgumentTypeError(f"--{name}: expected pairs of comma-separated numbers")
    pairs = list(zip(values[::2], values[1::2]))
    return [terrain.to_xy(lat, lon) for lat, lon in pairs] if args.polygon else pairs


def _cmd_survey(args: argparse.Namespace) -> int:
    _energy_requested(args)
    terrain = _load_terrain(args)
    zones = _load_zones(args, terrain)
    profile = ProfileConfig(
        agl_m=args.agl,
        max_climb_gradient=args.max_climb,
        max_descent_gradient=args.max_descent,
        max_altitude_m=args.max_alt,
    )
    sp = plan_survey(
        terrain,
        zones,
        _survey_polygon(args, terrain),
        spacing_m=args.spacing,
        heading_deg=args.heading,
        zone_margin_m=args.margin,
        profile_config=profile,
    )
    print(
        f"survey:   {sp.lines} lines, {args.spacing:.1f} m spacing, heading {args.heading:.1f} deg, "
        f"{sp.length_m:.1f} m horizontal"
    )
    if args.ascii:
        print(render_ascii(terrain, zones, sp.path, sp.path[0], sp.path[-1]), end="")
    if sp.conflicts:
        print(
            f"status:   conflict, {len(sp.conflicts)} of {len(sp.path) - 1} legs touch a no-fly zone; "
            "nothing exported"
        )
        for leg in sp.conflicts:
            (lat0, lon0), (lat1, lon1) = (terrain.to_latlon(*p) for p in sp.path[leg : leg + 2])
            print(f"  leg {leg + 1}: {lat0:.6f},{lon0:.6f} -> {lat1:.6f},{lon1:.6f}")
        return 1
    if not sp.ok:
        print("status:   the profile exceeds the altitude ceiling; nothing exported")
        return 1
    print("status:   ok")
    print(f"altitude: min AGL {sp.min_agl:.2f} m, {len(sp.mission.items)} waypoints")
    ok, return_alt_m = _apply_endpoints(args, sp.mission, terrain, zones, profile)
    if not ok:
        return 1
    if not _report_energy(args, sp.mission, terrain, return_alt_m):
        return 1
    _write_exports(args, sp.mission, terrain, zones)
    return 0


def _cmd_benchmark(args: argparse.Namespace) -> int:
    rows = run_benchmark(maps=args.maps, exponent=args.size, seed=args.seed, rrt_iterations=args.rrt_iterations)
    if args.csv:
        print(benchmark_csv(rows), end="")
    else:
        side = 2**args.size + 1
        print(f"Benchmark: {args.maps} maps, {side}x{side} cells, seed {args.seed}, RRT* {args.rrt_iterations} iterations")
        print()
        print(benchmark_markdown(rows), end="")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.command == "plan":
            return _cmd_plan(args)
        if args.command == "survey":
            return _cmd_survey(args)
        return _cmd_benchmark(args)
    except (PlannerError, OSError, argparse.ArgumentTypeError, ImportError, UnicodeDecodeError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
