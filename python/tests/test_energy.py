import pytest

import uav_planner as up
from uav_planner import cli


def _flat():
    return up.Terrain.from_rows([[100.0] * 11 for _ in range(11)], cell_m=100.0)


def _northbound(terrain):
    home = terrain.to_latlon(0.0, 0.0)
    north = terrain.to_latlon(0.0, 500.0)
    mission = up.Mission()
    mission.home_lat, mission.home_lon = home
    mission.home_alt = 100.0
    a = up.MissionItem()
    a.lat, a.lon, a.alt = home[0], home[1], 150.0
    b = up.MissionItem()
    b.lat, b.lon, b.alt = north[0], north[1], 150.0
    mission.items = [a, b]
    return mission


def _cruise(**extra):
    cfg = dict(airspeed_mps=10.0, climb_rate_mps=5.0, descent_rate_mps=2.0, cruise_power_w=360.0)
    cfg.update(extra)
    return up.EnergyConfig(**cfg)


def test_no_wind_matches_hand_computation():
    terrain = _flat()
    mission = _northbound(terrain)
    est = up.estimate_energy(mission, terrain, _cruise())
    assert est.flyable and est.fits
    assert len(est.legs) == 2
    assert est.legs[0].time_s == pytest.approx(10.0)
    assert est.legs[0].energy_wh == pytest.approx(1.0)
    assert est.legs[1].ground_speed_mps == pytest.approx(10.0)
    assert est.legs[1].time_s == pytest.approx(50.0)
    assert est.energy_wh == pytest.approx(6.0)
    assert est.time_s == pytest.approx(60.0)


def test_headwind_and_too_strong_wind():
    terrain = _flat()
    mission = _northbound(terrain)
    head = up.estimate_energy(mission, terrain, _cruise(wind_speed_mps=4.0, wind_from_deg=0.0))
    assert head.legs[1].ground_speed_mps == pytest.approx(6.0)
    blocked = up.estimate_energy(mission, terrain, _cruise(wind_speed_mps=10.0, wind_from_deg=0.0))
    assert not blocked.flyable and blocked.unflyable_leg == 1


def test_reserve_and_invalid_config():
    terrain = _flat()
    mission = _northbound(terrain)
    est = up.estimate_energy(mission, terrain, _cruise(battery_wh=10.0, reserve_fraction=0.2))
    assert est.fits
    assert est.usable_wh == pytest.approx(8.0)
    assert est.remaining_percent == pytest.approx(40.0)
    over = up.estimate_energy(mission, terrain, _cruise(battery_wh=5.0, reserve_fraction=0.0))
    assert not over.fits and over.exceed_item == 1
    with pytest.raises(up.PlannerError, match="airspeed"):
        up.check_energy_config(up.EnergyConfig(airspeed_mps=0.0, cruise_power_w=100.0))
    with pytest.raises(up.PlannerError, match="reserve"):
        up.check_energy_config(_cruise(reserve_fraction=1.0))


def test_rtl_uses_return_altitude(terrain):
    zones = up.Zones()
    mp = up.plan_mission(terrain, zones, (150.0, 150.0), (1750.0, 1750.0))
    ends = up.add_endpoints(mp.mission, terrain, zones, takeoff=True, end="rtl")
    assert ends.ok
    est = up.estimate_energy(mp.mission, terrain, _cruise(cruise_power_w=400.0, airspeed_mps=12.0), ends.return_alt_m)
    assert est.flyable
    assert est.legs[-1].item_index == len(mp.mission.items) - 1
    assert est.time_s > 0.0 and est.energy_wh > 0.0


def test_cli_prints_energy_and_refuses_a_short_battery(tmp_path, capsys):
    target = tmp_path / "mission.plan"
    args = ["plan", "--synthetic", "6", "--seed", "3", "--airspeed", "12", "--power", "400", "--out-plan", str(target)]
    assert cli.main(args) == 0
    assert "energy:" in capsys.readouterr().out
    assert target.exists()

    target.unlink()
    short = [*args, "--battery-wh", "0.01"]
    assert cli.main(short) == 1
    out = capsys.readouterr().out
    assert "nothing exported" in out
    assert not target.exists()


def test_cli_energy_options_need_airspeed(capsys):
    assert cli.main(["plan", "--synthetic", "5", "--power", "400"]) == 2
    assert "--power needs --airspeed" in capsys.readouterr().err
    assert cli.main(["plan", "--synthetic", "5", "--airspeed", "12", "--battery-wh", "80"]) == 2
    assert "--battery-wh needs --power" in capsys.readouterr().err


def test_cli_unflyable_wind_exports_nothing(tmp_path, capsys):
    target = tmp_path / "mission.plan"
    rc = cli.main([
        "plan", "--synthetic", "6", "--seed", "3", "--airspeed", "8", "--power", "400",
        "--wind", "20,0", "--out-plan", str(target),
    ])
    assert rc == 1
    assert "not flyable" in capsys.readouterr().out
    assert not target.exists()


def test_cli_survey_energy(capsys):
    rc = cli.main([
        "survey", "--synthetic", "6", "--seed", "3", "--polygon-xy", "300,300,1300,300,1300,900,300,900",
        "--spacing", "200", "--airspeed", "12", "--power", "400", "--wind", "2,90",
    ])
    assert rc == 0
    assert "energy:" in capsys.readouterr().out
