import json

import pytest

import uav_planner as up
from uav_planner import cli

RTL = ["plan", "--synthetic", "6", "--seed", "3", "--start-xy", "300,960", "--goal-xy", "1600,960", "--end", "rtl"]


@pytest.fixture()
def mission_plan(terrain, zones):
    return up.plan_mission(terrain, zones, (150.0, 150.0), (1750.0, 1750.0))


def test_takeoff_and_land(terrain, zones, mission_plan):
    mission = mission_plan.mission
    count = len(mission.items)
    assert up.add_endpoints(mission, terrain, zones, takeoff=True, end="land").ok
    commands = [item.command for item in mission_plan.mission.items]
    assert commands == [22] + [16] * (count - 1) + [21]
    assert mission.items[-1].alt == pytest.approx(terrain.elevation(1750.0, 1750.0), abs=1e-3)


def test_blocked_return_clears_the_mission(terrain, zones, mission_plan):
    # the circle in the middle of the map lies on the straight line back
    result = up.add_endpoints(mission_plan.mission, terrain, zones, end="rtl")
    assert not result.ok and not result.return_clear and result.within_ceiling
    assert mission_plan.mission.items == []


def test_unknown_end(terrain, zones, mission_plan):
    with pytest.raises(up.PlannerError, match="unknown mission end"):
        up.add_endpoints(mission_plan.mission, terrain, zones, end="hover")


def test_cli_return_to_launch(tmp_path, capsys):
    target = tmp_path / "rtl.plan"
    assert cli.main([*RTL, "--takeoff", "--out-plan", str(target)]) == 0
    assert "return altitude to at least" in capsys.readouterr().out
    items = json.loads(target.read_text())["mission"]["items"]
    assert (items[0]["command"], items[-1]["command"]) == (22, 20)


def test_cli_refuses_a_blocked_return(tmp_path, capsys):
    target = tmp_path / "rtl.plan"
    assert cli.main([*RTL, "--circle-xy", "960,960,200", "--out-plan", str(target)]) == 1
    assert "touches a no-fly zone" in capsys.readouterr().out
    assert not target.exists()


def test_cli_survey_takeoff_and_land(tmp_path):
    survey = ["survey", "--synthetic", "6", "--seed", "3", "--polygon-xy", "300,300,1300,300,1300,900,300,900",
              "--spacing", "200", "--out-wpl", str(tmp_path / "s.waypoints")]
    assert cli.main([*survey, "--takeoff", "--end", "land"]) == 0
    lines = (tmp_path / "s.waypoints").read_text().splitlines()
    assert lines[2].split("\t")[3] == "22" and lines[-1].split("\t")[3] == "21"
