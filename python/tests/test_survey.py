import pytest

import uav_planner as up

RECT = [(300, 300), (1300, 300), (1300, 900), (300, 900)]


def test_survey_mission(terrain):
    plan = up.plan_survey(terrain, up.Zones(), RECT, 200, profile_config=up.ProfileConfig(agl_m=70))
    assert plan.ok and plan.conflicts == []
    assert plan.lines == 5 and len(plan.path) == 10
    assert plan.length_m == pytest.approx(3800)
    assert plan.min_agl >= 70 - 1e-6
    assert len(up.parse_wpl(up.to_wpl(plan.mission)).items) == len(plan.mission.items) >= 10


def test_survey_reports_conflicts(terrain):
    zones = up.Zones()
    zones.add_circle_xy(500, 900, 20)
    plan = up.plan_survey(terrain, zones, RECT, 200)
    assert not plan.ok
    assert plan.conflicts == [1]
    assert len(plan.mission.items) == 0


def test_survey_rejects_self_intersection(terrain):
    with pytest.raises(up.PlannerError, match="self-intersecting"):
        up.plan_survey(terrain, up.Zones(), [(300, 300), (900, 900), (900, 300), (300, 900)], 50)
