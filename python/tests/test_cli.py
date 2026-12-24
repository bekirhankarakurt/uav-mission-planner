import json

import pytest

from uav_planner import cli


def test_plan_command_writes_all_formats(tmp_path, capsys):
    out = {k: tmp_path / f"mission.{k}" for k in ("wpl", "plan", "geojson", "kml", "items")}
    rc = cli.main([
        "plan", "--synthetic", "6", "--seed", "3", "--planner", "thetastar", "--smooth", "--ascii",
        "--circle-xy", "960,960,200",
        "--out-wpl", str(out["wpl"]), "--out-plan", str(out["plan"]), "--out-geojson", str(out["geojson"]),
        "--out-kml", str(out["kml"]), "--out-items", str(out["items"]),
    ])
    assert rc == 0
    text = capsys.readouterr().out
    assert "path found" in text and "S" in text and "G" in text
    assert out["wpl"].read_text().startswith("QGC WPL 110")
    assert json.loads(out["plan"].read_text())["fileType"] == "Plan"
    assert json.loads(out["geojson"].read_text())["type"] == "FeatureCollection"
    assert "<kml" in out["kml"].read_text()
    assert isinstance(json.loads(out["items"].read_text()), list)


def test_plan_reports_missing_path(capsys):
    rc = cli.main(["plan", "--synthetic", "5", "--start-xy", "100,100", "--goal-xy", "100,100000"])
    assert rc == 1
    assert "no path" in capsys.readouterr().out


def test_bad_arguments_exit_with_error(capsys):
    assert cli.main(["plan", "--synthetic", "5", "--circle", "1,2"]) == 2
    assert "error" in capsys.readouterr().err
    with pytest.raises(SystemExit):
        cli.main(["plan", "--planner", "dijkstra"])


@pytest.mark.parametrize("command", [
    ["plan", "--synthetic", "5"],
    ["survey", "--synthetic", "6", "--polygon-xy", "300,300,1300,300,1300,900,300,900", "--spacing", "200"],
    ["benchmark", "--maps", "1", "--size", "5"],
])
def test_unknown_options_are_rejected(command, capsys):
    with pytest.raises(SystemExit) as exc:
        cli.main([*command, "--circel-xy", "500,500,50"])
    assert exc.value.code == 2
    assert "--circel-xy" in capsys.readouterr().err


SURVEY = ["survey", "--synthetic", "6", "--seed", "3", "--spacing", "200"]
RECT = ["--polygon-xy", "300,300,1300,300,1300,900,300,900"]


def survey_outputs(tmp_path):
    paths = {k: tmp_path / f"survey.{k}" for k in ("wpl", "plan", "geojson", "kml", "items")}
    return paths, [arg for k, path in paths.items() for arg in (f"--out-{k}", str(path))]


def test_survey_command_writes_all_formats(tmp_path, capsys):
    paths, options = survey_outputs(tmp_path)
    assert cli.main([*SURVEY, *RECT, "--agl", "70", "--ascii", *options]) == 0
    out = capsys.readouterr().out
    assert "5 lines" in out and "status:   ok" in out
    assert paths["wpl"].read_text().startswith("QGC WPL 110")
    assert all(path.stat().st_size > 0 for path in paths.values())


def test_survey_conflict_exports_nothing(tmp_path, capsys):
    paths, options = survey_outputs(tmp_path)
    assert cli.main([*SURVEY, *RECT, "--circle-xy", "500,900,20", *options]) == 1
    out = capsys.readouterr().out
    assert "1 of 9 legs touch a no-fly zone" in out and "leg 2: 47." in out
    assert not any(path.exists() for path in paths.values())


def test_survey_ceiling_exports_nothing(tmp_path, capsys):
    paths, options = survey_outputs(tmp_path)
    assert cli.main([*SURVEY, *RECT, "--max-alt", "1", *options]) == 1
    assert "exceeds the altitude ceiling" in capsys.readouterr().out
    assert not any(path.exists() for path in paths.values())


def test_survey_polygon_sources_agree(tmp_path, capsys):
    ring = [[8.004, 47.004], [8.012, 47.004], [8.012, 47.010]]
    area = tmp_path / "area.geojson"
    area.write_text(json.dumps({"type": "Polygon", "coordinates": [[*ring, ring[0]]]}))
    assert cli.main([*SURVEY, "--area", str(area)]) == 0
    from_file = capsys.readouterr().out
    assert cli.main([*SURVEY, "--polygon", ",".join(f"{lat},{lon}" for lon, lat in ring)]) == 0
    assert capsys.readouterr().out == from_file


@pytest.mark.parametrize("options, message", [
    ([], "exactly one of"),
    ([*RECT, *RECT], "exactly one of"),
    (["--polygon-xy", "300,300,1300,300,1300"], "pairs"),
    (["--polygon-xy", "300,300,x,300"], "expected numbers"),
    (["--polygon-xy", "300,300,1300,300"], "at least three points"),
    (["--polygon-xy", "300,300,nan,300,1300,900"], "finite"),
    ([*RECT, "--spacing", "0"], "spacing must be positive"),
    ([*RECT, "--margin", "-1"], "margin must not be negative"),
    (["--area", "missing.geojson"], "missing.geojson"),
])
def test_survey_rejects_bad_input(options, message, capsys):
    assert cli.main([*SURVEY, *options]) == 2
    assert message in capsys.readouterr().err


HOLE = [[8.010, 47.005], [8.011, 47.005], [8.011, 47.006], [8.010, 47.005]]
OUTER = [[8.004, 47.004], [8.012, 47.004], [8.012, 47.010], [8.004, 47.004]]


@pytest.mark.parametrize("content, message", [
    (json.dumps({"type": "Polygon", "coordinates": [OUTER, HOLE]}).encode(), "must not have holes"),
    (json.dumps({"type": "MultiPolygon", "coordinates": [[OUTER], [HOLE]]}).encode(), "exactly one polygon"),
    (b'{"type": "FeatureCollection", "features": []}', "exactly one polygon"),
    (b"{", "error"),
    (b"\xff\xfe", "error"),
])
def test_survey_rejects_bad_area_files(tmp_path, content, message, capsys):
    area = tmp_path / "area.geojson"
    area.write_bytes(content)
    assert cli.main([*SURVEY, "--area", str(area)]) == 2
    assert message in capsys.readouterr().err


def test_plan_rejects_a_nan_margin(tmp_path, capsys):
    target = tmp_path / "mission.plan"
    args = ["plan", "--synthetic", "6", "--circle-xy", "960,960,200", "--margin", "nan", "--out-plan", str(target)]
    assert cli.main(args) == 2
    assert "zone margin" in capsys.readouterr().err
    assert not target.exists()


def test_benchmark_command(capsys):
    assert cli.main(["benchmark", "--maps", "2", "--size", "5", "--rrt-iterations", "500"]) == 0
    out = capsys.readouterr().out
    assert "astar" in out and "thetastar" in out and "rrtstar" in out
    assert cli.main(["benchmark", "--maps", "1", "--size", "5", "--rrt-iterations", "300", "--csv"]) == 0
    assert capsys.readouterr().out.startswith("planner,solved")


def test_plot(tmp_path, terrain, zones):
    pytest.importorskip("matplotlib")
    from uav_planner import plan_mission
    from uav_planner.viz import plot_mission

    mp = plan_mission(terrain, zones, (150.0, 150.0), (1750.0, 1750.0))
    target = tmp_path / "plan.png"
    plot_mission(terrain, zones, mp, save=str(target))
    assert target.stat().st_size > 1000
