#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "test_util.hpp"
#include "uav/export.hpp"
#include "uav/planner.hpp"
#include "uav/survey.hpp"

using namespace uav;

namespace {

const std::vector<Vec2> kRect = {Vec2(300, 300), Vec2(1300, 300), Vec2(1300, 900), Vec2(300, 900)};
// "U" opening to the north.
const std::vector<Vec2> kU = {Vec2(300, 300), Vec2(1200, 300), Vec2(1200, 1200), Vec2(900, 1200),
                              Vec2(900, 600), Vec2(600, 600),  Vec2(600, 1200),  Vec2(300, 1200)};

SurveyConfig config(double spacing, double heading, double margin = 0.0) {
  SurveyConfig c;
  c.spacing_m = spacing;
  c.heading_deg = heading;
  c.zone_margin_m = margin;
  return c;
}

Terrain makeTerrain() {
  SyntheticParams sp;
  sp.exponent = 6;
  sp.seed = 11;
  return Terrain::synthetic(sp);
}

void checkPoint(Vec2 p, double x, double y) {
  CHECK_NEAR(p.x, x, 1e-6);
  CHECK_NEAR(p.y, y, 1e-6);
}

std::string errorOf(const std::vector<Vec2>& polygon, const SurveyConfig& cfg) {
  try {
    (void)surveyPath(polygon, cfg);
  } catch (const std::exception& e) {
    return e.what();
  }
  return std::string();
}

bool mentions(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

/// Every point of the triangle a, b, c must lie in the strip swept by one of the lines.
bool covered(const std::vector<Vec2>& path, double spacing, Vec2 a, Vec2 b, Vec2 c) {
  constexpr int kSteps = 60;
  for (int i = 0; i <= kSteps; ++i) {
    for (int j = 0; i + j <= kSteps; ++j) {
      const Vec2 p = a + (b - a) * (static_cast<double>(i) / kSteps) + (c - a) * (static_cast<double>(j) / kSteps);
      bool hit = false;
      for (std::size_t k = 0; k + 1 < path.size() && !hit; k += 2) {
        const Vec2 d = path[k + 1] - path[k];
        const Vec2 q = p - path[k];
        const double len = length(d);
        const double u = (q.x * d.x + q.y * d.y) / len;
        const double v = std::fabs(q.x * d.y - q.y * d.x) / len;
        hit = u >= -1e-6 && u <= len + 1e-6 && v <= 0.5 * spacing + 1e-6;
      }
      if (!hit) return false;
    }
  }
  return true;
}

}  // namespace

TEST(rectangle_north) {
  const std::vector<Vec2> path = surveyPath(kRect, config(200, 0));
  CHECK(path.size() == 10);
  if (path.size() != 10) return;
  checkPoint(path[0], 400, 300);
  checkPoint(path[1], 400, 900);
  checkPoint(path[2], 600, 900);
  checkPoint(path[3], 600, 300);
  checkPoint(path[9], 1200, 900);
  CHECK_NEAR(pathLength(path), 5 * 600.0 + 4 * 200.0, 1e-6);
}

TEST(heading_and_winding) {
  const std::vector<Vec2> east = surveyPath(kRect, config(200, 90));
  CHECK(east.size() == 6);
  if (east.size() != 6) return;
  checkPoint(east[0], 300, 800);
  checkPoint(east[1], 1300, 800);
  checkPoint(east[2], 1300, 600);
  std::vector<Vec2> reversed = kRect;
  std::reverse(reversed.begin(), reversed.end());
  const std::vector<Vec2> same = surveyPath(reversed, config(200, 450));
  CHECK(same.size() == east.size());
  for (std::size_t i = 0; i < std::min(same.size(), east.size()); ++i) checkPoint(same[i], east[i].x, east[i].y);
}

TEST(lines_are_centred) {
  const std::vector<Vec2> path = surveyPath(kRect, config(300, 0));
  CHECK(path.size() == 8);
  CHECK_NEAR(path.front().x, 350.0, 1e-6);
  CHECK_NEAR(path.back().x, 1250.0, 1e-6);
  const std::vector<Vec2> single = surveyPath(kRect, config(5000, 0));
  CHECK(single.size() == 2);
  CHECK_NEAR(single.front().x, 800.0, 1e-6);
}

TEST(slanted_polygons_are_fully_covered) {
  const Vec2 a(300, 300);
  const Vec2 b(1300, 500);
  const Vec2 c(500, 1300);
  for (const double heading : {0.0, 37.0, 45.0, 90.0, 201.5, -60.0}) {
    for (const double spacing : {90.0, 250.0, 4000.0}) {
      CHECK(covered(surveyPath({a, b, c}, config(spacing, heading)), spacing, a, b, c));
    }
  }
}

TEST(concave_polygons) {
  const std::vector<Vec2> path = surveyPath(kU, config(200, 0));
  CHECK(path.size() == 10);
  if (path.size() == 10) {
    checkPoint(path[4], 750, 300);  // the line below the notch stops at its edge
    checkPoint(path[5], 750, 600);
  }
  CHECK(mentions(errorOf(kU, config(200, 90)), "concave"));
  CHECK(mentions(errorOf(kU, config(5000, 90)), "concave"));  // even when one line would do
}

TEST(bad_polygons_are_rejected) {
  const SurveyConfig c = config(50, 0);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CHECK(mentions(errorOf({}, c), "three points"));
  CHECK(mentions(errorOf({Vec2(0, 0), Vec2(10, 0)}, c), "three points"));
  CHECK(mentions(errorOf({Vec2(0, 0), Vec2(10, nan), Vec2(10, 10)}, c), "finite"));
  CHECK(mentions(errorOf({Vec2(0, 0), Vec2(100, 0), Vec2(100, 0), Vec2(0, 100)}, c), "degenerate"));
  CHECK(mentions(errorOf({Vec2(0, 0), Vec2(50, 50), Vec2(100, 100)}, c), "degenerate"));
  CHECK(mentions(errorOf({Vec2(0, 0), Vec2(100, 0), Vec2(100, 100), Vec2(100, 200), Vec2(100, 100), Vec2(0, 100)}, c),
                 "degenerate"));  // spike
  CHECK(mentions(errorOf({Vec2(0, 0), Vec2(100, 100), Vec2(100, 0), Vec2(0, 100)}, c), "self-intersecting"));
  CHECK(mentions(errorOf({Vec2(0, 0), Vec2(200, 0), Vec2(200, 100), Vec2(100, 0), Vec2(0, 100)}, c),
                 "self-intersecting"));  // a corner touches another edge
}

TEST(bad_settings_are_rejected) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const double spacing : {0.0, -10.0, nan, inf, 0.01}) CHECK_THROWS(surveyPath(kRect, config(spacing, 0)));
  CHECK_THROWS(surveyPath(kRect, config(50, nan)));
  CHECK_THROWS(surveyPath(kRect, config(50, inf)));

  const Terrain t = makeTerrain();
  const ZoneSet none;
  for (const double margin : {-1.0, nan, inf}) {
    CHECK_THROWS(planSurvey(t, none, kRect, config(200, 0, margin), ProfileConfig()));
  }
  for (const double bad : {0.0, -5.0, nan, inf}) {
    ProfileConfig agl;
    agl.agl_m = bad;
    CHECK_THROWS(planSurvey(t, none, kRect, config(200, 0), agl));
    ProfileConfig climb;
    climb.max_climb_gradient = bad;
    CHECK_THROWS(planSurvey(t, none, kRect, config(200, 0), climb));
  }
  ProfileConfig ceiling;
  ceiling.max_altitude_m = nan;
  CHECK_THROWS(planSurvey(t, none, kRect, config(200, 0), ceiling));
}

TEST(survey_must_stay_on_the_terrain) {
  const Terrain t = makeTerrain();
  const ZoneSet none;
  const double w = t.widthM();
  CHECK_THROWS(planSurvey(t, none, {Vec2(-10, 0), Vec2(500, 0), Vec2(500, 500)}, config(100, 0), ProfileConfig()));
  const std::vector<Vec2> whole = {Vec2(0, 0), Vec2(w, 0), Vec2(w, t.heightM()), Vec2(0, t.heightM())};
  for (const double heading : {0.0, 90.0, 180.0, 270.0}) {
    CHECK(planSurvey(t, none, whole, config(200, heading), ProfileConfig()).ok());
  }
  // At 45 degrees the covering lines overshoot the map edge.
  CHECK_THROWS(planSurvey(t, none, whole, config(200, 45), ProfileConfig()));
}

TEST(mission_follows_the_terrain_and_exports) {
  const Terrain t = makeTerrain();
  ProfileConfig pc;
  pc.agl_m = 70.0;
  const SurveyPlan plan = planSurvey(t, ZoneSet(), kRect, config(200, 0), pc);
  CHECK(plan.ok());
  CHECK(plan.lines == 5);
  CHECK_NEAR(plan.length_m, 3800.0, 1e-6);
  CHECK(plan.profile.min_agl >= 70.0 - 1e-6);
  CHECK(plan.mission.items.size() >= plan.path.size());
  for (const Vec2 p : plan.path) {
    CHECK(std::any_of(plan.mission.items.begin(), plan.mission.items.end(), [&](const MissionItem& it) {
      return distance(t.toXY(LatLon(it.lat, it.lon)), p) < 1e-3;
    }));
  }
  CHECK(parseWpl(toWpl(plan.mission)).items.size() == plan.mission.items.size());
  CHECK(parseQgcPlan(toQgcPlan(plan.mission, t, ZoneSet())).items.size() == plan.mission.items.size());
}

TEST(conflicts_are_reported) {
  const Terrain t = makeTerrain();
  ZoneSet turn;
  turn.addCircle(Vec2(500, 900), 20.0);  // only on the turn between lines 1 and 2
  const SurveyPlan p1 = planSurvey(t, turn, kRect, config(200, 0), ProfileConfig());
  CHECK(!p1.ok());
  CHECK(p1.conflicts.size() == 1);
  if (p1.conflicts.size() == 1) {
    CHECK(p1.conflicts[0].leg == 1);
    checkPoint(p1.conflicts[0].from, 400, 900);
    checkPoint(p1.conflicts[0].to, 600, 900);
  }
  CHECK(p1.mission.items.empty());

  ZoneSet between;
  between.addCircle(Vec2(500, 600), 50.0);
  CHECK(planSurvey(t, between, kRect, config(200, 0), ProfileConfig()).ok());
  CHECK(planSurvey(t, between, kRect, config(200, 0, 60.0), ProfileConfig()).conflicts.size() == 2);

  ZoneSet around;
  around.addPolygon({Vec2(100, 100), Vec2(1500, 100), Vec2(1500, 1100), Vec2(100, 1100)});
  CHECK(planSurvey(t, around, kRect, config(200, 0), ProfileConfig()).conflicts.size() == 9);
}

TEST(ceiling_is_enforced) {
  const Terrain t = makeTerrain();
  ProfileConfig pc;
  pc.max_altitude_m = 10.0;  // below the survey height of 50 m
  const SurveyPlan plan = planSurvey(t, ZoneSet(), kRect, config(200, 0), pc);
  CHECK(!plan.ok());
  CHECK(plan.conflicts.empty());
  CHECK(plan.mission.items.empty());
}

TEST_MAIN()
