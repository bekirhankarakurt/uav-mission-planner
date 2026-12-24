#include <limits>
#include <string>
#include <vector>

#include "test_util.hpp"
#include "uav/export.hpp"
#include "uav/json.hpp"
#include "uav/mission.hpp"

using namespace uav;

namespace {

/// 31 x 31 samples, 10 m apart, 100 m high, with a 300 m ridge at x = 150 for y <= 200.
Terrain makeRidge() {
  std::vector<float> data(31 * 31, 100.0F);
  for (std::size_t row = 0; row <= 20; ++row) data[row * 31 + 15] = 300.0F;
  return Terrain(31, 31, 10.0, 10.0, LatLon(47.0, 8.0), 47.0, data);
}

/// From (50, 50) to (250, 50), around the ridge or a zone in the south.
Mission makeMission(const Terrain& t) {
  const std::vector<Vec2> path = {Vec2(50, 50), Vec2(50, 250), Vec2(250, 250), Vec2(250, 50)};
  return buildMission(t, buildProfile(t, path, ProfileConfig()));
}

EndpointConfig config(bool takeoff, MissionEnd end, double margin = 0.0) {
  EndpointConfig c;
  c.takeoff = takeoff;
  c.end = end;
  c.zone_margin_m = margin;
  return c;
}

const double kNaN = std::numeric_limits<double>::quiet_NaN();

}  // namespace

TEST(no_endpoints_leave_the_mission_alone) {
  const Terrain t = makeRidge();
  Mission m = makeMission(t);
  const std::string before = toWpl(m);
  CHECK(addEndpoints(m, t, ZoneSet(), config(false, MissionEnd::None), ProfileConfig()).ok());
  CHECK(toWpl(m) == before);
}

TEST(takeoff_and_land) {
  const Terrain t = makeRidge();
  Mission m = makeMission(t);
  const std::size_t n = m.items.size();
  CHECK(addEndpoints(m, t, ZoneSet(), config(true, MissionEnd::Land), ProfileConfig()).ok());
  CHECK(m.items.size() == n + 1);
  CHECK(m.items.front().command == 22);
  CHECK_NEAR(m.items.front().lat, m.homeLat, 1e-12);
  CHECK_NEAR(m.items.front().lon, m.homeLon, 1e-12);
  CHECK(m.items.front().alt >= m.homeAlt + 50.0);
  CHECK(m.items[1].command == kMavCmdNavWaypoint);
  const MissionItem& land = m.items.back();
  CHECK(land.command == 21);
  CHECK(land.frame == kMavFrameGlobal);
  CHECK_NEAR(land.lat, m.items[n - 1].lat, 1e-12);
  CHECK_NEAR(land.lon, m.items[n - 1].lon, 1e-12);
  CHECK_NEAR(land.alt, 100.0, 1e-6);
}

TEST(return_altitude_clears_the_ridge) {
  const Terrain t = makeRidge();
  Mission m = makeMission(t);
  const EndpointResult r = addEndpoints(m, t, ZoneSet(), config(false, MissionEnd::ReturnToLaunch), ProfileConfig());
  CHECK(r.ok());
  CHECK_NEAR(r.return_alt_m, 350.0, 1e-3);
  CHECK(m.items.front().command == kMavCmdNavWaypoint);
  CHECK(m.items.back().command == 20);
  CHECK(m.items.back().frame == kMavFrameMission);
}

TEST(return_above_the_ceiling_is_refused) {
  const Terrain t = makeRidge();
  Mission m = makeMission(t);
  ProfileConfig prof;
  prof.max_altitude_m = 340.0;
  const EndpointResult r = addEndpoints(m, t, ZoneSet(), config(true, MissionEnd::ReturnToLaunch), prof);
  CHECK(!r.ok());
  CHECK(r.return_clear);
  CHECK(!r.within_ceiling);
  CHECK(m.items.empty());
}

TEST(return_through_a_zone_is_refused) {
  const Terrain t = makeRidge();
  ZoneSet zones;
  zones.addCircle(Vec2(200, 80), 20.0);
  Mission clear = makeMission(t);
  CHECK(addEndpoints(clear, t, zones, config(false, MissionEnd::ReturnToLaunch, 5.0), ProfileConfig()).ok());
  Mission blocked = makeMission(t);
  const EndpointResult r =
      addEndpoints(blocked, t, zones, config(false, MissionEnd::ReturnToLaunch, 15.0), ProfileConfig());
  CHECK(!r.return_clear);
  CHECK(r.within_ceiling);
  CHECK(blocked.items.empty());
  Mission landing = makeMission(t);
  CHECK(addEndpoints(landing, t, zones, config(false, MissionEnd::Land, 15.0), ProfileConfig()).ok());
}

TEST(return_from_above_home) {
  const Terrain t = makeRidge();
  Mission m = buildMission(t, buildProfile(t, {Vec2(50, 50), Vec2(50, 250), Vec2(50, 50)}, ProfileConfig()));
  const EndpointResult r = addEndpoints(m, t, ZoneSet(), config(false, MissionEnd::ReturnToLaunch), ProfileConfig());
  CHECK(r.ok());
  CHECK_NEAR(r.return_alt_m, 150.0, 1e-3);
}

TEST(endpoints_reject_bad_input) {
  const Terrain t = makeRidge();
  const EndpointConfig rtl = config(true, MissionEnd::ReturnToLaunch);
  Mission empty;
  CHECK_THROWS(addEndpoints(empty, t, ZoneSet(), rtl, ProfileConfig()));

  Mission twice = makeMission(t);
  CHECK(addEndpoints(twice, t, ZoneSet(), rtl, ProfileConfig()).ok());
  CHECK_THROWS(addEndpoints(twice, t, ZoneSet(), rtl, ProfileConfig()));

  Mission m = makeMission(t);
  const std::string before = toWpl(m);
  CHECK_THROWS(addEndpoints(m, t, ZoneSet(), config(true, MissionEnd::Land, -1.0), ProfileConfig()));
  CHECK_THROWS(addEndpoints(m, t, ZoneSet(), config(true, MissionEnd::ReturnToLaunch, kNaN), ProfileConfig()));
  ProfileConfig prof;
  prof.agl_m = kNaN;
  CHECK_THROWS(addEndpoints(m, t, ZoneSet(), rtl, prof));
  prof = ProfileConfig();
  prof.max_altitude_m = kNaN;
  CHECK_THROWS(addEndpoints(m, t, ZoneSet(), rtl, prof));
  CHECK(toWpl(m) == before);

  Mission away = makeMission(t);
  away.homeLat = 10.0;
  CHECK_THROWS(addEndpoints(away, t, ZoneSet(), rtl, ProfileConfig()));
  away = makeMission(t);
  away.items.back().lon = kNaN;
  CHECK_THROWS(addEndpoints(away, t, ZoneSet(), rtl, ProfileConfig()));
  away = makeMission(t);
  away.items.back().frame = kMavFrameGlobalRelativeAlt;
  CHECK_THROWS(addEndpoints(away, t, ZoneSet(), rtl, ProfileConfig()));
}

TEST(mission_end_names) {
  CHECK(parseMissionEnd("none") == MissionEnd::None);
  CHECK(parseMissionEnd("land") == MissionEnd::Land);
  CHECK(parseMissionEnd("rtl") == MissionEnd::ReturnToLaunch);
  CHECK_THROWS(parseMissionEnd(""));
  CHECK_THROWS(parseMissionEnd("RTL"));
}

TEST(exports_handle_an_item_without_a_position) {
  const Terrain t = makeRidge();
  Mission m = makeMission(t);
  const std::size_t waypoints = m.items.size();
  const std::string kml = toKml(m, t, ZoneSet());
  CHECK(addEndpoints(m, t, ZoneSet(), config(true, MissionEnd::ReturnToLaunch), ProfileConfig()).ok());

  // The drawn path must not run to latitude 0, longitude 0.
  CHECK(toKml(m, t, ZoneSet()) == kml);
  const json::Value geo = json::parse(toGeoJson(m, t, ZoneSet()));
  CHECK(geo.at("features").at(0).at("geometry").at("coordinates").size() == waypoints);

  const json::Value plan = json::parse(toQgcPlan(m, t, ZoneSet())).at("mission");
  CHECK(plan.at("globalPlanAltitudeMode").asNumber() == 2.0);
  const json::Value& last = plan.at("items").at(waypoints);
  CHECK(last.at("command").asNumber() == 20.0);
  CHECK(last.at("frame").asNumber() == 2.0);
  CHECK(last.find("Altitude") == nullptr);
  CHECK(last.find("AltitudeMode") == nullptr);

  for (const Mission& back : {parseWpl(toWpl(m)), parseQgcPlan(toQgcPlan(m, t, ZoneSet()))}) {
    CHECK(back.items.size() == waypoints + 1);
    CHECK(back.items.front().command == kMavCmdNavTakeoff);
    CHECK(back.items.back().command == kMavCmdNavReturnToLaunch);
    CHECK(back.items.back().frame == kMavFrameMission);
  }
}

TEST_MAIN()
