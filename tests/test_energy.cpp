#include <limits>
#include <vector>

#include "test_util.hpp"
#include "uav/energy.hpp"
#include "uav/mission.hpp"
#include "uav/profile.hpp"

using namespace uav;

namespace {

const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kInf = std::numeric_limits<double>::infinity();

/// Flat 100 m ground, 100 m cells. Default AGL 50 m puts the cruise altitude at 150 m.
Terrain flat() {
  return Terrain(11, 11, 100.0, 100.0, LatLon(47.0, 8.0), 47.0, std::vector<float>(121, 100.0F));
}

EnergyConfig cruise() {
  EnergyConfig cfg;
  cfg.airspeed_mps = 10.0;
  cfg.climb_rate_mps = 5.0;
  cfg.descent_rate_mps = 2.0;
  cfg.cruise_power_w = 360.0;  // 0.1 Wh per second
  return cfg;
}

LatLon at(const Terrain& t, Vec2 p) { return t.toLatLon(p); }

MissionItem waypoint(const Terrain& t, Vec2 p, double alt) {
  const LatLon ll = at(t, p);
  MissionItem item;
  item.lat = ll.lat;
  item.lon = ll.lon;
  item.alt = alt;
  return item;
}

/// Two MSL waypoints: climb at home, then 500 m north at 150 m. Matches a decimated profile.
Mission northboundItems(const Terrain& t) {
  Mission m;
  const LatLon home = at(t, Vec2(0, 0));
  m.homeLat = home.lat;
  m.homeLon = home.lon;
  m.homeAlt = 100.0;
  m.items = {waypoint(t, Vec2(0, 0), 150.0), waypoint(t, Vec2(0, 500), 150.0)};
  return m;
}

}  // namespace

TEST(no_wind_matches_hand_computation) {
  const Terrain t = flat();
  const Mission m = northboundItems(t);
  const EnergyEstimate e = estimateEnergy(m, t, cruise());
  CHECK(e.flyable);
  CHECK(e.fits);
  CHECK(e.legs.size() == 2);
  CHECK(e.legs[0].item_index == 0);
  CHECK_NEAR(e.legs[0].distance_m, 50.0, 1e-9);
  CHECK_NEAR(e.legs[0].ground_speed_mps, 0.0, 1e-12);
  CHECK_NEAR(e.legs[0].time_s, 10.0, 1e-9);     // 50 m / 5 m/s
  CHECK_NEAR(e.legs[0].energy_wh, 1.0, 1e-9);   // 10 s at 360 W
  CHECK(e.legs[1].item_index == 1);
  CHECK_NEAR(e.legs[1].distance_m, 500.0, 1e-6);
  CHECK_NEAR(e.legs[1].ground_speed_mps, 10.0, 1e-9);
  CHECK_NEAR(e.legs[1].time_s, 50.0, 1e-6);
  CHECK_NEAR(e.legs[1].energy_wh, 5.0, 1e-6);
  CHECK_NEAR(e.distance_m, 550.0, 1e-6);
  CHECK_NEAR(e.time_s, 60.0, 1e-6);
  CHECK_NEAR(e.energy_wh, 6.0, 1e-6);
  CHECK_NEAR(e.min_ground_speed_mps, 10.0, 1e-9);
  CHECK_NEAR(e.max_ground_speed_mps, 10.0, 1e-9);
  CHECK(e.exceed_item == -1);
}

TEST(headwind_tailwind_and_crosswind) {
  const Terrain t = flat();
  const Mission m = northboundItems(t);

  EnergyConfig head = cruise();
  head.wind_speed_mps = 4.0;
  head.wind_from_deg = 0.0;  // from the north, flying north
  const EnergyEstimate h = estimateEnergy(m, t, head);
  CHECK(h.flyable);
  CHECK_NEAR(h.legs[1].ground_speed_mps, 6.0, 1e-9);
  CHECK_NEAR(h.legs[1].time_s, 500.0 / 6.0, 1e-6);

  EnergyConfig tail = cruise();
  tail.wind_speed_mps = 4.0;
  tail.wind_from_deg = 180.0;  // from the south
  const EnergyEstimate tw = estimateEnergy(m, t, tail);
  CHECK(tw.flyable);
  CHECK_NEAR(tw.legs[1].ground_speed_mps, 14.0, 1e-9);
  CHECK_NEAR(tw.legs[1].time_s, 500.0 / 14.0, 1e-6);

  EnergyConfig cross = cruise();
  cross.wind_speed_mps = 6.0;
  cross.wind_from_deg = 90.0;  // from the east, flying north
  const EnergyEstimate c = estimateEnergy(m, t, cross);
  CHECK(c.flyable);
  CHECK_NEAR(c.legs[1].ground_speed_mps, 8.0, 1e-9);  // sqrt(10^2 - 6^2)
  CHECK_NEAR(c.legs[1].time_s, 500.0 / 8.0, 1e-6);
}

TEST(eastbound_headwind_uses_east_north_axes) {
  const Terrain t = flat();
  Mission m;
  const LatLon home = at(t, Vec2(0, 0));
  m.homeLat = home.lat;
  m.homeLon = home.lon;
  m.homeAlt = 100.0;
  m.items = {waypoint(t, Vec2(0, 0), 150.0), waypoint(t, Vec2(400, 0), 150.0)};
  EnergyConfig cfg = cruise();
  cfg.wind_speed_mps = 3.0;
  cfg.wind_from_deg = 90.0;  // from the east, flying east
  const EnergyEstimate e = estimateEnergy(m, t, cfg);
  CHECK(e.flyable);
  CHECK_NEAR(e.legs[1].ground_speed_mps, 7.0, 1e-9);
}

TEST(too_strong_wind_is_not_flyable) {
  const Terrain t = flat();
  const Mission m = northboundItems(t);

  EnergyConfig cross = cruise();
  cross.wind_speed_mps = 10.0;
  cross.wind_from_deg = 90.0;
  const EnergyEstimate c = estimateEnergy(m, t, cross);
  CHECK(!c.flyable);
  CHECK(!c.fits);
  CHECK(c.unflyable_leg == 1);
  CHECK(!c.message.empty());

  EnergyConfig head = cruise();
  head.wind_speed_mps = 10.0;
  head.wind_from_deg = 0.0;
  const EnergyEstimate h = estimateEnergy(m, t, head);
  CHECK(!h.flyable);
  CHECK(h.unflyable_leg == 1);
}

TEST(climb_limited_leg_bills_climb_power) {
  const Terrain t = flat();
  Mission m;
  const LatLon home = at(t, Vec2(0, 0));
  m.homeLat = home.lat;
  m.homeLon = home.lon;
  m.homeAlt = 100.0;
  MissionItem a;
  a.lat = home.lat;
  a.lon = home.lon;
  a.alt = 150.0;
  MissionItem b;
  const LatLon north = at(t, Vec2(0, 20));
  b.lat = north.lat;
  b.lon = north.lon;
  b.alt = 200.0;  // 50 m climb over 20 m north
  m.items = {a, b};

  EnergyConfig cfg = cruise();
  cfg.climb_power_w = 720.0;  // 0.2 Wh per second
  const EnergyEstimate e = estimateEnergy(m, t, cfg);
  CHECK(e.flyable);
  CHECK(e.legs.size() == 2);
  // 20 m at 10 m/s would take 2 s, but 50 m at 5 m/s takes 10 s.
  CHECK_NEAR(e.legs[1].time_s, 10.0, 1e-6);
  CHECK_NEAR(e.legs[1].energy_wh, 2.0, 1e-6);  // all 10 s at climb power
}

TEST(partial_climb_splits_power) {
  const Terrain t = flat();
  Mission m;
  const LatLon home = at(t, Vec2(0, 0));
  m.homeLat = home.lat;
  m.homeLon = home.lon;
  m.homeAlt = 100.0;
  MissionItem a;
  a.lat = home.lat;
  a.lon = home.lon;
  a.alt = 150.0;
  MissionItem b;
  const LatLon north = at(t, Vec2(0, 500));
  b.lat = north.lat;
  b.lon = north.lon;
  b.alt = 200.0;  // 50 m climb over 500 m, cruise-limited
  m.items = {a, b};

  EnergyConfig cfg = cruise();
  cfg.climb_power_w = 720.0;
  const EnergyEstimate e = estimateEnergy(m, t, cfg);
  CHECK_NEAR(e.legs[1].time_s, 50.0, 1e-6);
  // 10 s climb at 720 W (2.0 Wh) + 40 s cruise at 360 W (4.0 Wh)
  CHECK_NEAR(e.legs[1].energy_wh, 6.0, 1e-6);
}

TEST(reserve_and_exceed_index) {
  const Terrain t = flat();
  const Mission m = northboundItems(t);
  EnergyConfig cfg = cruise();
  cfg.battery_wh = 10.0;
  cfg.reserve_fraction = 0.2;
  const EnergyEstimate ok = estimateEnergy(m, t, cfg);
  CHECK(ok.fits);
  CHECK_NEAR(ok.usable_wh, 8.0, 1e-12);
  CHECK_NEAR(ok.remaining_percent, 40.0, 1e-6);  // (10 - 6) / 10
  CHECK(ok.exceed_item == -1);

  cfg.battery_wh = 5.0;
  cfg.reserve_fraction = 0.0;
  const EnergyEstimate over = estimateEnergy(m, t, cfg);
  CHECK(!over.fits);
  CHECK(over.flyable);
  CHECK(over.exceed_item == 1);  // climb uses 1 Wh, the northbound leg pushes past 5 Wh
  CHECK_NEAR(over.usable_wh, 5.0, 1e-12);
}

TEST(takeoff_land_and_rtl_count_vertical_once) {
  const Terrain t = flat();
  Mission land = northboundItems(t);
  EndpointConfig landEnds;
  landEnds.takeoff = true;
  landEnds.end = MissionEnd::Land;
  CHECK(addEndpoints(land, t, ZoneSet(), landEnds, ProfileConfig()).ok());
  const EnergyEstimate landed = estimateEnergy(land, t, cruise());
  CHECK(landed.flyable);
  // climb 50 m, 500 m north, descend 50 m at 2 m/s
  CHECK(landed.legs.size() == 3);
  CHECK_NEAR(landed.legs.front().time_s, 10.0, 1e-9);
  CHECK_NEAR(landed.legs.back().time_s, 25.0, 1e-6);
  CHECK_NEAR(landed.legs.back().distance_m, 50.0, 1e-6);
  CHECK_NEAR(landed.time_s, 10.0 + 50.0 + 25.0, 1e-6);

  Mission rtl = northboundItems(t);
  EndpointConfig ends;
  ends.takeoff = true;
  ends.end = MissionEnd::ReturnToLaunch;
  const EndpointResult back = addEndpoints(rtl, t, ZoneSet(), ends, ProfileConfig());
  CHECK(back.ok());
  CHECK_NEAR(back.return_alt_m, 150.0, 1e-6);
  const EnergyEstimate home = estimateEnergy(rtl, t, cruise(), back.return_alt_m);
  CHECK(home.flyable);
  // climb, 500 m north, 500 m south, descend; the RTL vertical to return alt is zero
  CHECK(home.legs.size() == 4);
  CHECK(home.legs[2].item_index == static_cast<int>(rtl.items.size() - 1));
  CHECK_NEAR(home.legs[2].distance_m, 500.0, 1e-6);
  CHECK_NEAR(home.legs[3].time_s, 25.0, 1e-6);
  CHECK_NEAR(home.distance_m, 50.0 + 500.0 + 500.0 + 50.0, 1e-6);
}

TEST(rtl_climbs_to_the_return_altitude) {
  const Terrain t = flat();
  Mission m = northboundItems(t);
  EndpointConfig ends;
  ends.end = MissionEnd::ReturnToLaunch;
  const EndpointResult back = addEndpoints(m, t, ZoneSet(), ends, ProfileConfig());
  CHECK(back.ok());
  EnergyConfig cfg = cruise();
  const EnergyEstimate e = estimateEnergy(m, t, cfg, 180.0);  // 30 m above the last waypoint
  CHECK(e.flyable);
  // climb 50, north 500, climb 30 at 5 m/s, south 500, descend 80 at 2 m/s
  CHECK(e.legs.size() == 5);
  CHECK_NEAR(e.legs[2].time_s, 6.0, 1e-6);
  CHECK_NEAR(e.legs[2].distance_m, 30.0, 1e-6);
  CHECK_NEAR(e.legs[4].time_s, 40.0, 1e-6);
}

TEST(invalid_config_is_rejected) {
  EnergyConfig cfg = cruise();
  checkEnergyConfig(cfg);
  for (const double bad : {kNaN, kInf, 0.0, -1.0}) {
    EnergyConfig a = cruise();
    a.airspeed_mps = bad;
    CHECK_THROWS(checkEnergyConfig(a));
    EnergyConfig r = cruise();
    r.climb_rate_mps = bad;
    CHECK_THROWS(checkEnergyConfig(r));
    EnergyConfig d = cruise();
    d.descent_rate_mps = bad;
    CHECK_THROWS(checkEnergyConfig(d));
    EnergyConfig p = cruise();
    p.cruise_power_w = bad;
    CHECK_THROWS(checkEnergyConfig(p));
  }
  EnergyConfig wind = cruise();
  wind.wind_speed_mps = -0.1;
  CHECK_THROWS(checkEnergyConfig(wind));
  wind = cruise();
  wind.wind_from_deg = kNaN;
  CHECK_THROWS(checkEnergyConfig(wind));
  EnergyConfig bat = cruise();
  bat.battery_wh = -1.0;
  CHECK_THROWS(checkEnergyConfig(bat));
  EnergyConfig res = cruise();
  res.reserve_fraction = 1.0;
  CHECK_THROWS(checkEnergyConfig(res));
  res.reserve_fraction = -0.01;
  CHECK_THROWS(checkEnergyConfig(res));
  res.reserve_fraction = kNaN;
  CHECK_THROWS(checkEnergyConfig(res));

  const Terrain t = flat();
  Mission empty;
  CHECK_THROWS(estimateEnergy(empty, t, cruise()));
}

TEST_MAIN()
