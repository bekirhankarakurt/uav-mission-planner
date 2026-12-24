#include "uav/mission.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "uav/common.hpp"

namespace uav {

namespace {

/// Planar position, which must lie on the terrain (up to rounding in the conversion).
Vec2 missionPoint(const Terrain& terrain, double lat, double lon) {
  constexpr double kToleranceM = 0.01;
  const Vec2 p = terrain.toXY(LatLon(lat, lon));
  const bool inside = p.x >= -kToleranceM && p.y >= -kToleranceM && p.x <= terrain.widthM() + kToleranceM &&
                      p.y <= terrain.heightM() + kToleranceM;
  if (!inside) throw Error("mission: position is outside the terrain");  // also catches NaN
  return p;
}

}  // namespace

Mission buildMission(const Terrain& terrain, const Profile& profile) {
  if (profile.points.empty()) throw Error("mission: empty profile");
  Mission m;
  const LatLon home = terrain.toLatLon(profile.points.front().p);
  m.homeLat = home.lat;
  m.homeLon = home.lon;
  m.homeAlt = profile.points.front().ground;
  for (const ProfilePoint& pp : profile.points) {
    const LatLon ll = terrain.toLatLon(pp.p);
    MissionItem item;
    item.lat = ll.lat;
    item.lon = ll.lon;
    item.alt = pp.alt;
    m.items.push_back(item);
  }
  return m;
}

MissionEnd parseMissionEnd(const std::string& name) {
  if (name == "none") return MissionEnd::None;
  if (name == "land") return MissionEnd::Land;
  if (name == "rtl") return MissionEnd::ReturnToLaunch;
  throw Error("unknown mission end '" + name + "' (use none, land or rtl)");
}

EndpointResult addEndpoints(Mission& mission, const Terrain& terrain, const ZoneSet& zones,
                            const EndpointConfig& config, const ProfileConfig& profile) {
  if (mission.items.empty()) throw Error("mission: no waypoints to add endpoints to");
  for (const MissionItem& it : mission.items) {
    if (it.command != kMavCmdNavWaypoint || it.frame != kMavFrameGlobal) {
      throw Error("mission: endpoints can only be added to MSL waypoints");
    }
  }
  if (!std::isfinite(config.zone_margin_m) || config.zone_margin_m < 0.0) {
    throw Error("mission: zone margin must not be negative");
  }

  const Vec2 last = missionPoint(terrain, mission.items.back().lat, mission.items.back().lon);
  EndpointResult out;
  MissionItem end;
  if (config.end == MissionEnd::Land) {
    end = mission.items.back();
    end.command = kMavCmdNavLand;
    end.alt = terrain.elevation(last);
  } else if (config.end == MissionEnd::ReturnToLaunch) {
    if (!std::isfinite(profile.agl_m) || profile.agl_m < 0.0) {
      throw Error("mission: height above ground must not be negative");
    }
    if (!std::isfinite(profile.max_altitude_m) || profile.max_altitude_m < 0.0) {
      throw Error("mission: altitude ceiling must not be negative");
    }
    const Vec2 home = missionPoint(terrain, mission.homeLat, mission.homeLon);
    out.return_clear = !zones.segmentBlocked(last, home, config.zone_margin_m);
    // The gradient limits only fill valleys, so the peak is the highest ground plus agl_m.
    const Profile back = buildProfile(terrain, {last, home}, profile);
    out.return_alt_m = back.points.front().alt;
    for (const ProfilePoint& pp : back.points) out.return_alt_m = std::max(out.return_alt_m, pp.alt);
    out.within_ceiling = back.within_ceiling;
    if (!out.ok()) {
      mission.items.clear();
      return out;
    }
    end.command = kMavCmdNavReturnToLaunch;
    end.frame = kMavFrameMission;
  }

  if (config.takeoff) mission.items.front().command = kMavCmdNavTakeoff;
  if (config.end != MissionEnd::None) mission.items.push_back(end);
  return out;
}

MissionPlan planMission(const Terrain& terrain, const ZoneSet& zones, Vec2 start, Vec2 goal,
                        PlannerKind kind, const PlannerConfig& planner, const ProfileConfig& profile,
                        const RrtParams& rrt, bool smooth) {
  checkProfileConfig(profile);
  PlannerConfig pc = planner;
  pc.agl_m = profile.agl_m;
  if (profile.max_altitude_m > 0.0) pc.max_altitude_m = profile.max_altitude_m;
  const PlanningContext ctx(terrain, zones, pc);

  MissionPlan out;
  out.result = plan(kind, ctx, start, goal, rrt);
  if (!out.result.found) return out;
  out.path = out.result.path;
  if (smooth) {
    out.path = smoothPath(ctx, out.path);
    out.result.length_m = pathLength(out.path);
    out.result.cost = ctx.pathCost(out.path);
  }
  out.profile = buildProfile(terrain, out.path, profile);
  out.exported = decimateProfile(out.profile);
  out.mission = buildMission(terrain, out.exported);
  return out;
}

}  // namespace uav
