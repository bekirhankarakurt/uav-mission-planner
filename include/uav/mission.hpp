#pragma once

#include <string>
#include <vector>

#include "uav/planner.hpp"
#include "uav/profile.hpp"
#include "uav/terrain.hpp"
#include "uav/zones.hpp"

namespace uav {

constexpr int kMavCmdNavWaypoint = 16;
constexpr int kMavCmdNavReturnToLaunch = 20;
constexpr int kMavCmdNavLand = 21;
constexpr int kMavCmdNavTakeoff = 22;
constexpr int kMavFrameGlobal = 0;               ///< altitude is MSL
constexpr int kMavFrameMission = 2;              ///< the item has no position
constexpr int kMavFrameGlobalRelativeAlt = 3;

/// One MAVLink-style mission item (MISSION_ITEM semantics, degrees / metres).
struct MissionItem {
  int command = kMavCmdNavWaypoint;
  int frame = kMavFrameGlobal;
  double param1 = 0.0;
  double param2 = 0.0;
  double param3 = 0.0;
  double param4 = 0.0;
  double lat = 0.0;
  double lon = 0.0;
  double alt = 0.0;
  bool autocontinue = true;
};

struct Mission {
  double homeLat = 0.0;
  double homeLon = 0.0;
  double homeAlt = 0.0;
  std::vector<MissionItem> items;
};

/// Turn an altitude profile into waypoint items (MSL altitudes) with the home at the start.
[[nodiscard]] Mission buildMission(const Terrain& terrain, const Profile& profile);

/// What the vehicle does after the last waypoint.
enum class MissionEnd {
  None,             ///< nothing is added
  Land,             ///< land at the last waypoint
  ReturnToLaunch,   ///< fly straight back to the home position and land there
};

/// "none", "land" or "rtl"; throws uav::Error for anything else.
[[nodiscard]] MissionEnd parseMissionEnd(const std::string& name);

struct EndpointConfig {
  bool takeoff = false;          ///< turn the first waypoint, which is above home, into a takeoff
  MissionEnd end = MissionEnd::None;
  double zone_margin_m = 0.0;    ///< stand-off distance around no-fly zones on the return leg
};

/// Outcome of addEndpoints. Only MissionEnd::ReturnToLaunch can fail or set `return_alt_m`.
struct EndpointResult {
  bool return_clear = true;      ///< the straight line back to home touches no no-fly zone
  bool within_ceiling = true;    ///< `return_alt_m` is not above the ceiling
  double return_alt_m = 0.0;     ///< lowest MSL altitude that keeps `agl_m` on the way back

  [[nodiscard]] bool ok() const { return return_clear && within_ceiling; }
};

/// Add takeoff and landing or return-to-launch items to a mission of MSL waypoints. The
/// return leg is flown by the autopilot at its own return altitude, so it is checked here
/// (`agl_m`, `sample_m` and `max_altitude_m` of `profile` apply) and `return_alt_m` tells how
/// high that altitude has to be. When the result is not ok() the mission items are cleared.
[[nodiscard]] EndpointResult addEndpoints(Mission& mission, const Terrain& terrain, const ZoneSet& zones,
                                          const EndpointConfig& config, const ProfileConfig& profile);

struct MissionPlan {
  PlanResult result;
  std::vector<Vec2> path;     ///< final planar path (after optional smoothing)
  Profile profile;            ///< full-resolution altitude profile
  Profile exported;           ///< decimated profile used for the mission
  Mission mission;
};

/// Plan, optionally smooth, add the altitude profile and build the mission.
/// `result.found` is false (and the rest empty) when no path exists.
[[nodiscard]] MissionPlan planMission(const Terrain& terrain, const ZoneSet& zones, Vec2 start, Vec2 goal,
                                      PlannerKind kind, const PlannerConfig& planner,
                                      const ProfileConfig& profile, const RrtParams& rrt, bool smooth);

}  // namespace uav
