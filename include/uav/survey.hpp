#pragma once

#include <cstddef>
#include <vector>

#include "uav/geo.hpp"
#include "uav/mission.hpp"
#include "uav/profile.hpp"
#include "uav/terrain.hpp"
#include "uav/zones.hpp"

namespace uav {

/// Upper bound on the number of survey lines, so a tiny spacing cannot exhaust memory.
constexpr std::size_t kMaxSurveyLines = 1000;

struct SurveyConfig {
  double spacing_m = 50.0;       ///< largest distance between neighbouring lines
  double heading_deg = 0.0;      ///< compass direction of the lines (0 = north, 90 = east)
  double zone_margin_m = 0.0;    ///< extra stand-off distance around no-fly zones
};

/// Back-and-forth (lawnmower) path over a simple polygon given in planar metres. Waypoints
/// 2i and 2i + 1 are the ends of line i. Every point of the polygon is within half a spacing
/// of a line, measured across the lines; to guarantee that, a line ending on a slanted edge
/// runs past it, up to where the edge leaves the strip the line covers.
///
/// Throws uav::Error for degenerate or self-intersecting polygons, and for concave polygons
/// that a line at this heading would leave and enter again.
[[nodiscard]] std::vector<Vec2> surveyPath(const std::vector<Vec2>& polygon, const SurveyConfig& config);

/// A leg of the survey path that touches a no-fly zone (or its margin).
struct SurveyConflict {
  std::size_t leg = 0;           ///< the leg joins path[leg] and path[leg + 1]
  Vec2 from;
  Vec2 to;
};

struct SurveyPlan {
  std::vector<Vec2> path;
  std::size_t lines = 0;
  double length_m = 0.0;                   ///< horizontal length, turns included
  std::vector<SurveyConflict> conflicts;
  Profile profile;                         ///< full-resolution profile, empty on a conflict
  Mission mission;                         ///< empty unless ok()

  /// True when no leg touches a no-fly zone and the profile stays below the ceiling.
  [[nodiscard]] bool ok() const { return conflicts.empty() && profile.within_ceiling; }
};

/// Survey path plus terrain-following profile (`profile.agl_m` is the survey height) and
/// mission. Legs are checked against the no-fly zones, never rerouted: a conflict or an
/// exceeded ceiling is reported and leaves the mission empty. The polygon and the path must
/// lie on the terrain.
[[nodiscard]] SurveyPlan planSurvey(const Terrain& terrain, const ZoneSet& zones, const std::vector<Vec2>& polygon,
                                    const SurveyConfig& survey, const ProfileConfig& profile);

}  // namespace uav
