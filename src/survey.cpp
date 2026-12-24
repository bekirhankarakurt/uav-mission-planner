#include "uav/survey.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

#include "uav/common.hpp"
#include "uav/planner.hpp"

namespace uav {

namespace {

constexpr double kToleranceM = 1e-6;

std::string edgeName(std::size_t i) { return "edge " + std::to_string(i + 1); }

void checkPolygon(const std::vector<Vec2>& pts) {
  const std::size_t n = pts.size();
  if (n < 3) throw Error("survey: polygon needs at least three points");
  for (const Vec2 p : pts) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) throw Error("survey: polygon points must be finite");
  }
  for (std::size_t i = 0; i < n; ++i) {
    if (distance(pts[i], pts[(i + 1) % n]) <= kToleranceM) {
      throw Error("survey: degenerate polygon, " + edgeName(i) + " has no length");
    }
  }
  for (std::size_t i = 0; i < n; ++i) {
    const Vec2 a = pts[i];
    const Vec2 b = pts[(i + 1) % n];
    const Vec2 c = pts[(i + 2) % n];
    if (pointSegmentDistance(a, b, c) <= kToleranceM || pointSegmentDistance(c, a, b) <= kToleranceM) {
      throw Error("survey: degenerate polygon, " + edgeName((i + 1) % n) + " folds back onto " + edgeName(i));
    }
  }
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = i + 2; j < n; ++j) {
      if (i == 0 && j == n - 1) continue;  // neighbours across the closing point
      if (segmentDistance(pts[i], pts[i + 1], pts[j], pts[(j + 1) % n]) <= kToleranceM) {
        throw Error("survey: self-intersecting polygon, " + edgeName(i) + " meets " + edgeName(j));
      }
    }
  }
}

/// True when every line of constant y meets the polygon in one piece, i.e. y rises once and
/// falls once around the ring.
bool monotoneInY(const std::vector<Vec2>& pts) {
  const auto lowest = std::min_element(pts.begin(), pts.end(), [](Vec2 a, Vec2 b) { return a.y < b.y; });
  const auto start = static_cast<std::size_t>(lowest - pts.begin());
  double ref = lowest->y;
  bool falling = false;
  for (std::size_t k = 1; k <= pts.size(); ++k) {
    const double y = pts[(start + k) % pts.size()].y;
    if (std::fabs(y - ref) <= kToleranceM) continue;
    if (y < ref) {
      falling = true;
    } else if (falling) {
      return false;
    }
    ref = y;
  }
  return true;
}

bool onTerrain(const Terrain& terrain, Vec2 p) {
  return p.x >= -kToleranceM && p.y >= -kToleranceM && p.x <= terrain.widthM() + kToleranceM &&
         p.y <= terrain.heightM() + kToleranceM;
}

void checkProfileConfig(const ProfileConfig& cfg) {
  if (!std::isfinite(cfg.agl_m) || cfg.agl_m <= 0.0) throw Error("survey: height above ground must be positive");
  if (!std::isfinite(cfg.max_climb_gradient) || cfg.max_climb_gradient <= 0.0 ||
      !std::isfinite(cfg.max_descent_gradient) || cfg.max_descent_gradient <= 0.0) {
    throw Error("survey: gradient limits must be positive");
  }
  if (!std::isfinite(cfg.max_altitude_m) || cfg.max_altitude_m < 0.0) {
    throw Error("survey: altitude ceiling must not be negative");
  }
}

}  // namespace

std::vector<Vec2> surveyPath(const std::vector<Vec2>& polygon, const SurveyConfig& cfg) {
  if (!std::isfinite(cfg.spacing_m) || cfg.spacing_m <= 0.0) throw Error("survey: line spacing must be positive");
  if (!std::isfinite(cfg.heading_deg)) throw Error("survey: heading must be finite");
  checkPolygon(polygon);

  // Work in a frame whose x axis runs along the lines and whose y axis points to their right.
  const double h = deg2rad(cfg.heading_deg);
  const Vec2 along(std::sin(h), std::cos(h));
  const Vec2 across(std::cos(h), -std::sin(h));
  std::vector<Vec2> pts;
  pts.reserve(polygon.size());
  for (const Vec2 p : polygon) {
    pts.emplace_back(p.x * along.x + p.y * along.y, p.x * across.x + p.y * across.y);
  }
  if (!monotoneInY(pts)) {
    throw Error("survey: concave polygon would split a line at this heading; change the heading or divide the area");
  }

  double lo = pts.front().y;
  double hi = lo;
  for (const Vec2 p : pts) {
    lo = std::min(lo, p.y);
    hi = std::max(hi, p.y);
  }
  const double extent = hi - lo;
  const double count = std::max(1.0, std::ceil((extent - kToleranceM) / cfg.spacing_m));
  if (count > static_cast<double>(kMaxSurveyLines)) {
    throw Error("survey: spacing needs more than " + std::to_string(kMaxSurveyLines) + " lines");
  }
  const auto lines = static_cast<std::size_t>(count);
  const double first = lo + 0.5 * (extent - (count - 1.0) * cfg.spacing_m);
  const double half = 0.5 * cfg.spacing_m;

  std::vector<Vec2> path;
  path.reserve(2 * lines);
  for (std::size_t i = 0; i < lines; ++i) {
    const double y = first + static_cast<double>(i) * cfg.spacing_m;
    // Extent along the line of the part of the polygon inside the strip y +- half.
    double from = std::numeric_limits<double>::infinity();
    double to = -from;
    for (std::size_t k = 0; k < pts.size(); ++k) {
      Vec2 a = pts[k];
      Vec2 b = pts[(k + 1) % pts.size()];
      if (a.y > b.y) std::swap(a, b);
      if (b.y < y - half || a.y > y + half) continue;
      auto xAt = [&](double level) {
        return b.y > a.y ? a.x + (b.x - a.x) * std::clamp((level - a.y) / (b.y - a.y), 0.0, 1.0) : a.x;
      };
      const double x1 = xAt(y - half);
      const double x2 = b.y > a.y ? xAt(y + half) : b.x;
      from = std::min({from, x1, x2});
      to = std::max({to, x1, x2});
    }
    if (i % 2 != 0) std::swap(from, to);
    path.push_back(along * from + across * y);
    path.push_back(along * to + across * y);
  }
  return path;
}

SurveyPlan planSurvey(const Terrain& terrain, const ZoneSet& zones, const std::vector<Vec2>& polygon,
                      const SurveyConfig& survey, const ProfileConfig& profile) {
  if (!std::isfinite(survey.zone_margin_m) || survey.zone_margin_m < 0.0) {
    throw Error("survey: zone margin must not be negative");
  }
  checkProfileConfig(profile);

  SurveyPlan out;
  out.path = surveyPath(polygon, survey);
  for (const Vec2 p : polygon) {
    if (!onTerrain(terrain, p)) throw Error("survey: polygon reaches outside the terrain");
  }
  for (const Vec2 p : out.path) {
    if (!onTerrain(terrain, p)) throw Error("survey: a line runs past a slanted edge and off the terrain");
  }
  out.lines = out.path.size() / 2;
  out.length_m = pathLength(out.path);
  for (std::size_t i = 0; i + 1 < out.path.size(); ++i) {
    if (zones.segmentBlocked(out.path[i], out.path[i + 1], survey.zone_margin_m)) {
      out.conflicts.push_back({i, out.path[i], out.path[i + 1]});
    }
  }
  if (!out.conflicts.empty()) return out;

  out.profile = buildProfile(terrain, out.path, profile);
  if (out.profile.within_ceiling) out.mission = buildMission(terrain, decimateProfile(out.profile));
  return out;
}

}  // namespace uav
