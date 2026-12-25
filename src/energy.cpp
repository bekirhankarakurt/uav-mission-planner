#include "uav/energy.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "uav/common.hpp"
#include "uav/geo.hpp"

namespace uav {

namespace {

constexpr double kMinGroundSpeedMps = 0.1;
constexpr double kZeroM = 1e-9;

struct Sample {
  Vec2 p;
  double alt = 0.0;
};

bool finite3(double a, double b, double c) {
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}

Sample homeSample(const Mission& mission, const Terrain& terrain) {
  if (!finite3(mission.homeLat, mission.homeLon, mission.homeAlt)) {
    throw Error("energy: home position must be finite");
  }
  Sample s;
  s.p = terrain.toXY(LatLon(mission.homeLat, mission.homeLon));
  s.alt = mission.homeAlt;
  return s;
}

Sample itemSample(const MissionItem& item, const Terrain& terrain) {
  if (!finite3(item.lat, item.lon, item.alt)) throw Error("energy: mission item position must be finite");
  Sample s;
  s.p = terrain.toXY(LatLon(item.lat, item.lon));
  s.alt = item.alt;
  return s;
}

/// Wind velocity in the east-north frame (the direction the air is moving).
Vec2 windVelocity(const EnergyConfig& cfg) {
  const double from = deg2rad(cfg.wind_from_deg);
  return Vec2(-cfg.wind_speed_mps * std::sin(from), -cfg.wind_speed_mps * std::cos(from));
}

double billedEnergyWh(double time_s, double vertical_s, double vertical_power_w, double cruise_power_w) {
  const double cruise_s = std::max(0.0, time_s - vertical_s);
  return (vertical_s * vertical_power_w + cruise_s * cruise_power_w) / 3600.0;
}

}  // namespace

void checkEnergyConfig(const EnergyConfig& cfg) {
  if (!std::isfinite(cfg.airspeed_mps) || cfg.airspeed_mps <= 0.0) {
    throw Error("energy: airspeed must be positive and finite");
  }
  if (!std::isfinite(cfg.climb_rate_mps) || cfg.climb_rate_mps <= 0.0 || !std::isfinite(cfg.descent_rate_mps) ||
      cfg.descent_rate_mps <= 0.0) {
    throw Error("energy: climb and descent rates must be positive and finite");
  }
  if (!std::isfinite(cfg.wind_speed_mps) || cfg.wind_speed_mps < 0.0) {
    throw Error("energy: wind speed must be finite and not negative");
  }
  if (!std::isfinite(cfg.wind_from_deg)) throw Error("energy: wind direction must be finite");
  if (!std::isfinite(cfg.cruise_power_w) || cfg.cruise_power_w <= 0.0) {
    throw Error("energy: cruise power must be positive and finite");
  }
  if (!std::isfinite(cfg.climb_power_w) || cfg.climb_power_w < 0.0 || !std::isfinite(cfg.descent_power_w) ||
      cfg.descent_power_w < 0.0) {
    throw Error("energy: climb and descent power must be finite and not negative");
  }
  if (!std::isfinite(cfg.battery_wh) || cfg.battery_wh < 0.0) {
    throw Error("energy: battery energy must be finite and not negative");
  }
  if (!std::isfinite(cfg.reserve_fraction) || cfg.reserve_fraction < 0.0 || cfg.reserve_fraction >= 1.0) {
    throw Error("energy: reserve fraction must be in [0, 1)");
  }
}

EnergyEstimate estimateEnergy(const Mission& mission, const Terrain& terrain, const EnergyConfig& config,
                              double return_alt_m) {
  checkEnergyConfig(config);
  if (mission.items.empty()) throw Error("energy: mission has no items");

  const double climb_power = config.climb_power_w > 0.0 ? config.climb_power_w : config.cruise_power_w;
  const double descent_power = config.descent_power_w > 0.0 ? config.descent_power_w : config.cruise_power_w;
  const Vec2 wind = windVelocity(config);

  EnergyEstimate out;
  out.usable_wh = config.battery_wh > 0.0 ? config.battery_wh * (1.0 - config.reserve_fraction) : 0.0;

  Sample prev = homeSample(mission, terrain);
  bool haveHorizontal = false;

  auto appendLeg = [&](const Sample& next, int item_index) {
    const double dx = next.p.x - prev.p.x;
    const double dy = next.p.y - prev.p.y;
    const double horiz = std::hypot(dx, dy);
    const double dz = next.alt - prev.alt;
    const double up = std::max(0.0, dz);
    const double down = std::max(0.0, -dz);
    if (horiz <= kZeroM && up <= kZeroM && down <= kZeroM) {
      prev = next;
      return;
    }

    EnergyLeg leg;
    leg.item_index = item_index;
    leg.distance_m = std::hypot(horiz, dz);

    double gs = 0.0;
    double t_horiz = 0.0;
    if (horiz > kZeroM) {
      const double te = dx / horiz;
      const double tn = dy / horiz;
      const double tailwind = wind.x * te + wind.y * tn;
      const double cross = std::fabs(wind.x * tn - wind.y * te);
      if (cross >= config.airspeed_mps) {
        out.flyable = false;
        out.unflyable_leg = static_cast<int>(out.legs.size());
        out.message = "leg " + std::to_string(out.legs.size() + 1) + " cannot hold the track in this wind";
        gs = 0.0;
      } else {
        gs = std::sqrt(config.airspeed_mps * config.airspeed_mps - cross * cross) + tailwind;
        if (gs <= kMinGroundSpeedMps) {
          out.flyable = false;
          out.unflyable_leg = static_cast<int>(out.legs.size());
          out.message = "leg " + std::to_string(out.legs.size() + 1) + " cannot make progress against this wind";
        }
      }
      t_horiz = gs > kMinGroundSpeedMps ? horiz / gs : 0.0;
      if (!haveHorizontal) {
        out.min_ground_speed_mps = gs;
        out.max_ground_speed_mps = gs;
        haveHorizontal = true;
      } else {
        out.min_ground_speed_mps = std::min(out.min_ground_speed_mps, gs);
        out.max_ground_speed_mps = std::max(out.max_ground_speed_mps, gs);
      }
    }
    leg.ground_speed_mps = gs;

    const double t_up = up > kZeroM ? up / config.climb_rate_mps : 0.0;
    const double t_down = down > kZeroM ? down / config.descent_rate_mps : 0.0;
    const double t_vert = t_up + t_down;
    if (out.flyable || horiz <= kZeroM) {
      leg.time_s = std::max(t_horiz, t_vert);
    } else {
      leg.time_s = t_vert;
    }

    if (up > kZeroM) {
      leg.energy_wh = billedEnergyWh(leg.time_s, t_up, climb_power, config.cruise_power_w);
    } else if (down > kZeroM) {
      leg.energy_wh = billedEnergyWh(leg.time_s, t_down, descent_power, config.cruise_power_w);
    } else {
      leg.energy_wh = leg.time_s * config.cruise_power_w / 3600.0;
    }

    out.legs.push_back(leg);
    out.distance_m += leg.distance_m;
    out.time_s += leg.time_s;
    out.energy_wh += leg.energy_wh;
    if (config.battery_wh > 0.0 && out.exceed_item < 0 && out.energy_wh > out.usable_wh + 1e-12) {
      out.exceed_item = item_index;
    }
    prev = next;
  };

  const std::size_t n = mission.items.size();
  for (std::size_t i = 0; i < n; ++i) {
    const MissionItem& item = mission.items[i];
    const int index = static_cast<int>(i);
    if (item.command == kMavCmdNavReturnToLaunch) {
      if (i + 1 != n) throw Error("energy: return-to-launch must be the last mission item");
      if (!std::isfinite(return_alt_m)) throw Error("energy: return altitude must be finite");
      Sample at_return = prev;
      at_return.alt = return_alt_m;
      appendLeg(at_return, index);
      if (!out.flyable) break;
      Sample home = homeSample(mission, terrain);
      home.alt = return_alt_m;
      appendLeg(home, index);
      if (!out.flyable) break;
      home.alt = mission.homeAlt;
      appendLeg(home, index);
      break;
    }
    if (item.frame == kMavFrameMission) throw Error("energy: mission item has no position");
    appendLeg(itemSample(item, terrain), index);
    if (!out.flyable) break;
  }

  if (config.battery_wh > 0.0) {
    out.remaining_percent = 100.0 * (config.battery_wh - out.energy_wh) / config.battery_wh;
  }
  out.fits = out.flyable && (config.battery_wh <= 0.0 || out.energy_wh <= out.usable_wh + 1e-12);
  if (out.flyable && !out.fits) {
    out.message = "mission needs more energy than the usable battery";
  }
  return out;
}

}  // namespace uav
