#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "uav/mission.hpp"
#include "uav/terrain.hpp"

namespace uav {

/// Wind, airspeed, climb / descent rates, power and battery used by the energy estimate.
/// `climb_power_w` and `descent_power_w` of 0 mean "same as cruise". `battery_wh` of 0
/// disables the battery check. `wind_from_deg` is meteorological (0 = from the north,
/// 90 = from the east).
struct EnergyConfig {
  double airspeed_mps = 0.0;         ///< horizontal cruise airspeed, must be positive
  double climb_rate_mps = 3.0;       ///< vertical climb rate
  double descent_rate_mps = 2.0;     ///< vertical descent rate
  double wind_speed_mps = 0.0;       ///< constant wind speed
  double wind_from_deg = 0.0;        ///< direction the wind comes from, degrees
  double cruise_power_w = 0.0;       ///< electrical power in level cruise, must be positive
  double climb_power_w = 0.0;        ///< power while climbing, 0 selects `cruise_power_w`
  double descent_power_w = 0.0;      ///< power while descending, 0 selects `cruise_power_w`
  double battery_wh = 0.0;           ///< pack energy, 0 skips the battery check
  double reserve_fraction = 0.2;     ///< share of the pack kept unused, in [0, 1)
};

/// One flown segment of the estimate. `item_index` is the mission item this segment arrives at.
struct EnergyLeg {
  int item_index = 0;
  double distance_m = 0.0;       ///< 3D length of the segment
  double ground_speed_mps = 0.0; ///< 0 on a purely vertical segment
  double time_s = 0.0;
  double energy_wh = 0.0;
};

/// Outcome of estimateEnergy. `exceed_item` is -1 when the usable energy is never exceeded
/// (or when no battery is configured). `unflyable_leg` is -1 when every leg can be flown.
struct EnergyEstimate {
  std::vector<EnergyLeg> legs;
  double distance_m = 0.0;
  double time_s = 0.0;
  double energy_wh = 0.0;
  double usable_wh = 0.0;            ///< battery_wh * (1 - reserve_fraction), 0 without a battery
  double remaining_percent = 0.0;    ///< remaining share of `battery_wh`, 0 without a battery
  double min_ground_speed_mps = 0.0;
  double max_ground_speed_mps = 0.0;
  bool flyable = true;
  bool fits = true;                  ///< flyable, and within usable energy when a battery is set
  int exceed_item = -1;
  int unflyable_leg = -1;
  std::string message;               ///< empty when flyable and fitting
};

/// Throws uav::Error unless every field is finite and in range: positive airspeed, climb
/// rate, descent rate and cruise power; wind speed, climb / descent power and battery not
/// negative; reserve in [0, 1).
void checkEnergyConfig(const EnergyConfig& config);

/// Wind- and battery-aware time and energy of a finished mission.
///
/// The vehicle starts on the ground at home and flies home -> items in order. Takeoff,
/// landing and return-to-launch are included. An RTL item is expanded into the vertical
/// change to `return_alt_m` (the altitude addEndpoints computed), a straight flight home at
/// that altitude, and the descent to home ground. Vertical metres of takeoff, landing and
/// RTL are counted once: the climb leaves home altitude, a land item is the descent, and
/// RTL uses `return_alt_m` rather than the last waypoint altitude for the way back.
///
/// Horizontal ground speed follows the wind triangle
/// `gs = sqrt(Va^2 - cross^2) + tailwind` in the planner's east-north frame. If the
/// crosswind is at least the airspeed, or `gs <= 0.1`, the mission is not flyable and the
/// first such leg is reported. Segment time is the larger of horizontal / gs and the
/// vertical time (climb or descent at the configured rates). Climbing time
/// (`up / climb_rate`) is billed at climb power, descending time (`down / descent_rate`) at
/// descent power, and any remaining segment time at cruise power.
///
/// The model assumes constant wind, constant power per phase, no turns or acceleration,
/// and no battery temperature or voltage sag. `return_alt_m` is ignored unless the last
/// item is NAV_RETURN_TO_LAUNCH.
[[nodiscard]] EnergyEstimate estimateEnergy(const Mission& mission, const Terrain& terrain,
                                            const EnergyConfig& config, double return_alt_m = 0.0);

}  // namespace uav
