/// @file
/// decide(): the reroute rules. Documentation is in reroute_rules.h.
#include "route/reroute_rules.h"

namespace nav {

Vrst_reroute_plan decide(const Vrst_road_situation& s) {
  if (!s.found || s.motion.speed_kmh < kMovingKmh) return {Vrst_reroute_strategy::Any, std::nullopt};
  if (s.type == Vrst_road_type::Highway && s.motion.speed_kmh > kHighwayFastKmh)
    return {Vrst_reroute_strategy::Forward, std::nullopt};
  if (s.type == Vrst_road_type::Town) return {Vrst_reroute_strategy::NoUTurn, std::nullopt};
  for (Vrst_size i = 0; i < s.ahead.size(); ++i)
    if (s.ahead[i].kind == Vrst_road_event_kind::Roundabout && s.ahead[i].uturn_ok)
      return {Vrst_reroute_strategy::RoundaboutAhead, i};
  return {Vrst_reroute_strategy::Forward, std::nullopt};
}

}  // namespace nav
