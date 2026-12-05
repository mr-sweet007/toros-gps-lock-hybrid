#include "toros_gps_lock/target_selector.hpp"

#include <algorithm>
#include <cmath>

#include "toros_gps_lock/geo_utils.hpp"

namespace toros_gps_lock {

double TargetSelector::scoreCandidate(
    const OwnState& own,
    const EnemyTelemetry& enemy,
    const GpsLockConfig& cfg) const {
  const double d3 = geo::distance3dM(
      own.lat_deg, own.lon_deg, own.alt_rel_m,
      enemy.iha_enlem, enemy.iha_boylam, enemy.iha_irtifa);

  if (d3 > cfg.max_Engagement_dist_m) {
    return -1.0;
  }

  // 1. Mesafe puani (yakin olana yuksek puan)
  const double dist_score = 1.0 / (1.0 + d3 / 350.0);

  // 2. Irtifa farki puani
  const double alt_diff = std::abs(enemy.iha_irtifa - own.alt_rel_m);
  const double alt_score = 1.0 / (1.0 + alt_diff / 60.0);

  // 3. Yonelim / Kuyruk avantaji puani
  const double bearing_to_enemy =
      geo::bearingDeg(own.lat_deg, own.lon_deg, enemy.iha_enlem, enemy.iha_boylam);
  const double tail_align =
      1.0 - std::abs(geo::wrapDeg180(bearing_to_enemy - enemy.iha_yonelme)) / 180.0;
  const double hdg_align =
      1.0 - std::abs(geo::wrapDeg180(own.heading_deg - enemy.iha_yonelme)) / 180.0;
  const double aspect_score = 0.60 * tail_align + 0.40 * hdg_align;

  // 4. Veri tazeligi (`zaman_farki` dusuk olana yuksek puan)
  const double max_stale = static_cast<double>(std::max(1, cfg.max_stale_ms));
  const double fresh_score =
      1.0 - std::clamp(static_cast<double>(enemy.zaman_farki_ms) / max_stale, 0.0, 1.0);

  double total = 0.45 * dist_score + 0.25 * aspect_score + 0.15 * alt_score + 0.15 * fresh_score;

  // Histerezis: Mevcut kilitli hedefi koruyarak >=30 sn kesintisiz takibi destekle
  if (enemy.takim_numarasi == locked_team_id_) {
    total *= (1.0 + cfg.hysteresis_bonus);
  }

  return total;
}

std::optional<EnemyTelemetry> TargetSelector::selectTarget(
    const OwnState& own,
    const std::vector<EnemyTelemetry>& enemies,
    const GpsLockConfig& cfg) {
  if (!own.valid || enemies.empty()) {
    locked_team_id_ = -1;
    return std::nullopt;
  }

  double best_score = -1.0;
  std::optional<EnemyTelemetry> best_enemy;

  for (const auto& e : enemies) {
    if (e.takim_numarasi == cfg.own_team_id || e.takim_numarasi <= 0) {
      continue;
    }
    // Sartname kurali: Art arda ayni IHA'ya iki kez kilitlenilemez
    if (e.takim_numarasi == last_completed_team_id_) {
      continue;
    }
    if (e.zaman_farki_ms < 0 || e.zaman_farki_ms > cfg.max_stale_ms) {
      continue;
    }
    if (std::abs(e.iha_enlem) > 90.0 || std::abs(e.iha_boylam) > 180.0) {
      continue;
    }

    const double s = scoreCandidate(own, e, cfg);
    if (s > best_score) {
      best_score = s;
      best_enemy = e;
    }
  }

  if (best_enemy.has_value()) {
    locked_team_id_ = best_enemy->takim_numarasi;
  } else {
    locked_team_id_ = -1;
  }
  return best_enemy;
}

}  // namespace toros_gps_lock
