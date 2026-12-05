#pragma once

#include <optional>
#include <vector>

#include "toros_gps_lock/types.hpp"

namespace toros_gps_lock {

class TargetSelector {
 public:
  TargetSelector() = default;

  /// Rakip listesinden en uygun hedefi secer; histerezis ile hedef ziplamasini onler.
  std::optional<EnemyTelemetry> selectTarget(
      const OwnState& own,
      const std::vector<EnemyTelemetry>& enemies,
      const GpsLockConfig& cfg);

  int32_t currentTargetId() const { return locked_team_id_; }
  int32_t lastCompletedTeamId() const { return last_completed_team_id_; }

  /// Sartname kurali: Basarili kilitlenme tamamlanan IHA'ya art arda tekrar kilitlenilmez.
  void markLockCompleted(int32_t team_id) {
    last_completed_team_id_ = team_id;
    if (locked_team_id_ == team_id) {
      locked_team_id_ = -1;
    }
  }
  void clearExcludedTarget() { last_completed_team_id_ = -1; }
  void reset() { locked_team_id_ = -1; }

 private:
  double scoreCandidate(
      const OwnState& own,
      const EnemyTelemetry& enemy,
      const GpsLockConfig& cfg) const;

  int32_t locked_team_id_{-1};
  int32_t last_completed_team_id_{-1};
};

}  // namespace toros_gps_lock
