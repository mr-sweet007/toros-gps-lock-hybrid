#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <unordered_map>
#include <vector>

#include "toros_gps_lock/target_selector.hpp"
#include "toros_gps_lock/types.hpp"

namespace toros_gps_lock {

/// Hibrit modelin durum makinesi fazlari (pilot guvenligi + failsafe)
enum class HybridPhase {
  kWaiting,       // Veri / kalkis bekleniyor
  kTracking,      // 20 Hz dogrudan yatis + 2 Hz hiz/irtifa aktif takip
  kOutOfArea,     // Ucus alani (geofence) siniri asildi -> merkeze donus
  kPilotControl,  // Pilot GUIDED disina aldi: komut durur, asla geri cekmez
  kTargetLost     // Hedef telemetrisi kesildi: guvenli Loiter
};

/// Hibrit modelin birlesik ayar yapisi
struct HybridConfig {
  GpsLockConfig competition{};  // TEKNOFEST hedef secimi, geofence, kilit yasagi

  // --- Ruzgar ve Hava Kutlesi CTRV Tahmincisi (iha-gps-takip) ---
  double wind_filter_tau_s{5.0};
  double turn_horizon_s{2.0};          // Donus en fazla 2 s ileri tasinir
  double max_climb_horizon_s{3.0};
  double roll_weight{0.7};             // 0.7 yatis + 0.3 yon degisimi fuzyonu
  double max_turn_rate_rad_s{0.7854};  // 45 deg/s
  double gps_sigma_m{2.0};             // Taban GPS belirsizligi [m]
  double smoothing_tau_s{0.7};         // Yeni pakette sicrama sonumleme [s]
  double error_rise_alpha{0.35};       // Belirsizlik artarken hizli tepki
  double error_decay_alpha{0.08};      // Belirsizlik azalirken yavas sonum
  double max_uncertainty_m{45.0};

  // --- Kinematik Aykiri Veri Kapisi (Outlier Rejection / Glitch Korumasi) ---
  double max_horiz_speed_ms{55.0};     // Fiziksel yatay hiz ust siniri [m/s]
  double max_vert_speed_ms{15.0};      // Fiziksel dikey hiz ust siniri [m/s]
  double outlier_pos_margin_m{20.0};   // Yatay GPS gurultu payi [m]
  double outlier_alt_margin_m{12.0};   // Dikey irtifa gurultu payi [m]
  int outlier_confirm_count{2};        // Art arda 2 tutarli paket gelirse kabul et

  // --- Yanal Gudum: Modifiye L1 + Sonumlu LOS + Dogrudan Yatis ---
  double l1_min_m{38.0};               // Duz ucus S-salinimini onleyen taban L1
  double l1_max_m{120.0};
  double l1_ratio{1.0};
  double los_rate_gain{0.85};          // Gorus hatti donus hizi ileri besleme kazanci
  double los_rate_max_rad_s{0.5};
  double max_roll_deg{45.0};
  double roll_filter_tau_s{0.20};      // Yatis alcak geciren filtre [s]
  double reverse_hysteresis_deg{155.0};

  // --- Kamera-Bilincli + Belirsizlige Gore Dinamik Takip Mesafesi ---
  double min_follow_dist_m{18.0};
  double max_follow_dist_m{60.0};
  double uncertainty_deadband_m{3.0};
  double uncertainty_dist_gain{1.0};
  double far_distance_m{150.0};
  double speed_gain{0.28};
  double turn_min_airspeed_ms{15.0};   // >25 deg yatista stol / yuk faktoru korumasi

  // --- TECS Ongorulu Irtifa ve Son-Care (Gevsek) Acil Carpisma Onleme ---
  double alt_lead_s{1.5};
  double cpa_horizon_s{2.0};                // Sadece acil kafa-kafaya son 2 s kontrolu
  double separation_dist_m{8.0};            // Sadece 8 m altinda acil devreye girer
  double separation_alt_m{8.0};             // Yumusak +-8 m dikey ayrisma
  double separation_uncertainty_gain{0.35}; // Dusuk belirsizlik payi (erken tetiklemeyi keser)
  double separation_min_hold_s{3.0};        // Kisa 3 s tutma (kilide hizli donus)
  double separation_release_factor{1.5};
  double min_closing_rate_for_sep_ms{4.0};  // Sadece hizli kapanmada (>4 m/s) tetiklenir
  double tail_sep_max_range_m{10.0};        // Kuyruk takibinde 10 m ustunde hic karismaz
};

/// Hibrit modelin 20 Hz cikti komutu (dogrudan yatis + failsafe waypoint)
struct HybridCommand {
  HybridPhase phase{HybridPhase::kWaiting};
  CommandMode mode{CommandMode::kLoiter};
  bool use_direct_roll{false};        // true -> SET_ATTITUDE_TARGET, false -> DO_REPOSITION/LOITER
  int32_t selected_team_id{-1};

  // 20 Hz dogrudan yatis cikisi
  double roll_cmd_rad{0.0};
  // 2 Hz hiz & irtifa cikisi
  double airspeed_cmd_ms{16.0};
  double alt_cmd_rel_m{65.0};

  // Saha siniri / failsafe icin guvenli donus noktasi (MAV_CMD_DO_REPOSITION)
  double safe_lat_deg{0.0};
  double safe_lon_deg{0.0};

  // Telemetri / dogrulama metrikleri
  double estimated_range_2d_m{0.0};
  double estimated_range_3d_m{0.0};
  double dynamic_follow_dist_m{20.0};
  double uncertainty_m{2.0};
  double cpa_dist_m{999.0};
  double wind_n_ms{0.0};
  double wind_e_ms{0.0};
  bool separation_active{false};
  bool lateral_avoid_active{false};
  bool out_of_area_active{false};
  std::string reason;
};

/// Her bir rakip IHA icin hafizali Hava-Kutlesi CTRV + Adaptif Belirsizlik Tahmincisi
class AdaptiveAirMassPredictor {
 public:
  explicit AdaptiveAirMassPredictor(const HybridConfig& cfg = HybridConfig{});

  void setWind(double wind_n, double wind_e);
  void addMeasurement(const EnemyTelemetry& pkt, double rx_time_sec,
                      double ref_lat_deg, double ref_lon_deg);
  PredictedTarget predict(double query_time_sec, double ref_lat_deg, double ref_lon_deg) const;
  bool hasData() const { return have_; }
  double lastRxTime() const { return last_rx_sec_; }
  double lastMeasTime() const { return have_ ? cur_.t_meas : -1e9; }
  uint64_t rejectedOutlierCount() const { return rejected_outliers_; }

  static void propagateArc(double& n, double& e, double& heading,
                           double speed, double omega, double dt);

 private:
  struct Snapshot {
    double t_meas{0.0};
    double n{0.0};
    double e{0.0};
    double alt{0.0};
    double air_heading{0.0};
    double airspeed{15.0};
    double climb{0.0};
    double turn_rate{0.0};
  };

  static constexpr int kMaxHorizonSec = 5;

  void resetErrorStats();
  void updateErrorStats(double n, double e, double t_meas);
  double uncertaintyAt(double age_sec) const;
  void extrapolate(const Snapshot& s, double t, double& out_n, double& out_e,
                   double& out_alt, double& out_vn, double& out_ve,
                   double& out_hdg) const;

  HybridConfig cfg_;
  double wind_n_{0.0};
  double wind_e_{0.0};
  bool have_{false};
  double last_rx_sec_{-1e9};
  int32_t team_id_{-1};
  Snapshot cur_{};
  std::deque<Snapshot> history_;
  double err_ms_[kMaxHorizonSec + 1]{};
  double jump_n_{0.0};
  double jump_e_{0.0};
  double t_jump_{-1e9};
  int consecutive_outliers_{0};
  uint64_t rejected_outliers_{0};
};

/// Birlesik Hibrit GPS Lock Motoru:
///   toros-gps-lock (Sunucu semasi, Coklu Hedef Secimi, Art Arda Kilit Yasagi, Kamera Mesafesi)
/// + iha-gps-takip  (Ruzgar Kestirimi, Adaptif CTRV Tahminci, 20 Hz L1+LOS Yatis, 4 s CPA)
class HybridGpsLockModel {
 public:
  explicit HybridGpsLockModel(const HybridConfig& cfg = HybridConfig{});

  void updateEnemies(const std::vector<EnemyTelemetry>& enemies, double now_sec);
  void markLockCompleted(int32_t team_id);
  void resetController(double current_roll_rad);

  /// 20 Hz ana adim fonksiyonu.
  /// `in_guided_mode`: ucak su an ArduPlane GUIDED modunda mi? (Pilot guvenligi icin)
  HybridCommand step(const OwnState& own, bool in_guided_mode, double now_sec, double dt_sec);

  int32_t lockedTargetId() const { return selector_.currentTargetId(); }
  int32_t lastCompletedLockTeamId() const { return selector_.lastCompletedTeamId(); }
  uint64_t totalRejectedOutliers() const;

 private:
  double computeClosestApproach(const OwnState& own, double own_n, double own_e,
                                const AdaptiveAirMassPredictor& pred,
                                double now_sec) const;
  double computeCameraIdealRange() const;

  HybridConfig cfg_;
  TargetSelector selector_;

  bool ref_valid_{false};
  double ref_lat_deg_{0.0};
  double ref_lon_deg_{0.0};

  std::vector<EnemyTelemetry> latest_enemies_;
  std::unordered_map<int32_t, AdaptiveAirMassPredictor> predictors_;
  double last_enemy_update_sec_{-1e9};

  // Ruzgar ve kontrolcu ic durumlari
  double wind_n_{0.0};
  double wind_e_{0.0};
  double roll_filt_rad_{0.0};
  int turn_sign_{1};

  // Carpisma onleme kilitli durumlari
  bool separation_{false};
  double t_separation_{-1e9};
  int separation_dir_{1};
  bool avoiding_{false};
  int avoid_dir_{1};

  // Durum makinesi
  HybridPhase phase_{HybridPhase::kWaiting};
  bool entered_tracking_once_{false};
};

}  // namespace toros_gps_lock
