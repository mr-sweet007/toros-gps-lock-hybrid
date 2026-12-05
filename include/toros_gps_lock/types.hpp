#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace toros_gps_lock {

/// Kendi IHA'mizin anlik durumu (MAVLink / MAVROS2 uzerinden okunan)
struct OwnState {
  double lat_deg{0.0};
  double lon_deg{0.0};
  double alt_rel_m{0.0};     // Yere gore yukseklik (iha_irtifa ile ayni referans)
  double pitch_deg{0.0};     // -90 .. +90
  double heading_deg{0.0};   // 0 .. 360 (Kuzey = 0, saat yonunde)
  double roll_deg{0.0};      // -90 .. +90
  double groundspeed_ms{0.0};
  double airspeed_ms{0.0};
  double vn_ms{0.0};         // NED Kuzey yer hizi (tam 2B ruzgar kestirimi icin)
  double ve_ms{0.0};         // NED Dogu yer hizi (tam 2B ruzgar kestirimi icin)
  bool has_vel_ne{false};    // true ise vn_ms/ve_ms kullanilir
  double timestamp_sec{0.0};
  bool valid{false};
};

/// TEKNOFEST 2026 Haberlesme Dokumani Bolum 7.3 `konumBilgileri` elemani
struct EnemyTelemetry {
  int32_t takim_numarasi{0};
  double iha_enlem{0.0};
  double iha_boylam{0.0};
  double iha_irtifa{0.0};     // Yere gore metre (AGL / Relative Alt)
  double iha_dikilme{0.0};    // Derece (-90..+90)
  double iha_yonelme{0.0};    // Derece (0..360)
  double iha_yatis{0.0};      // Derece (-90..+90)
  double iha_hizi{0.0};       // m/s (dokumanda cevap alani `iha_hizi`)
  int32_t zaman_farki_ms{0};  // Sunucu saati ile veri arasindaki fark (ms)
};

struct GeoPoint {
  double lat_deg{0.0};
  double lon_deg{0.0};
};

enum class CommandMode {
  kGuided,
  kLoiter
};

/// Tahmin edilen rakip durumu (gecikme telafisi + CTRV ileri projeksiyonu)
struct PredictedTarget {
  int32_t team_id{-1};
  // Gecikme telafisi yapilmis "su anki" tahmini rakip konumu:
  double current_lat_deg{0.0};
  double current_lon_deg{0.0};
  double current_alt_m{0.0};
  double current_heading_deg{0.0};
  // Lead suresi kadar ileri projeksiyon (onleme noktasi):
  double lead_lat_deg{0.0};
  double lead_lon_deg{0.0};
  double lead_alt_m{0.0};
  double speed_ms{0.0};
  double turn_rate_rad_s{0.0};
  double climb_rate_ms{0.0};     // Hedefin dikey tirmanma/alcalma hizi (m/s)
  double uncertainty_m{0.0};     // Gecikme ve manevraya bagli konum belirsizligi (m)
  bool valid{false};
};

/// ArduPlane'e gonderilecek guvenli cikti komutu
struct GuidanceCommand {
  CommandMode mode{CommandMode::kLoiter};
  int32_t selected_team_id{-1};
  double target_lat_deg{0.0};
  double target_lon_deg{0.0};
  double target_alt_rel_m{60.0};
  double target_speed_ms{18.0};
  double estimated_distance_3d_m{0.0};
  bool altitude_clamped{false};
  bool speed_clamped{false};
  std::string reason;
};

/// Tum ayarlanabilir GPS Lock parametreleri (ROS 2 YAML veya CLI uzerinden yuklenir)
struct GpsLockConfig {
  int32_t own_team_id{1};
  int32_t max_stale_ms{3000};          // zaman_farki > 3000 ms olan bayat verileri ele
  double telemetry_timeout_sec{3.5};   // Sunucu paketi gelmezse LOITER failsafe

  // Hedef secimi agirliklari ve histerezis
  double hysteresis_bonus{0.25};       // Mevcut secili hedefe %25 skor bonusu
  double max_Engagement_dist_m{2500.0};

  // Gecikme telafisi ve CTRV / Lead Pursuit
  double max_lead_time_sec{2.2};       // Uzaktayken maksimum ongorulu takip suresi
  double min_lead_time_sec{0.3};       // Yakindayken minimum lead suresi

  // ArduPlane L1 / Loiter davranisina ozel Teget Telafili LOS Ray ve Kamera-Bilincli PD Hiz Kontrolu
  double wp_loiter_rad_m{20.0};        // ArduPlane WP_LOITER_RAD parametresi
  double carrot_lookahead_m{260.0};    // Teget acisini kucultmek icin uzun LOS isini
  double desired_standoff_m{18.0};     // Genel hedef takip mesafesi (~18 m)
  double camera_hfov_deg{85.0};        // Takipci kamerasinin yatay gorus acisi (derece)
  double target_wingspan_m{1.60};      // Hedef IHA kanat acikligi tahmini (m)
  double desired_frame_coverage{0.060};// Hedeflenen kamera genislik kaplama orani (%6.0)
  double close_pursuit_dist_m{160.0};  // Bu mesafenin altinda LOS Ray + yumusak hiz esleme
  double speed_kp{0.22};               // Yumusak ama diri mesafe hatasi oransal kazanci (1/s)
  double speed_kd{0.0};                // TECS ile faz cakismasini onlemek icin 0.0
  double collision_avoid_dist_m{11.0}; // Cok yaklasilirsa dikey ofset birak
  double collision_alt_offset_m{5.0};

  // Guvenlik sinirlari
  double min_alt_rel_m{35.0};
  double max_alt_rel_m{140.0};
  double min_speed_ms{14.0};           // Stall ustu minimum guvenli hiz
  double max_speed_ms{28.0};           // Maksimum yapisal/seyir hizi

  // Geofence (dairesel veya TEKNOFEST Sekil 3 gibi cokgen ucus alani siniri)
  double geofence_center_lat_deg{0.0};
  double geofence_center_lon_deg{0.0};
  double geofence_radius_m{0.0};
  std::vector<GeoPoint> polygon_geofence;

  // Y-04 dogrulama kriterleri
  double validation_distance_limit_m{100.0};
  double validation_min_duration_sec{30.0};
};

/// SITL dogrulama istatistikleri (Y-04: >=30 sn kesintisiz, <100 m ort. mesafe)
struct ValidationStats {
  double current_continuous_sec{0.0};
  double best_continuous_sec{0.0};
  double best_window_avg_dist_m{0.0};
  double best_window_min_dist_m{0.0};
  double best_window_max_dist_m{0.0};
  double latest_distance_3d_m{0.0};
  uint64_t total_samples{0};
  bool criteria_passed{false};
};

}  // namespace toros_gps_lock
