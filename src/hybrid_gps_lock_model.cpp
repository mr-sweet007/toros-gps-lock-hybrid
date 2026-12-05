#include "toros_gps_lock/hybrid_gps_lock_model.hpp"

#include <algorithm>
#include <cmath>

#include "toros_gps_lock/geo_utils.hpp"

namespace toros_gps_lock {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.80665;
constexpr double kMinGuidanceSpeed = 8.0;
constexpr double kCpaStepSec = 0.25;
constexpr double kHardTurnRollRad = 25.0 * kPi / 180.0;
constexpr double kAvoidVerticalFrac = 0.7;
constexpr double kSignificantClimbMs = 1.0;

double wrapPi(double rad) {
  while (rad > kPi) rad -= 2.0 * kPi;
  while (rad < -kPi) rad += 2.0 * kPi;
  return rad;
}

}  // namespace

// ============================================================================
// 1. AdaptiveAirMassPredictor (Hava-Kutlesi CTRV + Adaptif Belirsizlik)
// ============================================================================

AdaptiveAirMassPredictor::AdaptiveAirMassPredictor(const HybridConfig& cfg) : cfg_(cfg) {
  resetErrorStats();
}

void AdaptiveAirMassPredictor::resetErrorStats() {
  err_ms_[0] = cfg_.gps_sigma_m * cfg_.gps_sigma_m;
  for (int k = 1; k <= kMaxHorizonSec; ++k) {
    const double s = cfg_.gps_sigma_m + 2.0 * k;
    err_ms_[k] = s * s;
  }
}

void AdaptiveAirMassPredictor::setWind(double wind_n, double wind_e) {
  wind_n_ = wind_n;
  wind_e_ = wind_e;
}

void AdaptiveAirMassPredictor::propagateArc(double& n, double& e, double& heading,
                                            double speed, double omega, double dt) {
  if (std::fabs(omega) < 1e-4) {
    n += speed * std::cos(heading) * dt;
    e += speed * std::sin(heading) * dt;
    return;
  }
  const double c1 = heading + omega * dt;
  n += (speed / omega) * (std::sin(c1) - std::sin(heading));
  e -= (speed / omega) * (std::cos(c1) - std::cos(heading));
  heading = wrapPi(c1);
}

void AdaptiveAirMassPredictor::extrapolate(const Snapshot& s, double t,
                                           double& out_n, double& out_e,
                                           double& out_alt, double& out_vn,
                                           double& out_ve, double& out_hdg) const {
  const double dt = std::max(0.0, t - s.t_meas);
  double an = s.n;
  double ae = s.e;
  double hdg = s.air_heading;

  // Donusu en fazla turn_horizon_s (2.0 s) ileri tasi, sonrasi duz ucus
  const double dt_turn = std::min(dt, cfg_.turn_horizon_s);
  propagateArc(an, ae, hdg, s.airspeed, s.turn_rate, dt_turn);
  if (dt > dt_turn) {
    propagateArc(an, ae, hdg, s.airspeed, 0.0, dt - dt_turn);
  }

  // Ruzgar suruklenmesini geri ekle
  out_n = an + wind_n_ * dt;
  out_e = ae + wind_e_ * dt;
  out_vn = s.airspeed * std::cos(hdg) + wind_n_;
  out_ve = s.airspeed * std::sin(hdg) + wind_e_;
  out_hdg = std::atan2(out_ve, out_vn);
  out_alt = s.alt + s.climb * std::min(dt, cfg_.max_climb_horizon_s);
}

void AdaptiveAirMassPredictor::updateErrorStats(double n, double e, double t_meas) {
  for (const Snapshot& s : history_) {
    const double h = t_meas - s.t_meas;
    if (h < 0.5 || h > kMaxHorizonSec + 0.5) continue;
    const int k = std::clamp(static_cast<int>(std::lround(h)), 1, kMaxHorizonSec);
    double pn = 0.0, pe = 0.0, pa = 0.0, pvn = 0.0, pve = 0.0, ph = 0.0;
    extrapolate(s, t_meas, pn, pe, pa, pvn, pve, ph);
    const double err2 = (pn - n) * (pn - n) + (pe - e) * (pe - e);
    const double alpha = (err2 > err_ms_[k]) ? cfg_.error_rise_alpha : cfg_.error_decay_alpha;
    err_ms_[k] += alpha * (err2 - err_ms_[k]);
  }
}

double AdaptiveAirMassPredictor::uncertaintyAt(double age_sec) const {
  if (age_sec <= 0.0) return cfg_.gps_sigma_m;
  if (age_sec >= kMaxHorizonSec) {
    const double s4 = std::sqrt(err_ms_[kMaxHorizonSec - 1]);
    const double s5 = std::sqrt(err_ms_[kMaxHorizonSec]);
    return std::min(cfg_.max_uncertainty_m,
                    s5 + std::max(0.0, s5 - s4) * (age_sec - kMaxHorizonSec));
  }
  const int k = static_cast<int>(age_sec);
  const double f = age_sec - k;
  const double a = std::sqrt(err_ms_[k]);
  const double b = std::sqrt(err_ms_[k + 1]);
  return std::min(cfg_.max_uncertainty_m, a + f * (b - a));
}

void AdaptiveAirMassPredictor::addMeasurement(const EnemyTelemetry& pkt, double rx_time_sec,
                                              double ref_lat_deg, double ref_lon_deg) {
  const double lag_sec = std::max(0.0, static_cast<double>(pkt.zaman_farki_ms) / 1000.0);
  const double t_meas = rx_time_sec - lag_sec;
  if (have_ && t_meas <= cur_.t_meas) return;

  auto [n, e] = geo::llaToLocalNe(ref_lat_deg, ref_lon_deg, pkt.iha_enlem, pkt.iha_boylam);

  // Kinematik Aykiri Veri Kapisi (Outlier Gate):
  // Tek pakette fiziksel olarak imkansiz yatay veya dikey (orn. 70m -> 30m) sicramayi reddet.
  if (have_) {
    const double dt_gate = t_meas - cur_.t_meas;
    if (dt_gate > 0.05) {
      double pn = 0.0, pe = 0.0, pa = 0.0, pvn = 0.0, pve = 0.0, ph = 0.0;
      extrapolate(cur_, t_meas, pn, pe, pa, pvn, pve, ph);
      const double horiz_jump = std::hypot(n - pn, e - pe);
      const double vert_jump = std::fabs(pkt.iha_irtifa - pa);
      const double max_horiz = cfg_.max_horiz_speed_ms * dt_gate + cfg_.outlier_pos_margin_m;
      const double max_vert = cfg_.max_vert_speed_ms * dt_gate + cfg_.outlier_alt_margin_m;
      if (horiz_jump > max_horiz || vert_jump > max_vert) {
        ++consecutive_outliers_;
        if (consecutive_outliers_ < std::max(1, cfg_.outlier_confirm_count)) {
          ++rejected_outliers_;
          return;  // Bozuk/sacma olcumu reddet, onceki tahminden devam et
        }
        consecutive_outliers_ = 0;  // Art arda tutarli yeni konum geldi -> kabul et
      } else {
        consecutive_outliers_ = 0;
      }
    }
  }

  // Yer hizindan hava hizina gecis (ayni hava kutlesinde ucus)
  const double course = geo::degToRad(pkt.iha_yonelme);
  const double gs = std::max(pkt.iha_hizi, 1.0);
  const double air_vn = gs * std::cos(course) - wind_n_;
  const double air_ve = gs * std::sin(course) - wind_e_;
  const double air_hdg = std::atan2(air_ve, air_vn);
  const double airspeed = std::max(std::hypot(air_vn, air_ve), 1.0);

  double before_n = n, before_e = e;
  if (have_) {
    updateErrorStats(n, e, t_meas);
    double dummy_alt = 0.0, dvn = 0.0, dve = 0.0, dh = 0.0;
    extrapolate(cur_, rx_time_sec, before_n, before_e, dummy_alt, dvn, dve, dh);
    if (cfg_.smoothing_tau_s > 0.0 && rx_time_sec >= t_jump_) {
      const double decay = std::exp(-(rx_time_sec - t_jump_) / cfg_.smoothing_tau_s);
      before_n += jump_n_ * decay;
      before_e += jump_e_ * decay;
    }
  }

  // Donus hizi fuzyonu: 0.7 * omega_roll + 0.3 * omega_course
  double omega_course = 0.0;
  bool have_course_rate = false;
  double climb_rate = gs * std::sin(geo::degToRad(pkt.iha_dikilme));
  if (have_) {
    const double dt = t_meas - cur_.t_meas;
    if (dt > 0.05 && dt < 5.0) {
      omega_course = wrapPi(air_hdg - cur_.air_heading) / dt;
      have_course_rate = true;
      const double climb_meas = (pkt.iha_irtifa - cur_.alt) / dt;
      climb_rate = std::clamp(0.6 * climb_meas + 0.4 * climb_rate, -8.0, 8.0);
    }
  }
  const double roll_rad = geo::degToRad(std::clamp(pkt.iha_yatis, -65.0, 65.0));
  const double omega_roll = kGravity * std::tan(roll_rad) / std::max(airspeed, 8.0);
  double omega_meas = have_course_rate
                          ? (cfg_.roll_weight * omega_roll + (1.0 - cfg_.roll_weight) * omega_course)
                          : omega_roll;
  omega_meas = std::clamp(omega_meas, -cfg_.max_turn_rate_rad_s, cfg_.max_turn_rate_rad_s);

  const bool had = have_;
  team_id_ = pkt.takim_numarasi;
  last_rx_sec_ = rx_time_sec;
  cur_ = Snapshot{t_meas, n, e, pkt.iha_irtifa, air_hdg, airspeed, climb_rate, omega_meas};
  have_ = true;

  history_.push_back(cur_);
  while (history_.size() > static_cast<size_t>(kMaxHorizonSec + 1)) {
    history_.pop_front();
  }

  if (had && cfg_.smoothing_tau_s > 0.0) {
    double after_n = 0.0, after_e = 0.0, da = 0.0, dvn = 0.0, dve = 0.0, dh = 0.0;
    extrapolate(cur_, rx_time_sec, after_n, after_e, da, dvn, dve, dh);
    jump_n_ = before_n - after_n;
    jump_e_ = before_e - after_e;
    t_jump_ = rx_time_sec;
  }
}

PredictedTarget AdaptiveAirMassPredictor::predict(double query_time_sec,
                                                  double ref_lat_deg,
                                                  double ref_lon_deg) const {
  PredictedTarget out{};
  if (!have_) return out;

  double pn = 0.0, pe = 0.0, palt = 0.0, pvn = 0.0, pve = 0.0, phdg = 0.0;
  extrapolate(cur_, query_time_sec, pn, pe, palt, pvn, pve, phdg);
  if (cfg_.smoothing_tau_s > 0.0 && query_time_sec >= t_jump_) {
    const double decay = std::exp(-(query_time_sec - t_jump_) / cfg_.smoothing_tau_s);
    pn += jump_n_ * decay;
    pe += jump_e_ * decay;
  }

  auto [lat, lon] = geo::localNeToLla(ref_lat_deg, ref_lon_deg, pn, pe);
  const double age = std::max(0.0, query_time_sec - cur_.t_meas);

  out.team_id = team_id_;
  out.current_lat_deg = lat;
  out.current_lon_deg = lon;
  out.current_alt_m = palt;
  out.current_heading_deg = geo::wrapDeg360(geo::radToDeg(phdg));
  out.lead_lat_deg = lat;
  out.lead_lon_deg = lon;
  out.lead_alt_m = palt;
  out.speed_ms = std::hypot(pvn, pve);
  out.turn_rate_rad_s = cur_.turn_rate;
  out.climb_rate_ms = cur_.climb;
  out.uncertainty_m = uncertaintyAt(age);
  out.valid = true;
  return out;
}

// ============================================================================
// 2. HybridGpsLockModel (Birlesik Hibrit GPS Lock Motoru)
// ============================================================================

HybridGpsLockModel::HybridGpsLockModel(const HybridConfig& cfg)
    : cfg_(cfg) {}

void HybridGpsLockModel::updateEnemies(const std::vector<EnemyTelemetry>& enemies, double now_sec) {
  latest_enemies_ = enemies;
  last_enemy_update_sec_ = now_sec;
  if (!ref_valid_) return;

  for (const auto& e : enemies) {
    if (e.takim_numarasi == cfg_.competition.own_team_id) continue;
    auto it = predictors_.find(e.takim_numarasi);
    if (it == predictors_.end()) {
      it = predictors_.emplace(e.takim_numarasi, AdaptiveAirMassPredictor(cfg_)).first;
    }
    it->second.setWind(wind_n_, wind_e_);
    it->second.addMeasurement(e, now_sec, ref_lat_deg_, ref_lon_deg_);
  }
}

void HybridGpsLockModel::markLockCompleted(int32_t team_id) {
  selector_.markLockCompleted(team_id);
}

void HybridGpsLockModel::resetController(double current_roll_rad) {
  roll_filt_rad_ = current_roll_rad;
  turn_sign_ = (current_roll_rad >= 0.0) ? 1 : -1;
  separation_ = false;
  avoiding_ = false;
}

uint64_t HybridGpsLockModel::totalRejectedOutliers() const {
  uint64_t total = 0;
  for (const auto& kv : predictors_) {
    total += kv.second.rejectedOutlierCount();
  }
  return total;
}

double HybridGpsLockModel::computeCameraIdealRange() const {
  const double half_hfov_rad = geo::degToRad(cfg_.competition.camera_hfov_deg * 0.5);
  const double denom = 2.0 * cfg_.competition.desired_frame_coverage * std::tan(half_hfov_rad);
  if (denom <= 1e-6) return cfg_.min_follow_dist_m;
  const double cam_range = cfg_.competition.target_wingspan_m / denom;
  return std::clamp(cam_range, cfg_.min_follow_dist_m, 30.0);
}

double HybridGpsLockModel::computeClosestApproach(const OwnState& own, double own_n, double own_e,
                                                  const AdaptiveAirMassPredictor& pred,
                                                  double now_sec) const {
  const double v_air = std::max(own.airspeed_ms > 1.0 ? own.airspeed_ms : own.groundspeed_ms,
                                kMinGuidanceSpeed);
  const double own_roll = geo::degToRad(own.roll_deg);
  const double own_turn = kGravity * std::tan(own_roll) / v_air;
  double hdg = geo::degToRad(own.heading_deg);
  double pn = own_n;
  double pe = own_e;

  const PredictedTarget t0 = pred.predict(now_sec, ref_lat_deg_, ref_lon_deg_);
  auto [tn0, te0] = geo::llaToLocalNe(ref_lat_deg_, ref_lon_deg_, t0.current_lat_deg, t0.current_lon_deg);
  double best = std::hypot(tn0 - own_n, te0 - own_e);

  for (double tau = kCpaStepSec; tau <= cfg_.cpa_horizon_s + 1e-9; tau += kCpaStepSec) {
    AdaptiveAirMassPredictor::propagateArc(pn, pe, hdg, v_air, own_turn, kCpaStepSec);
    const PredictedTarget tf = pred.predict(now_sec + tau, ref_lat_deg_, ref_lon_deg_);
    auto [tn, te] = geo::llaToLocalNe(ref_lat_deg_, ref_lon_deg_, tf.current_lat_deg, tf.current_lon_deg);
    const double own_future_n = pn + wind_n_ * tau;
    const double own_future_e = pe + wind_e_ * tau;
    best = std::min(best, std::hypot(tn - own_future_n, te - own_future_e));
  }
  return best;
}

HybridCommand HybridGpsLockModel::step(const OwnState& own, bool in_guided_mode,
                                       double now_sec, double dt_sec) {
  HybridCommand cmd{};
  const double dt = std::clamp(dt_sec, 1e-3, 0.5);

  if (!own.valid) {
    phase_ = HybridPhase::kWaiting;
    cmd.phase = phase_;
    cmd.mode = CommandMode::kLoiter;
    cmd.reason = "Kendi IHA telemetrisi henuz hazir degil";
    return cmd;
  }

  // Yerel koordinat merkezini ilk gecerli konumda sabitle
  if (!ref_valid_) {
    ref_lat_deg_ = (cfg_.competition.geofence_center_lat_deg != 0.0)
                       ? cfg_.competition.geofence_center_lat_deg
                       : own.lat_deg;
    ref_lon_deg_ = (cfg_.competition.geofence_center_lon_deg != 0.0)
                       ? cfg_.competition.geofence_center_lon_deg
                       : own.lon_deg;
    ref_valid_ = true;
    if (!latest_enemies_.empty()) {
      updateEnemies(latest_enemies_, now_sec);
    }
  }

  // --- 1. Pilot Onceligi Korumasi (Sartname 6.1.7) ---
  if (!in_guided_mode) {
    if (entered_tracking_once_) {
      phase_ = HybridPhase::kPilotControl;
      cmd.phase = phase_;
      cmd.mode = CommandMode::kLoiter;
      cmd.use_direct_roll = false;
      cmd.reason = "Pilot kontrolu aktif (GUIDED disinda) -> komut gonderimi durduruldu";
      return cmd;
    }
    phase_ = HybridPhase::kWaiting;
    cmd.phase = phase_;
    cmd.mode = CommandMode::kLoiter;
    cmd.reason = "GUIDED moduna gecis bekleniyor";
    return cmd;
  }

  // --- 2. Tam 2B Ruzgar Kestirimi (havadayken 5 s alcak geciren filtre) ---
  const double own_hdg_rad = geo::degToRad(own.heading_deg);
  const double own_gs = own.has_vel_ne ? std::hypot(own.vn_ms, own.ve_ms) : own.groundspeed_ms;
  const double own_as = (own.airspeed_ms > 1.0) ? own.airspeed_ms : own_gs;
  const double own_vn = own.has_vel_ne ? own.vn_ms : (own_gs * std::cos(own_hdg_rad));
  const double own_ve = own.has_vel_ne ? own.ve_ms : (own_gs * std::sin(own_hdg_rad));
  if (own.alt_rel_m >= 25.0 && own_as >= kMinGuidanceSpeed) {
    const double w_inst_n = own_vn - own_as * std::cos(own_hdg_rad);
    const double w_inst_e = own_ve - own_as * std::sin(own_hdg_rad);
    const double alpha_w = dt / std::max(cfg_.wind_filter_tau_s, 0.5);
    wind_n_ += alpha_w * (w_inst_n - wind_n_);
    wind_e_ += alpha_w * (w_inst_e - wind_e_);
  }
  cmd.wind_n_ms = wind_n_;
  cmd.wind_e_ms = wind_e_;

  // --- 3. Telemetri Zaman Asimi ve Coklu Hedef Secimi (toros-gps-lock) ---
  if ((now_sec - last_enemy_update_sec_) > cfg_.competition.telemetry_timeout_sec) {
    phase_ = HybridPhase::kTargetLost;
    cmd.phase = phase_;
    cmd.mode = CommandMode::kLoiter;
    cmd.safe_lat_deg = own.lat_deg;
    cmd.safe_lon_deg = own.lon_deg;
    cmd.alt_cmd_rel_m = std::clamp(own.alt_rel_m, cfg_.competition.min_alt_rel_m,
                                   cfg_.competition.max_alt_rel_m);
    cmd.reason = "Sunucu telemetri zaman asimi -> LOITER";
    return cmd;
  }

  const auto selected_opt =
      selector_.selectTarget(own, latest_enemies_, cfg_.competition);
  if (!selected_opt.has_value()) {
    phase_ = HybridPhase::kTargetLost;
    cmd.phase = phase_;
    cmd.mode = CommandMode::kLoiter;
    cmd.safe_lat_deg = own.lat_deg;
    cmd.safe_lon_deg = own.lon_deg;
    cmd.alt_cmd_rel_m = std::clamp(own.alt_rel_m, cfg_.competition.min_alt_rel_m,
                                   cfg_.competition.max_alt_rel_m);
    cmd.reason = "Uygun rakip hedef yok -> LOITER";
    return cmd;
  }

  const int32_t target_id = selected_opt->takim_numarasi;
  auto pred_it = predictors_.find(target_id);
  if (pred_it == predictors_.end() || !pred_it->second.hasData()) {
    phase_ = HybridPhase::kWaiting;
    cmd.phase = phase_;
    cmd.mode = CommandMode::kLoiter;
    cmd.reason = "Secilen hedef icin tahminci baslatiliyor";
    return cmd;
  }

  if (!entered_tracking_once_ || phase_ == HybridPhase::kPilotControl) {
    resetController(geo::degToRad(own.roll_deg));
    entered_tracking_once_ = true;
  }

  // --- 4. Adaptif Hava-Kutlesi CTRV Tahmini ---
  pred_it->second.setWind(wind_n_, wind_e_);
  const PredictedTarget tgt = pred_it->second.predict(now_sec, ref_lat_deg_, ref_lon_deg_);

  auto [own_n, own_e] = geo::llaToLocalNe(ref_lat_deg_, ref_lon_deg_, own.lat_deg, own.lon_deg);
  auto [tgt_n, tgt_e] = geo::llaToLocalNe(ref_lat_deg_, ref_lon_deg_,
                                          tgt.current_lat_deg, tgt.current_lon_deg);

  const double rn = tgt_n - own_n;
  const double re = tgt_e - own_e;
  const double dz = tgt.current_alt_m - own.alt_rel_m;
  const double range_2d = std::hypot(rn, re);
  const double range_3d = std::hypot(range_2d, dz);

  const double ux = std::cos(own_hdg_rad);
  const double uy = std::sin(own_hdg_rad);
  const double along = rn * ux + re * uy;
  const double cross = ux * re - uy * rn;  // + sagda, - solda

  const double v_air = std::max(own_as, kMinGuidanceSpeed);
  const double tgt_hdg_rad = geo::degToRad(tgt.current_heading_deg);
  const double tgt_vn = tgt.speed_ms * std::cos(tgt_hdg_rad);
  const double tgt_ve = tgt.speed_ms * std::sin(tgt_hdg_rad);
  const double tgt_air_vn = tgt_vn - wind_n_;
  const double tgt_air_ve = tgt_ve - wind_e_;

  // --- 5. Kamera-Bilincli + Belirsizlige Gore Dinamik Takip Mesafesi ---
  const double ideal_cam_dist = computeCameraIdealRange();
  const double excess_unc = std::max(0.0, tgt.uncertainty_m - cfg_.uncertainty_deadband_m);
  const double follow_dist = std::clamp(ideal_cam_dist + cfg_.uncertainty_dist_gain * excess_unc,
                                        cfg_.min_follow_dist_m, cfg_.max_follow_dist_m);

  // --- 6. Yanal Gudum: Modifiye L1 + Sonumlu LOS + Dogrudan Yatis ---
  const double los_angle = std::atan2(re, rn);
  const double eta = wrapPi(los_angle - own_hdg_rad);
  const double abs_eta = std::fabs(eta);
  const double l1 = std::clamp(cfg_.l1_ratio * range_2d, cfg_.l1_min_m, cfg_.l1_max_m);

  double sin_eta = 0.0;
  if (abs_eta > geo::degToRad(cfg_.reverse_hysteresis_deg)) {
    sin_eta = static_cast<double>(turn_sign_);
  } else {
    turn_sign_ = (eta >= 0.0) ? 1 : -1;
    sin_eta = std::sin(eta);
  }

  const double roll_max_rad = geo::degToRad(cfg_.max_roll_deg);
  double raw_roll = 0.0;
  if (abs_eta > kPi * 0.5) {
    // Hedef arkamizda: en dar donusle geri don
    raw_roll = static_cast<double>(turn_sign_) * roll_max_rad;
  } else {
    double omega = 2.0 * v_air * sin_eta / l1;
    // Duz ucusta S-salinimini onlemek icin kucuk acida ve yakinda yumusatilmis LOS beslemesi
    const double v_rel_n = tgt_vn - own_vn;
    const double v_rel_e = tgt_ve - own_ve;
    const double r2 = std::max(rn * rn + re * re, cfg_.l1_min_m * cfg_.l1_min_m);
    const double los_rate = std::clamp((rn * v_rel_e - re * v_rel_n) / r2,
                                       -cfg_.los_rate_max_rad_s, cfg_.los_rate_max_rad_s);
    const double damp_factor = (range_2d < 40.0 && abs_eta < geo::degToRad(12.0)) ? 0.45 : 1.0;
    omega += cfg_.los_rate_gain * damp_factor * los_rate;
    raw_roll = std::clamp(std::atan(v_air * omega / kGravity), -roll_max_rad, roll_max_rad);
  }

  // --- 7. Belirsizlik Payli 3 s CPA + Kuyruk / Kafa-Kafaya Ayrimli Carpisma Onleme ---
  const double cpa_dist = computeClosestApproach(own, own_n, own_e, pred_it->second, now_sec);
  const double margin = cfg_.separation_uncertainty_gain * excess_unc;
  const double worst_dist = std::min(range_3d, std::hypot(cpa_dist, dz)) - margin;

  // Kapanma hizi (>0 ise yaklasiyoruz) ve ayni yonlu kuyruk yaklasmasi kontrolu
  const double closing_rate =
      (range_2d > 0.5) ? -((rn * (tgt_vn - own_vn) + re * (tgt_ve - own_ve)) / range_2d) : 0.0;
  const double hdg_diff_rad = std::fabs(wrapPi(tgt_hdg_rad - own_hdg_rad));
  const bool same_dir_tail = (hdg_diff_rad < geo::degToRad(60.0)) && (closing_rate < 10.0);

  // Kafa kafaya / capraz geciste 3 s CPA erken acilir; ayni yonlu kuyruk takibinde ise
  // hiz kontrolcusu zaten frenledigi icin yalnizca gercek yakin mesafede (<16 m) acilir.
  const bool really_closing = same_dir_tail
                                  ? ((range_3d < cfg_.tail_sep_max_range_m &&
                                      closing_rate > cfg_.min_closing_rate_for_sep_ms) ||
                                     (range_3d < cfg_.separation_dist_m))
                                  : ((closing_rate > cfg_.min_closing_rate_for_sep_ms) ||
                                     (range_3d < cfg_.separation_dist_m));

  if (!separation_ && worst_dist < cfg_.separation_dist_m && really_closing) {
    separation_ = true;
    t_separation_ = now_sec;
    if (tgt.climb_rate_ms > kSignificantClimbMs) {
      separation_dir_ = -1;
    } else if (tgt.climb_rate_ms < -kSignificantClimbMs) {
      separation_dir_ = 1;
    } else {
      separation_dir_ = (own.alt_rel_m >= tgt.current_alt_m) ? 1 : -1;
    }
    if (separation_dir_ < 0 &&
        (tgt.current_alt_m - cfg_.separation_alt_m) < cfg_.competition.min_alt_rel_m) {
      separation_dir_ = 1;
    }
  }
  if (separation_ && (now_sec - t_separation_) > cfg_.separation_min_hold_s &&
      worst_dist > cfg_.separation_release_factor * cfg_.separation_dist_m) {
    separation_ = false;
  }

  const bool side_known = std::fabs(cross) > tgt.uncertainty_m;
  if (!avoiding_ && separation_ && closing_rate > 0.0 && side_known &&
      std::fabs(dz) < kAvoidVerticalFrac * cfg_.separation_alt_m &&
      (cpa_dist - margin) < cfg_.separation_dist_m) {
    avoiding_ = true;
    avoid_dir_ = (cross > 0.0) ? -1 : 1;
  }
  if (avoiding_ && closing_rate <= 0.0) {
    avoiding_ = false;
  }
  if (avoiding_) {
    raw_roll = static_cast<double>(avoid_dir_) * roll_max_rad;
  }

  const double alpha_r = dt / (cfg_.roll_filter_tau_s + dt);
  roll_filt_rad_ += alpha_r * (raw_roll - roll_filt_rad_);

  // --- 8. Kademeli Erken Frenlemeli Hiz ve TECS Ongorulu Irtifa Komutu (2 Hz) ---
  double speed_cmd = cfg_.competition.max_speed_ms;
  if (range_2d > cfg_.far_distance_m) {
    speed_cmd = cfg_.competition.max_speed_ms;
  } else if (along < 0.0) {
    speed_cmd = cfg_.competition.min_speed_ms;
  } else if (range_2d < 2.0 * follow_dist) {
    const double tgt_air_along = tgt_air_vn * ux + tgt_air_ve * uy;
    const double brake_damp = (closing_rate > 2.0) ? (0.35 * (closing_rate - 2.0)) : 0.0;
    speed_cmd = tgt_air_along + cfg_.speed_gain * (along - follow_dist) - brake_damp;
  } else {
    // 40..110 m arasinda kademeli erken frenleme (yuksek hizli ucaklarin hedefi asmasini onler)
    const double approach_gain = 0.12;
    speed_cmd = std::hypot(tgt_air_vn, tgt_air_ve) + approach_gain * (range_2d - follow_dist);
  }
  if (std::fabs(roll_filt_rad_) > kHardTurnRollRad) {
    speed_cmd = std::max(speed_cmd, cfg_.turn_min_airspeed_ms);
  }
  speed_cmd = std::clamp(speed_cmd, cfg_.competition.min_speed_ms, cfg_.competition.max_speed_ms);

  double alt_cmd = tgt.current_alt_m + tgt.climb_rate_ms * cfg_.alt_lead_s;
  if (separation_) {
    alt_cmd = tgt.current_alt_m + static_cast<double>(separation_dir_) * cfg_.separation_alt_m;
  }
  alt_cmd = std::clamp(alt_cmd, cfg_.competition.min_alt_rel_m, cfg_.competition.max_alt_rel_m);

  // --- 9. Ucus Alani (Geofence) Kontrolu ---
  const bool out_of_area =
      (cfg_.competition.geofence_radius_m > 0.0) &&
      (std::hypot(own_n, own_e) > cfg_.competition.geofence_radius_m);

  cmd.selected_team_id = target_id;
  cmd.mode = CommandMode::kGuided;
  cmd.roll_cmd_rad = roll_filt_rad_;
  cmd.airspeed_cmd_ms = speed_cmd;
  cmd.alt_cmd_rel_m = alt_cmd;
  cmd.safe_lat_deg = out_of_area ? ref_lat_deg_ : tgt.current_lat_deg;
  cmd.safe_lon_deg = out_of_area ? ref_lon_deg_ : tgt.current_lon_deg;
  cmd.estimated_range_2d_m = range_2d;
  cmd.estimated_range_3d_m = range_3d;
  cmd.dynamic_follow_dist_m = follow_dist;
  cmd.uncertainty_m = tgt.uncertainty_m;
  cmd.cpa_dist_m = cpa_dist;
  cmd.separation_active = separation_;
  cmd.lateral_avoid_active = avoiding_;
  cmd.out_of_area_active = out_of_area;

  if (out_of_area) {
    phase_ = HybridPhase::kOutOfArea;
    cmd.phase = phase_;
    cmd.use_direct_roll = false;
    cmd.reason = "Ucus alani siniri asildi -> saha merkezine donuluyor";
  } else {
    phase_ = HybridPhase::kTracking;
    cmd.phase = phase_;
    cmd.use_direct_roll = true;
    cmd.reason = avoiding_     ? "Acil yanal carpisma kacinmasi (20 Hz yatis)"
                 : separation_ ? "Kilitli dikey ayrisma aktif (20 Hz yatis)"
                               : "20 Hz Hibrit L1+LOS dogrudan yatis takibi";
  }
  return cmd;
}

}  // namespace toros_gps_lock
