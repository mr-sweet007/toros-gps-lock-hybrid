#include <cassert>
#include <cmath>
#include <iostream>

#include "toros_gps_lock/geo_utils.hpp"
#include "toros_gps_lock/hybrid_gps_lock_model.hpp"

using namespace toros_gps_lock;

namespace {

void testHybridTargetSelectionAndRepeatLockBan() {
  HybridConfig cfg{};
  cfg.competition.own_team_id = 1;
  HybridGpsLockModel model(cfg);

  OwnState own{};
  own.lat_deg = 40.0;
  own.lon_deg = 29.0;
  own.alt_rel_m = 65.0;
  own.heading_deg = 0.0;
  own.groundspeed_ms = 17.0;
  own.airspeed_ms = 17.0;
  own.valid = true;

  auto [e2_lat, e2_lon] = geo::localNeToLla(40.0, 29.0, 80.0, 0.0);
  auto [e3_lat, e3_lon] = geo::localNeToLla(40.0, 29.0, 140.0, 20.0);

  EnemyTelemetry e2{2, e2_lat, e2_lon, 65.0, 0.0, 0.0, 0.0, 15.0, 200};
  EnemyTelemetry e3{3, e3_lat, e3_lon, 65.0, 0.0, 0.0, 0.0, 15.0, 200};

  model.step(own, true, 1.0, 0.05);
  model.updateEnemies({e2, e3}, 1.0);
  auto cmd1 = model.step(own, true, 1.05, 0.05);
  assert(cmd1.selected_team_id == 2);
  assert(cmd1.use_direct_roll);
  assert(cmd1.phase == HybridPhase::kTracking);

  // Sartname: Takim 2'ye kilit tamamlandi -> art arda secilemez, Takim 3'e gecmeli
  model.markLockCompleted(2);
  auto cmd2 = model.step(own, true, 1.10, 0.05);
  assert(cmd2.selected_team_id == 3);
  std::cout << "[PASS] testHybridTargetSelectionAndRepeatLockBan\n";
}

void testHybridPilotOverrideAndGeofence() {
  HybridConfig cfg{};
  cfg.competition.own_team_id = 1;
  cfg.competition.geofence_center_lat_deg = 40.0;
  cfg.competition.geofence_center_lon_deg = 29.0;
  cfg.competition.geofence_radius_m = 500.0;
  HybridGpsLockModel model(cfg);

  OwnState own{};
  auto [o_lat, o_lon] = geo::localNeToLla(40.0, 29.0, 600.0, 0.0);  // sinir disi
  own.lat_deg = o_lat;
  own.lon_deg = o_lon;
  own.alt_rel_m = 65.0;
  own.heading_deg = 0.0;
  own.groundspeed_ms = 17.0;
  own.airspeed_ms = 17.0;
  own.valid = true;

  auto [t_lat, t_lon] = geo::localNeToLla(40.0, 29.0, 750.0, 0.0);
  model.step(own, true, 1.0, 0.05);
  model.updateEnemies({EnemyTelemetry{2, t_lat, t_lon, 65.0, 0.0, 0.0, 0.0, 15.0, 200}}, 1.0);

  // Saha siniri asildi -> kOutOfArea fazina gecmeli ve merkeze donus uretmeli
  auto cmd_ooa = model.step(own, true, 1.05, 0.05);
  assert(cmd_ooa.out_of_area_active);
  assert(cmd_ooa.phase == HybridPhase::kOutOfArea);
  assert(!cmd_ooa.use_direct_roll);

  // Pilot GUIDED disina alirsa -> kPilotControl, komut durmali
  auto cmd_pilot = model.step(own, false, 1.10, 0.05);
  assert(cmd_pilot.phase == HybridPhase::kPilotControl);
  assert(!cmd_pilot.use_direct_roll);
  std::cout << "[PASS] testHybridPilotOverrideAndGeofence\n";
}

void testHybridSteadyTailNoFalseSeparation() {
  HybridConfig cfg{};
  cfg.competition.own_team_id = 1;
  HybridGpsLockModel model(cfg);

  OwnState own{};
  own.lat_deg = 40.0;
  own.lon_deg = 29.0;
  own.alt_rel_m = 65.0;
  own.heading_deg = 0.0;
  own.groundspeed_ms = 15.0;
  own.airspeed_ms = 15.0;
  own.valid = true;

  // 20 m onumuzde ayni hizda (kapanma hizi = 0) duz ucan hedef -> dikey ayrisma ACILMAMALI!
  auto [t_lat, t_lon] = geo::localNeToLla(40.0, 29.0, 20.0, 0.0);
  model.step(own, true, 1.0, 0.05);
  model.updateEnemies({EnemyTelemetry{2, t_lat, t_lon, 65.0, 0.0, 0.0, 0.0, 15.0, 200}}, 1.0);

  auto cmd = model.step(own, true, 1.05, 0.05);
  assert(!cmd.separation_active);
  assert(std::fabs(cmd.alt_cmd_rel_m - 65.0) < 1.0);
  assert(std::fabs(cmd.roll_cmd_rad) < 0.05);
  std::cout << "[PASS] testHybridSteadyTailNoFalseSeparation\n";
}

void testHybridHeadOnTriggersSeparation() {
  HybridConfig cfg{};
  cfg.competition.own_team_id = 1;
  HybridGpsLockModel model(cfg);

  OwnState own{};
  own.lat_deg = 40.0;
  own.lon_deg = 29.0;
  own.alt_rel_m = 65.0;
  own.heading_deg = 0.0;
  own.groundspeed_ms = 18.0;
  own.airspeed_ms = 18.0;
  own.valid = true;

  // 30 m onumuzden kafa kafaya 18 m/s ile gelen hedef (kapanma 36 m/s!) -> ayrisma ACILMALI
  auto [t_lat, t_lon] = geo::localNeToLla(40.0, 29.0, 30.0, 0.0);
  model.step(own, true, 1.0, 0.05);
  model.updateEnemies({EnemyTelemetry{2, t_lat, t_lon, 65.0, 0.0, 180.0, 0.0, 18.0, 100}}, 1.0);

  auto cmd = model.step(own, true, 1.05, 0.05);
  assert(cmd.separation_active);
  assert(std::fabs(cmd.alt_cmd_rel_m - 65.0) >= 10.0);
  std::cout << "[PASS] testHybridHeadOnTriggersSeparation\n";
}

void testHybridOutlierGateRejects70To30Glitch() {
  HybridConfig cfg{};
  cfg.competition.own_team_id = 1;
  HybridGpsLockModel model(cfg);

  OwnState own{};
  own.lat_deg = 40.0;
  own.lon_deg = 29.0;
  own.alt_rel_m = 70.0;
  own.heading_deg = 0.0;
  own.groundspeed_ms = 16.0;
  own.airspeed_ms = 16.0;
  own.valid = true;

  auto [t1_lat, t1_lon] = geo::localNeToLla(40.0, 29.0, 60.0, 0.0);
  auto [t2_lat, t2_lon] = geo::localNeToLla(40.0, 29.0, 76.0, 0.0);

  model.step(own, true, 1.0, 0.05);
  model.updateEnemies({EnemyTelemetry{2, t1_lat, t1_lon, 70.0, 0.0, 0.0, 0.0, 16.0, 100}}, 1.0);
  auto cmd1 = model.step(own, true, 1.05, 0.05);
  assert(std::fabs(cmd1.alt_cmd_rel_m - 70.0) < 2.0);

  // 1 sn sonra bozuk paket: irtifa bir anda 70 m -> 30 m dusuyor!
  model.updateEnemies({EnemyTelemetry{2, t2_lat, t2_lon, 30.0, 0.0, 0.0, 0.0, 16.0, 100}}, 2.0);
  auto cmd_glitch = model.step(own, true, 2.05, 0.05);
  assert(model.totalRejectedOutliers() == 1);
  // Sacma 30 m verisi reddedildigi icin komut hala ~70 m civarinda kalmali!
  assert(cmd_glitch.alt_cmd_rel_m > 60.0);
  std::cout << "[PASS] testHybridOutlierGateRejects70To30Glitch\n";
}

void testHybrid2dCrosswindEstimation() {
  HybridConfig cfg{};
  cfg.competition.own_team_id = 1;
  HybridGpsLockModel model(cfg);

  OwnState own{};
  own.lat_deg = 40.0;
  own.lon_deg = 29.0;
  own.alt_rel_m = 65.0;
  own.heading_deg = 0.0;       // Burun kuzeye bakiyor
  own.airspeed_ms = 16.0;      // Hava hizi kuzeye 16 m/s
  own.vn_ms = 16.0;
  own.ve_ms = 5.0;             // Doguya 5 m/s yan ruzgar suruklenmesi!
  own.groundspeed_ms = std::hypot(16.0, 5.0);
  own.has_vel_ne = true;
  own.valid = true;

  auto [t_lat, t_lon] = geo::localNeToLla(40.0, 29.0, 100.0, 0.0);
  model.step(own, true, 1.0, 0.05);
  model.updateEnemies({EnemyTelemetry{2, t_lat, t_lon, 65.0, 0.0, 0.0, 0.0, 16.0, 100}}, 1.0);

  HybridCommand cmd{};
  for (int i = 0; i < 200; ++i) {
    cmd = model.step(own, true, 1.05 + i * 0.05, 0.05);
    if (i % 20 == 0) {
      model.updateEnemies({EnemyTelemetry{2, t_lat, t_lon, 65.0, 0.0, 0.0, 0.0, 16.0, 100}},
                          1.05 + i * 0.05);
    }
  }
  // 10 saniye sonra yan ruzgar (wind_e_ms) ~5.0 m/s'ye yakinsamali
  assert(cmd.wind_e_ms > 4.0 && cmd.wind_e_ms < 5.5);
  assert(std::fabs(cmd.wind_n_ms) < 0.5);
  std::cout << "[PASS] testHybrid2dCrosswindEstimation\n";
}

}  // namespace

int main() {
  testHybridTargetSelectionAndRepeatLockBan();
  testHybridPilotOverrideAndGeofence();
  testHybridSteadyTailNoFalseSeparation();
  testHybridHeadOnTriggersSeparation();
  testHybridOutlierGateRejects70To30Glitch();
  testHybrid2dCrosswindEstimation();
  std::cout << "Tum hibrit model testleri basariyla gecti!\n";
  return 0;
}
