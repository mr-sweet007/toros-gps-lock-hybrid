#pragma once

#include <algorithm>
#include <cmath>
#include <utility>

namespace toros_gps_lock::geo {

constexpr double kEarthRadiusM = 6371000.0;
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravityMs2 = 9.80665;

inline double degToRad(double deg) { return deg * (kPi / 180.0); }
inline double radToDeg(double rad) { return rad * (180.0 / kPi); }

/// 0 .. 360 araligina aci normalize eder
inline double wrapDeg360(double deg) {
  double r = std::fmod(deg, 360.0);
  if (r < 0.0) r += 360.0;
  return r;
}

/// -180 .. +180 araligina isaretli aci farki normalize eder
inline double wrapDeg180(double deg) {
  double r = std::fmod(deg + 180.0, 360.0);
  if (r < 0.0) r += 360.0;
  return r - 180.0;
}

/// Iki WGS84 koordinati arasindaki yatay (2D) Haversine mesafesi [metre]
inline double distance2dM(double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg) {
  const double phi1 = degToRad(lat1_deg);
  const double phi2 = degToRad(lat2_deg);
  const double dphi = degToRad(lat2_deg - lat1_deg);
  const double dlam = degToRad(lon2_deg - lon1_deg);

  const double sin_dphi = std::sin(0.5 * dphi);
  const double sin_dlam = std::sin(0.5 * dlam);
  const double a = sin_dphi * sin_dphi + std::cos(phi1) * std::cos(phi2) * sin_dlam * sin_dlam;
  const double c = 2.0 * std::atan2(std::sqrt(std::max(0.0, a)), std::sqrt(std::max(0.0, 1.0 - a)));
  return kEarthRadiusM * c;
}

/// Iki konum arasindaki 3D Oklid/Haversine mesafesi [metre]
inline double distance3dM(
    double lat1_deg, double lon1_deg, double alt1_m,
    double lat2_deg, double lon2_deg, double alt2_m) {
  const double d2 = distance2dM(lat1_deg, lon1_deg, lat2_deg, lon2_deg);
  const double dz = alt2_m - alt1_m;
  return std::sqrt(d2 * d2 + dz * dz);
}

/// Nokta 1'den Nokta 2'ye baslangic kerteriz acisi (0..360 derece, Kuzey=0, Dogu=90)
inline double bearingDeg(double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg) {
  const double phi1 = degToRad(lat1_deg);
  const double phi2 = degToRad(lat2_deg);
  const double dlam = degToRad(lon2_deg - lon1_deg);

  const double y = std::sin(dlam) * std::cos(phi2);
  const double x = std::cos(phi1) * std::sin(phi2) -
                   std::sin(phi1) * std::cos(phi2) * std::cos(dlam);
  return wrapDeg360(radToDeg(std::atan2(y, x)));
}

/// Baslangic noktasi, kerteriz acisi (derece) ve mesafeden (metre) hedef LLA hesaplar
inline std::pair<double, double> destinationPoint(
    double lat_deg, double lon_deg, double bearing_deg, double dist_m) {
  if (std::abs(dist_m) < 1e-6) {
    return {lat_deg, lon_deg};
  }
  const double delta = dist_m / kEarthRadiusM;
  const double theta = degToRad(bearing_deg);
  const double phi1 = degToRad(lat_deg);
  const double lam1 = degToRad(lon_deg);

  const double sin_phi2 =
      std::sin(phi1) * std::cos(delta) + std::cos(phi1) * std::sin(delta) * std::cos(theta);
  const double phi2 = std::asin(std::clamp(sin_phi2, -1.0, 1.0));
  const double y = std::sin(theta) * std::sin(delta) * std::cos(phi1);
  const double x = std::cos(delta) - std::sin(phi1) * std::sin(phi2);
  const double lam2 = lam1 + std::atan2(y, x);

  return {radToDeg(phi2), radToDeg(lam2)};
}

/// Referans (lat0, lon0) etrafinda lokal Kuzey-Dogu (North, East) metre ofsetine cevirir
inline std::pair<double, double> llaToLocalNe(
    double ref_lat_deg, double ref_lon_deg, double lat_deg, double lon_deg) {
  const double dlat = degToRad(lat_deg - ref_lat_deg);
  const double dlon = degToRad(lon_deg - ref_lon_deg);
  const double north_m = dlat * kEarthRadiusM;
  const double east_m = dlon * kEarthRadiusM * std::cos(degToRad(ref_lat_deg));
  return {north_m, east_m};
}

/// Lokal Kuzey-Dogu (North, East) metre ofsetinden LLA koordinatina cevirir
inline std::pair<double, double> localNeToLla(
    double ref_lat_deg, double ref_lon_deg, double north_m, double east_m) {
  const double cos_lat = std::max(1e-6, std::cos(degToRad(ref_lat_deg)));
  const double lat_deg = ref_lat_deg + radToDeg(north_m / kEarthRadiusM);
  const double lon_deg = ref_lon_deg + radToDeg(east_m / (kEarthRadiusM * cos_lat));
  return {lat_deg, lon_deg};
}

}  // namespace toros_gps_lock::geo
