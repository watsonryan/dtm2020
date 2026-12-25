/**
 * @file operational_smoke_test.cpp
 * @brief Exercise legacy operational evaluation and the MCM transition option.
 * @author Watson
 */
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>

#include "dtm2020/dtm2020_operational.hpp"

/// @brief Compare operational results at wrapped angles and transition heights.
namespace {

/// @brief Compare two results with an absolute tolerance in their native units.
/// @param a First result.
/// @param b Second result.
/// @param tol Maximum permitted absolute difference.
/// @return True when the absolute difference is at most the tolerance.
bool AlmostEqual(double a, double b, double tol) { return std::abs(a - b) <= tol; }

} // namespace

/// @brief Check cyclic inputs, invalid points, uncertainty and the density change at 130 km.
/// @return Zero if loading and all operational checks succeed.
int main() {
  const auto coeff_file =
      std::filesystem::path(DTM2020_SOURCE_DIR) / "testdata/operational_regression_coeff.dat";

  auto model = dtm2020::Dtm2020Operational::LoadFromFile(coeff_file);
  if (!model) {
    return EXIT_FAILURE;
  }

  const dtm2020::OperationalInputs base = {
      .altitude_km = 200.0,
      .latitude_deg = 25.0,
      .longitude_deg = 10.0,
      .local_time_h = 4.0,
      .day_of_year = 120.0,
      .f107 = 120.0,
      .f107m = 120.0,
      .kp_delayed_3h = 2.0,
      .kp_mean_24h = 2.0,
  };

  auto out1 = model.value().Evaluate(base);
  if (!out1) {
    return EXIT_FAILURE;
  }

  if (!(std::isfinite(out1.value().temperature_k) && std::isfinite(out1.value().density_g_cm3) &&
        out1.value().density_g_cm3 > 0.0)) {
    return EXIT_FAILURE;
  }

  auto out2 =
      model.value().Evaluate(dtm2020::OperationalInputs{.altitude_km = base.altitude_km,
                                                        .latitude_deg = base.latitude_deg,
                                                        .longitude_deg = base.longitude_deg + 360.0,
                                                        .local_time_h = base.local_time_h + 24.0,
                                                        .day_of_year = base.day_of_year,
                                                        .f107 = base.f107,
                                                        .f107m = base.f107m,
                                                        .kp_delayed_3h = base.kp_delayed_3h,
                                                        .kp_mean_24h = base.kp_mean_24h});

  if (!out2) {
    return EXIT_FAILURE;
  }

  if (!AlmostEqual(out1.value().temperature_k, out2.value().temperature_k, 1e-5) ||
      !AlmostEqual(out1.value().density_g_cm3, out2.value().density_g_cm3, 1e-18)) {
    return EXIT_FAILURE;
  }

  auto bad = model.value().Evaluate(dtm2020::OperationalInputs{.altitude_km = 120.0,
                                                               .latitude_deg = base.latitude_deg,
                                                               .longitude_deg = base.longitude_deg,
                                                               .local_time_h = base.local_time_h,
                                                               .day_of_year = base.day_of_year,
                                                               .f107 = base.f107,
                                                               .f107m = base.f107m,
                                                               .kp_delayed_3h = base.kp_delayed_3h,
                                                               .kp_mean_24h = base.kp_mean_24h});
  if (bad || bad.error().code != dtm2020::ErrorCode::kInvalidInput) {
    return EXIT_FAILURE;
  }

  bad = model.value().Evaluate(dtm2020::OperationalInputs{.altitude_km = base.altitude_km,
                                                          .latitude_deg = base.latitude_deg,
                                                          .longitude_deg = base.longitude_deg,
                                                          .local_time_h = base.local_time_h,
                                                          .day_of_year = 367.0,
                                                          .f107 = base.f107,
                                                          .f107m = base.f107m,
                                                          .kp_delayed_3h = base.kp_delayed_3h,
                                                          .kp_mean_24h = base.kp_mean_24h});
  if (bad || bad.error().code != dtm2020::ErrorCode::kInvalidInput) {
    return EXIT_FAILURE;
  }

  bad = model.value().Evaluate(
      dtm2020::OperationalInputs{.altitude_km = std::numeric_limits<double>::quiet_NaN(),
                                 .latitude_deg = base.latitude_deg,
                                 .longitude_deg = base.longitude_deg,
                                 .local_time_h = base.local_time_h,
                                 .day_of_year = base.day_of_year,
                                 .f107 = base.f107,
                                 .f107m = base.f107m,
                                 .kp_delayed_3h = base.kp_delayed_3h,
                                 .kp_mean_24h = base.kp_mean_24h});
  if (bad || bad.error().code != dtm2020::ErrorCode::kInvalidInput) {
    return EXIT_FAILURE;
  }

  const float sigma = model.value().DensityUncertaintyPercent(base);
  if (!(std::isfinite(sigma) && sigma > 0.0F)) {
    return EXIT_FAILURE;
  }

  const dtm2020::Dtm2020Operational::Options mcm_on{.emulate_mcm_transition = true};
  const dtm2020::Dtm2020Operational::Options mcm_off{.emulate_mcm_transition = false};
  auto model_mcm_on = dtm2020::Dtm2020Operational::LoadFromFile(coeff_file, mcm_on);
  if (!model_mcm_on) {
    return EXIT_FAILURE;
  }
  auto model_mcm_off = dtm2020::Dtm2020Operational::LoadFromFile(coeff_file, mcm_off);
  if (!model_mcm_off) {
    return EXIT_FAILURE;
  }

  auto out_mcm_on =
      model_mcm_on.value().Evaluate(dtm2020::OperationalInputs{.altitude_km = 130.0,
                                                               .latitude_deg = base.latitude_deg,
                                                               .longitude_deg = base.longitude_deg,
                                                               .local_time_h = base.local_time_h,
                                                               .day_of_year = base.day_of_year,
                                                               .f107 = base.f107,
                                                               .f107m = base.f107m,
                                                               .kp_delayed_3h = base.kp_delayed_3h,
                                                               .kp_mean_24h = base.kp_mean_24h});
  if (!out_mcm_on) {
    return EXIT_FAILURE;
  }
  auto out_mcm_off =
      model_mcm_off.value().Evaluate(dtm2020::OperationalInputs{.altitude_km = 130.0,
                                                                .latitude_deg = base.latitude_deg,
                                                                .longitude_deg = base.longitude_deg,
                                                                .local_time_h = base.local_time_h,
                                                                .day_of_year = base.day_of_year,
                                                                .f107 = base.f107,
                                                                .f107m = base.f107m,
                                                                .kp_delayed_3h = base.kp_delayed_3h,
                                                                .kp_mean_24h = base.kp_mean_24h});
  if (!out_mcm_off) {
    return EXIT_FAILURE;
  }

  if (AlmostEqual(out_mcm_on.value().density_g_cm3, out_mcm_off.value().density_g_cm3, 1e-22)) {
    return EXIT_FAILURE;
  }

  return EXIT_SUCCESS;
}
