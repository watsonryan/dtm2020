/**
 * @file research_smoke_test.cpp
 * @brief Exercise legacy research evaluation with synthetic F30 and ap60 data.
 * @author Watson
 */
#include <cmath>
#include <cstdlib>
#include <filesystem>

#include "dtm2020/dtm2020_research.hpp"

/// @brief Check finite outputs, hydrogen response to strong activity and rejection of bad inputs.
/// @return Zero if all checks for the enabled research model pass.
int main() {
#ifdef DTM2020_ENABLE_RESEARCH
  const auto coeff_file =
      std::filesystem::path(DTM2020_SOURCE_DIR) / "testdata/research_synthetic_coeff.dat";

  auto model = dtm2020::Dtm2020Research::LoadFromFile(coeff_file);
  if (!model) {
    return EXIT_FAILURE;
  }

  dtm2020::ResearchInputs in{};
  in.altitude_km = 220.0;
  in.latitude_deg = 10.0;
  in.longitude_deg = 25.0;
  in.local_time_h = 5.0;
  in.day_of_year = 123.0;
  in.f30 = 130.0;
  in.f30m = 120.0;
  in.ap60 = {6.0, 5.0, 5.5, 5.8, 6.1, 5.2, 5.1, 5.0, 4.9, 4.8};

  auto out = model.value().Evaluate(in);
  if (!out) {
    return EXIT_FAILURE;
  }

  if (!std::isfinite(out.value().temperature_k) || !std::isfinite(out.value().density_g_cm3) ||
      out.value().density_g_cm3 <= 0.0) {
    return EXIT_FAILURE;
  }

  // With uniform histories, ap60 of 294 and 388 map to Hp of 9 and 10.
  // H is the fourth call after exospheric temperature, T120 and its slope.
  in.ap60.fill(294);
  const auto base = model.value().Evaluate(in);
  in.ap60.fill(388);
  const auto damped = model.value().Evaluate(in);
  if (!base || !damped)
    return EXIT_FAILURE;
  const auto ratio = damped.value().d_h_g_cm3 / base.value().d_h_g_cm3;
  if (!(std::abs(ratio - std::exp(0.1 / 625.0)) < 1e-12))
    return EXIT_FAILURE;

  in.ap60[9] = 658;
  if (model.value().Evaluate(in))
    return EXIT_FAILURE;
  in.ap60[9] = 0;
  in.f30 = 1e12;
  if (model.value().Evaluate(in))
    return EXIT_FAILURE;
  return EXIT_SUCCESS;
#else
  return EXIT_SUCCESS;
#endif
}
