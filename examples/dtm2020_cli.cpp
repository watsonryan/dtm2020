/**
 * @file dtm2020_cli.cpp
 * @brief Evaluate one operational sample and print legacy or SI output fields.
 * @author Watson
 */
#include "dtm2020/dtm2020.hpp"
#include "dtm2020/logging.hpp"

#include <cerrno>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string_view>

/// @brief Parse the operational command-line arguments.
namespace {
/// @brief Parse a complete numeric argument before model validation.
/// @param text Null-terminated command-line token.
/// @param[out] out Conversion result, usable only on success.
/// @return True if strtod consumed the entire token without setting errno.
bool ParseDoubleArg(const char* text, double& out) {
  errno = 0;
  char* end = nullptr;
  out = std::strtod(text, &end);
  return errno == 0 && end != text && *end == '\0';
}
} // namespace

/// @brief Load an operational table, evaluate a query and print four named quantities.
/// @param argc Argument count including the program name.
/// @param argv Program name followed by optional --si, a coefficient path and nine inputs.
/// @return Zero on success or a failure status for usage, loading or evaluation errors.
int main(int argc, char** argv) {
  const auto log = dtm2020::MakeStderrLogSink();
  const bool si = argc > 1 && std::string_view(argv[1]) == "--si";
  if (si) {
    ++argv;
    --argc;
  }
  if (argc != 11) {
    dtm2020::Log(log, dtm2020::LogLevel::kError,
                 "usage: dtm2020_cli [--si] <coeff_file> <alt_km> <lat_deg> <lon_deg> <lt_h> <doy> "
                 "<f107_previous_day> <f107_average> <kp_delayed_3h> <kp_mean_24h>");
    return EXIT_FAILURE;
  }

  dtm2020::OperationalQuery in{};
  if (!ParseDoubleArg(argv[2], in.altitude_km) || !ParseDoubleArg(argv[3], in.latitude_deg) ||
      !ParseDoubleArg(argv[4], in.longitude_deg) ||
      !ParseDoubleArg(argv[5], in.local_solar_time_hours) ||
      !ParseDoubleArg(argv[6], in.day_of_year) || !ParseDoubleArg(argv[7], in.f107_previous_day) ||
      !ParseDoubleArg(argv[8], in.f107_average) || !ParseDoubleArg(argv[9], in.kp_delayed_3h) ||
      !ParseDoubleArg(argv[10], in.kp_mean_24h)) {
    dtm2020::Log(log, dtm2020::LogLevel::kError, "expected nine floating-point values");
    return EXIT_FAILURE;
  }
  const auto model = dtm2020::OperationalModel::load(argv[1]);
  if (!model) {
    dtm2020::LogError(log, "load error", model.error());
    return EXIT_FAILURE;
  }
  const auto out = model->evaluate(in);
  if (!out) {
    dtm2020::LogError(log, "evaluate error", out.error());
    return EXIT_FAILURE;
  }

  std::cout << std::setprecision(10) << "temperature_k=" << out->temperature_k() << '\n'
            << "exospheric_temp_k=" << out->exospheric_temperature_k() << '\n';
  if (si) {
    std::cout << "mass_density_kg_m3=" << out->mass_density_kg_m3() << '\n'
              << "mean_particle_mass_kg=" << out->mean_particle_mass_kg() << '\n';
  } else {
    std::cout << "density_g_cm3=" << out->legacy().density_g_cm3 << '\n'
              << "mean_mol_mass_g=" << out->mean_relative_mass() << '\n';
  }
  return EXIT_SUCCESS;
}
