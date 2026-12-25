/**
 * @file operational_vectors.hpp
 * @brief Read operational regression vectors and compare every output field.
 * @author Watson
 */
#pragma once

#include "dtm2020/dtm2020_operational.hpp"

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <sstream>
#include <string>
#include <string_view>

namespace dtm2020::testutil {

/// @brief Select a CSV schema for one of the independent Fortran fixtures.
enum class VectorSet { kFortran, kSynthetic };

/// @var VectorSet::kFortran
/// @brief Reference rows from the double-precision Fortran driver.

/// @var VectorSet::kSynthetic
/// @brief Fortran rows generated with the bundled synthetic coefficients.

/// @brief Associate a CSV column with its corresponding model output.
struct OutputColumn {
  std::string_view name;   ///< Expected header text.
  double Outputs::* value; ///< Pointer to the corresponding legacy output member.
};

/// @brief Ten expected output columns in the order shared by both fixtures.
inline constexpr std::array<OutputColumn, 10> kOutputs{{
    {"temperature_k", &Outputs::temperature_k},
    {"exospheric_temp_k", &Outputs::exospheric_temp_k},
    {"density_g_cm3", &Outputs::density_g_cm3},
    {"mean_mol_mass_g", &Outputs::mean_mol_mass_g},
    {"d_h_g_cm3", &Outputs::d_h_g_cm3},
    {"d_he_g_cm3", &Outputs::d_he_g_cm3},
    {"d_o_g_cm3", &Outputs::d_o_g_cm3},
    {"d_n2_g_cm3", &Outputs::d_n2_g_cm3},
    {"d_o2_g_cm3", &Outputs::d_o2_g_cm3},
    {"d_n_g_cm3", &Outputs::d_n_g_cm3},
}};

/// @brief Apply the Fortran validation tolerance without a floor for trace densities.
/// @param actual Value returned by the model.
/// @param expected Value read from the reference row.
/// @return True for finite, nonnegative values within tolerance, requiring exact reference zeros.
inline bool Matches(double actual, double expected) {
  return std::isfinite(actual) && actual >= 0 && std::isfinite(expected) && expected >= 0 &&
         std::abs(actual - expected) <= 1e-11 * expected;
}

/// @brief Validate the CSV schema and row count, then compare available model results.
/// @param path CSV file containing nine input and ten output columns.
/// @param set Fixture type specifying the header and row count.
/// @param model Loaded operational model, or null to check only the fixture structure and values.
/// @return True if the file is well formed and every requested comparison passes.
inline bool CheckVectors(const std::filesystem::path& path, VectorSet set,
                         const Dtm2020Operational* model) {
  std::ifstream file(path);
  file.imbue(std::locale::classic());
  std::string header = set == VectorSet::kFortran
                           ? "altitude_km,latitude_deg,longitude_deg,local_time_h,day_of_year,f107,"
                             "f107m,kp_delayed_3h,kp_mean_24h"
                           : "alt_km,lat_deg,lon_deg,lt_h,doy,f107,f107m,kp3h,kp24h";
  for (const auto& col : kOutputs) {
    header += ',';
    header += col.name;
  }
  std::string line;
  if (!std::getline(file, line) || (line != header && line != header + '\r')) {
    std::cerr << path << " has a missing or invalid column header\n";
    return false;
  }

  std::size_t count = 0;
  while (std::getline(file, line)) {
    ++count;
    std::istringstream fields(line);
    fields.imbue(std::locale::classic());
    std::array<double, 9 + kOutputs.size()> values{};
    for (std::size_t i = 0; i < values.size(); ++i) {
      char delimiter;
      if ((i > 0 && (!(fields >> delimiter) || delimiter != ',')) || !(fields >> values[i]) ||
          !std::isfinite(values[i])) {
        std::cerr << path << " invalid value or delimiter at line " << count + 1 << ", column "
                  << i + 1 << '\n';
        return false;
      }
    }
    if (!(fields >> std::ws).eof()) {
      std::cerr << path << " unexpected data at line " << count + 1 << '\n';
      return false;
    }
    if (!model)
      continue;
    const OperationalInputs input{values[0], values[1], values[2], values[3], values[4],
                                  values[5], values[6], values[7], values[8]};
    const auto sample = model->Evaluate(input);
    if (!sample) {
      std::cerr << path << " evaluation failed at line " << count + 1 << " "
                << FormatError(sample.error()) << '\n';
      return false;
    }
    for (std::size_t i = 0; i < kOutputs.size(); ++i) {
      const auto& col = kOutputs[i];
      const double actual = sample.value().*col.value;
      const double expected = values[i + 9];
      if (!Matches(actual, expected)) {
        std::cerr << path << " line " << count + 1 << " " << col.name << std::setprecision(17)
                  << " expected " << expected << ", got " << actual << '\n';
        return false;
      }
    }
  }
  const std::size_t expected_rows = set == VectorSet::kFortran ? 36 : 256;
  if (file.bad() || count != expected_rows) {
    std::cerr << path << " read " << count << " rows, expected " << expected_rows << '\n';
    return false;
  }
  return true;
}

} // namespace dtm2020::testutil
