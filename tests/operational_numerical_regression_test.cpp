/**
 * @file operational_numerical_regression_test.cpp
 * @brief Guard operational outputs against changes using frozen synthetic vectors.
 * @author Watson
 */
#include <cstdlib>
#include <filesystem>

#include "dtm2020/logging.hpp"
#include "operational_vectors.hpp"

/// @brief Compare all ten output fields across 256 cases with bundled coefficients.
/// @return Zero if the table loads and all rows agree within the synthetic tolerances.
int main() {
  const auto data = std::filesystem::path(DTM2020_SOURCE_DIR) / "testdata";
  const auto model =
      dtm2020::Dtm2020Operational::LoadFromFile(data / "operational_regression_coeff.dat");
  if (!model) {
    dtm2020::LogError(dtm2020::MakeStderrLogSink(), "load failed", model.error());
    return EXIT_FAILURE;
  }
  constexpr auto vectors = dtm2020::testutil::VectorSet::kSynthetic;
  return dtm2020::testutil::CheckVectors(data / "operational_regression_vectors.csv", vectors,
                                         &model.value())
             ? EXIT_SUCCESS
             : EXIT_FAILURE;
}
