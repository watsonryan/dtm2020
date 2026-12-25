/**
 * @file operational_golden_test.cpp
 * @brief Compare the operational model with 36 Fortran reference vectors.
 * @author Watson
 */
#include <cstdlib>
#include <filesystem>
#include <string>

#include "coeff_path_config.hpp"
#include "dtm2020/logging.hpp"
#include "operational_vectors.hpp"

/// @brief Validate the reference CSV and evaluate it when coefficients are available.
/// @param argc Argument count including the program name.
/// @param argv Program name followed by an optional operational coefficient path.
/// @return Zero on success, 77 when coefficients are absent or a failure status on error.
int main(int argc, char** argv) {
  const auto log = dtm2020::MakeStderrLogSink();
  if (argc > 2 || (argc == 2 && argv[1][0] == '\0')) {
    dtm2020::Log(log, dtm2020::LogLevel::kError, "expected at most one nonempty coefficient path");
    return EXIT_FAILURE;
  }
  const dtm2020::testutil::CoeffPathConfig cfg{
      .runtime_override = (argc >= 2) ? std::filesystem::path(argv[1]) : std::filesystem::path{},
      .repo_default = std::filesystem::path(DTM2020_SOURCE_DIR) / "testdata/DTM_2020_F107_Kp.dat",
      .ci_fallback = std::string(DTM2020_OPERATIONAL_COEFF_FILE).empty()
                         ? std::filesystem::path{}
                         : std::filesystem::path(DTM2020_OPERATIONAL_COEFF_FILE),
  };
  const auto coeff_file = dtm2020::testutil::ResolveCoeffPath(cfg);
  const auto csv_file =
      std::filesystem::path(DTM2020_SOURCE_DIR) / "testdata/operational_vectors.csv";

  using dtm2020::testutil::CheckVectors;
  constexpr auto vectors = dtm2020::testutil::VectorSet::kFortran;
  if (coeff_file.empty()) {
    if (!CheckVectors(csv_file, vectors, nullptr))
      return EXIT_FAILURE;
    dtm2020::Log(log, dtm2020::LogLevel::kInfo,
                 "skipped because no external coefficient file was supplied");
    return 77;
  }

  auto model = dtm2020::Dtm2020Operational::LoadFromFile(coeff_file);
  if (!model) {
    dtm2020::LogError(log, "load failed", model.error());
    return EXIT_FAILURE;
  }

  return CheckVectors(csv_file, vectors, &model.value()) ? EXIT_SUCCESS : EXIT_FAILURE;
}
