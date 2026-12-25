/**
 * @file main.cpp
 * @brief Exercise the installed or embedded CMake target from a downstream executable.
 * @author Watson
 */
#include <cmath>

#include "dtm2020/dtm2020.hpp"
#include "dtm2020/dtm2020_operational.hpp"
#ifdef DTM2020_ENABLE_RESEARCH
#include "dtm2020/dtm2020_research.hpp"
#endif

#ifdef EXPECT_RESEARCH
#if EXPECT_RESEARCH != defined(DTM2020_ENABLE_RESEARCH)
#error "Research availability must propagate through the CMake target"
#endif
#endif

/// @brief Compare legacy and checked SI densities and verify optional research linkage.
/// @param argc Argument count including the program name.
/// @param argv Program name followed by the synthetic operational coefficient path.
/// @return Zero on success or a code from 1 through 6 identifying the failed step.
int main(int argc, char** argv) {
  if (argc != 2)
    return 1;
  const auto model = dtm2020::Dtm2020Operational::LoadFromFile(argv[1]);
  if (!model)
    return 2;

  // First sample from the bundled synthetic regression vectors.
  const dtm2020::OperationalInputs input{121., -90., -360., 0., 1., 70., 70., 0., 0.};
  const auto out = model.value().Evaluate(input);
  if (!out || !(std::abs(out.value().mass_density_kg_m3() / 1.1342920578577805e-8 - 1.) < 1e-11))
    return 3;

#ifdef DTM2020_ENABLE_RESEARCH
  const auto missing = dtm2020::Dtm2020Research::LoadFromFile("");
  if (missing || missing.error().code != dtm2020::ErrorCode::kFileOpenFailed)
    return 4;
#endif
  const auto modern = dtm2020::OperationalModel::load(argv[1]);
  if (!modern)
    return 5;
  const auto sample =
      modern->evaluate(dtm2020::OperationalQuery{121., -90., -360., 0., 1., 70., 70., 0., 0.});
  if (!sample || sample->mass_density_kg_m3() != out.value().mass_density_kg_m3())
    return 6;
  return 0;
}
