/**
 * @file sigma_smoke_test.cpp
 * @brief Verify the raw density uncertainty polynomial at selected altitudes.
 * @author Watson
 */
#include <cmath>
#include <cstdlib>

#include "dtm2020/sigma_uncertainty.hpp"

/// @brief Check the 200 and 500 km limits and preserve a known negative polynomial result.
/// @return Zero when the altitude branches and the negative case match expectations.
int main() {
  const double low = dtm2020::SigmaFunctionPercent(0.0, 12.0, 100.0, 150.0, 120.0, 3.0);
  const double mid = dtm2020::SigmaFunctionPercent(0.0, 12.0, 100.0, 300.0, 120.0, 3.0);
  const double high = dtm2020::SigmaFunctionPercent(0.0, 12.0, 100.0, 900.0, 120.0, 3.0);

  if (!(low > 0.0 && low < mid && mid < high)) {
    return EXIT_FAILURE;
  }
  if (low != dtm2020::SigmaFunctionPercent(0.0, 12.0, 100.0, 200.0, 120.0, 3.0) ||
      high != dtm2020::SigmaFunctionPercent(0.0, 12.0, 100.0, 500.0, 120.0, 3.0)) {
    return EXIT_FAILURE;
  }
  // The solar flux term is exactly linear with slope -0.0336 per flux unit.
  const double offset = dtm2020::SigmaFunctionPercent(0., 12., 100., 300., 120.00001, 3.);
  if (!(std::abs((offset - mid) / 0.00001 + 0.0336) < 1e-8))
    return EXIT_FAILURE;

  // The original polynomial can be negative. Only the checked API rejects that value.
  if (!(dtm2020::SigmaFunctionPercent(8.0, 15.0, 365.0, 200.0, 220.0, 0.0) < 0.0)) {
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
