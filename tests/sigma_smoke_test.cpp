/**
 * @file sigma_smoke_test.cpp
 * @brief Verify the raw density uncertainty polynomial at selected altitudes.
 * @author Watson
 */
#include <cstdlib>

#include "dtm2020/sigma_uncertainty.hpp"

/// @brief Check the 200 and 500 km limits and preserve a known negative polynomial result.
/// @return Zero when the altitude branches and the negative case match expectations.
int main() {
  const float low = dtm2020::SigmaFunctionPercent(0.0F, 12.0F, 100.0F, 150.0F, 120.0F, 3.0F);
  const float mid = dtm2020::SigmaFunctionPercent(0.0F, 12.0F, 100.0F, 300.0F, 120.0F, 3.0F);
  const float high = dtm2020::SigmaFunctionPercent(0.0F, 12.0F, 100.0F, 900.0F, 120.0F, 3.0F);

  if (!(low > 0.0F && low < mid && mid < high)) {
    return EXIT_FAILURE;
  }
  if (low != dtm2020::SigmaFunctionPercent(0.0F, 12.0F, 100.0F, 200.0F, 120.0F, 3.0F) ||
      high != dtm2020::SigmaFunctionPercent(0.0F, 12.0F, 100.0F, 500.0F, 120.0F, 3.0F)) {
    return EXIT_FAILURE;
  }
  // The original polynomial can be negative. Only the checked API rejects that value.
  if (!(dtm2020::SigmaFunctionPercent(8.0F, 15.0F, 365.0F, 200.0F, 220.0F, 0.0F) < 0.0F)) {
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
