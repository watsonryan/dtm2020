/**
 * @file sigma_uncertainty.cpp
 * @brief Empirical one-sigma density uncertainty for the operational DTM2020 model.
 * @author Watson
 */

#include "dtm2020/sigma_uncertainty.hpp"

namespace dtm2020 {
/** @brief Individual polynomial contributions to the empirical density uncertainty. */
namespace {

/**
 * @brief Evaluate one uncertainty polynomial in increasing power order.
 * @param x Driver value in the units used by its fit.
 * @param c Coefficients from the constant term through the highest power.
 * @param degree Highest power of x, one less than the coefficient count.
 * @return Additive contribution in percentage points.
 */
float StdPoly(float x, const float* c, int degree) {
  float y = 0.0F;
  float xp = 1.0F;
  for (int i = 0; i <= degree; ++i) {
    y += c[i] * xp;
    xp *= x;
  }
  return y;
}

/**
 * @brief Evaluate the linear solar flux contribution.
 * @param x Mean F10.7 over 81 days in solar flux units.
 * @return Solar flux contribution in percentage points.
 */
float StdFpM(float x) {
  constexpr float c[] = {26.04F, -3.36e-2F};
  return StdPoly(x, c, 1);
}

/**
 * @brief Evaluate the cubic geomagnetic contribution.
 * @param x Kp index delayed by three hours.
 * @return Activity contribution in percentage points.
 */
float StdKpM(float x) {
  constexpr float c[] = {22.47F, 7.46e-1F, -1.99e-1F, 6.56e-2F};
  return StdPoly(x, c, 3);
}

/**
 * @brief Evaluate the quadratic latitude contribution.
 * @param x Geographic latitude in degrees.
 * @return Latitude contribution in percentage points.
 */
float StdAlatM(float x) {
  constexpr float c[] = {22.33F, -7.19e-3F, 4.72e-4F};
  return StdPoly(x, c, 2);
}

/**
 * @brief Evaluate the cubic local solar time contribution.
 * @param x Local solar time in hours.
 * @return Local time contribution in percentage points.
 */
float StdHlM(float x) {
  constexpr float c[] = {28.53F, -3.95e-1F, -5.64e-2F, 3.15e-3F};
  return StdPoly(x, c, 3);
}

/**
 * @brief Evaluate the linear altitude contribution within the fitted interval.
 * @param x Altitude in km after clamping to the 200 to 500 km interval.
 * @return Altitude contribution in percentage points.
 */
float StdAltiM(float x) {
  constexpr float c[] = {-9.73F, 7.92e-2F};
  return StdPoly(x, c, 1);
}

/**
 * @brief Evaluate the linear day-of-year contribution.
 * @param x Fractional day of year from 1 to 366.
 * @return Seasonal contribution in percentage points.
 */
float StdDayM(float x) {
  constexpr float c[] = {23.15F, -3.91e-3F};
  return StdPoly(x, c, 1);
}

}  // namespace

float SigmaFunctionPercent(float latitude_deg,
                           float local_time_h,
                           float day_of_year,
                           float altitude_km,
                           float f107m,
                           float kp_delayed_3h) {
  // Preserve the two fitted offsets and final addition order from sigma_function.
  constexpr float kCopt = 0.929F;
  constexpr float kRes = 112.79F;

  // The reference extends the fit outside its calibration interval by holding
  // only the altitude contribution at the nearest endpoint.
  float alt_for_sigma = altitude_km;
  if (altitude_km < 200.0F) {
    alt_for_sigma = 200.0F;
  } else if (altitude_km > 500.0F) {
    alt_for_sigma = 500.0F;
  }

  const float sigma_alat = StdAlatM(latitude_deg);
  const float sigma_hl = StdHlM(local_time_h);
  const float sigma_day = StdDayM(day_of_year);
  const float sigma_alti = StdAltiM(alt_for_sigma);
  const float sigma_fp = StdFpM(f107m);
  const float sigma_kp = StdKpM(kp_delayed_3h);

  return sigma_alat + sigma_hl + sigma_day + sigma_alti + sigma_fp + sigma_kp + kCopt - kRes;
}

}  // namespace dtm2020
