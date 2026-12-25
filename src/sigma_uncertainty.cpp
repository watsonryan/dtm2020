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
double StdPoly(double x, const double* c, int degree) {
  double y = 0.0;
  double xp = 1.0;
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
double StdFpM(double x) {
  constexpr double c[] = {26.04, -3.36e-2};
  return StdPoly(x, c, 1);
}

/**
 * @brief Evaluate the cubic geomagnetic contribution.
 * @param x Kp index delayed by three hours.
 * @return Activity contribution in percentage points.
 */
double StdKpM(double x) {
  constexpr double c[] = {22.47, 7.46e-1, -1.99e-1, 6.56e-2};
  return StdPoly(x, c, 3);
}

/**
 * @brief Evaluate the quadratic latitude contribution.
 * @param x Geographic latitude in degrees.
 * @return Latitude contribution in percentage points.
 */
double StdAlatM(double x) {
  constexpr double c[] = {22.33, -7.19e-3, 4.72e-4};
  return StdPoly(x, c, 2);
}

/**
 * @brief Evaluate the cubic local solar time contribution.
 * @param x Local solar time in hours.
 * @return Local time contribution in percentage points.
 */
double StdHlM(double x) {
  constexpr double c[] = {28.53, -3.95e-1, -5.64e-2, 3.15e-3};
  return StdPoly(x, c, 3);
}

/**
 * @brief Evaluate the linear altitude contribution within the fitted interval.
 * @param x Altitude in km after clamping to the 200 to 500 km interval.
 * @return Altitude contribution in percentage points.
 */
double StdAltiM(double x) {
  constexpr double c[] = {-9.73, 7.92e-2};
  return StdPoly(x, c, 1);
}

/**
 * @brief Evaluate the linear day-of-year contribution.
 * @param x Fractional day of year from 1 to 366.
 * @return Seasonal contribution in percentage points.
 */
double StdDayM(double x) {
  constexpr double c[] = {23.15, -3.91e-3};
  return StdPoly(x, c, 1);
}

} // namespace

double SigmaFunctionPercent(double latitude_deg, double local_time_h, double day_of_year,
                            double altitude_km, double f107m, double kp_delayed_3h) {
  // Preserve the two fitted offsets and final addition order from sigma_function.
  constexpr double kCopt = 0.929;
  constexpr double kRes = 112.79;

  // The reference extends the fit outside its calibration interval by holding
  // only the altitude contribution at the nearest endpoint.
  double alt_for_sigma = altitude_km;
  if (altitude_km < 200.0) {
    alt_for_sigma = 200.0;
  } else if (altitude_km > 500.0) {
    alt_for_sigma = 500.0;
  }

  const double sigma_alat = StdAlatM(latitude_deg);
  const double sigma_hl = StdHlM(local_time_h);
  const double sigma_day = StdDayM(day_of_year);
  const double sigma_alti = StdAltiM(alt_for_sigma);
  const double sigma_fp = StdFpM(f107m);
  const double sigma_kp = StdKpM(kp_delayed_3h);

  return sigma_alat + sigma_hl + sigma_day + sigma_alti + sigma_fp + sigma_kp + kCopt - kRes;
}

} // namespace dtm2020
