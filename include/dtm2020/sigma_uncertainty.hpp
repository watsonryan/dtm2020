/**
 * @file sigma_uncertainty.hpp
 * @brief Raw density uncertainty polynomial for the operational model.
 * @author Watson
 */
#pragma once

namespace dtm2020 {

/**
 * @brief Estimate 1-sigma density uncertainty in percent.
 * @param latitude_deg Geodetic latitude in degrees.
 * @param local_time_h Local solar time in hours, already normalized to one day.
 * @param day_of_year Day-of-year in [1, 366].
 * @param altitude_km Altitude in km. The fit holds its endpoint values outside 200–500 km.
 * @param f107m 81-day mean F10.7 index.
 * @param kp_delayed_3h Kp in [0, 9] at the evaluation time minus three hours.
 * @return Raw percentage. The empirical fit can yield a negative estimate.
 * @see OperationalModel::density_uncertainty_percent for the checked estimate.
 */
float SigmaFunctionPercent(float latitude_deg,
                           float local_time_h,
                           float day_of_year,
                           float altitude_km,
                           float f107m,
                           float kp_delayed_3h);

}  // namespace dtm2020
