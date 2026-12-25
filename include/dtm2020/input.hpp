/**
 * @file input.hpp
 * @brief Coordinates, solar fluxes and geomagnetic histories for DTM2020 queries.
 * @author Watson
 */
#pragma once

#include "dtm2020/error.hpp"

#include <array>
#include <expected>
#include <limits>
#include <span>

namespace dtm2020 {

/**
 * @brief Operational inputs for a single location and time t.
 *
 * Supply all nine fields. Missing values default to NaN so that an absent Kp observation
 * is distinguishable from quiet activity. The caller supplies local solar time.
 */
struct OperationalQuery {
  /// @brief Altitude in km, greater than 120. The documented upper limit is 1,500 km.
  double altitude_km{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Geographic latitude in degrees, from −90 to +90 inclusive.
  double latitude_deg{std::numeric_limits<double>::quiet_NaN()};
  /// @brief East longitude in degrees, wrapped to one revolution.
  double longitude_deg{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Local solar time in hours, wrapped to one day.
  double local_solar_time_hours{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Fractional day of year in [1, 366].
  double day_of_year{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Positive daily F10.7 flux in solar flux units at t − 24 h.
  double f107_previous_day{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Positive trailing 81-day mean F10.7 flux in solar flux units at t.
  double f107_average{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Kp in [0, 9] at t − 3 h. Interpolate ap before converting it to Kp.
  double kp_delayed_3h{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Mean Kp in [0, 9] over the preceding 24 hours.
  double kp_mean_24h{std::numeric_limits<double>::quiet_NaN()};
};

#ifdef DTM2020_ENABLE_RESEARCH
/**
 * @brief The ten ap60 drivers used by the research model.
 *
 * Use ap60 in [0, 657]. The evaluator performs the conversion to Hp internally.
 * Delays are measured backwards from the evaluation time t. Each range includes both
 * endpoints. Use from_hourly() to compute the means from a single observation series.
 */
struct Ap60History {
  /// @brief ap60 at t − 4 h.
  double four_hours_ago{std::numeric_limits<double>::quiet_NaN()};
  /// @brief ap60 at the evaluation time t.
  double current{std::numeric_limits<double>::quiet_NaN()};
  /// @brief ap60 at t − 1 h.
  double one_hour_ago{std::numeric_limits<double>::quiet_NaN()};
  /// @brief ap60 at t − 2 h.
  double two_hours_ago{std::numeric_limits<double>::quiet_NaN()};
  /// @brief ap60 at t − 3 h.
  double three_hours_ago{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Mean ap60 over the 24-hour window ending at t.
  double average_24h{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Mean ap60 at delays of 5, 6 and 7 hours.
  double average_5_to_7h{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Mean ap60 at delays of 9, 10 and 11 hours.
  double average_9_to_11h{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Mean ap60 at delays of 14, 15 and 16 hours.
  double average_14_to_16h{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Mean ap60 at delays of 19, 20 and 21 hours.
  double average_19_to_21h{std::numeric_limits<double>::quiet_NaN()};

  /**
   * @brief Pack a complete day of hourly ap60 observations.
   * @param hours_ago Newest-first observations. Element i is the value at t − i hours.
   * @return The five individual drivers and five means, or ErrorCode::kInvalidInput
   *         if any observation is nonfinite or outside [0, 657].
   * @note The 24-hour mean uses delays 0 through 23, including the current observation.
   */
  [[nodiscard]] static std::expected<Ap60History, Error>
  from_hourly(std::span<const double, 24> hours_ago);

  /**
   * @brief Pack the named drivers in the order expected by ResearchInputs.
   * @return Delays 4, 0, 1, 2 and 3 h, the 24-hour mean, then means for delays
   *         5–7, 9–11, 14–16 and 19–21 h. Packing does not validate the values.
   */
  [[nodiscard]] constexpr std::array<double, 10> as_array() const noexcept {
    return {four_hours_ago,    current,          one_hour_ago,    two_hours_ago,
            three_hours_ago,   average_24h,      average_5_to_7h, average_9_to_11h,
            average_14_to_16h, average_19_to_21h};
  }
};

/**
 * @brief Research inputs for a single location and time t.
 *
 * Supply both F30 values on the model's F10.7 scale. The evaluator requires every field
 * to be finite, including the ten entries of the hourly history.
 */
struct ResearchQuery {
  /// @brief Altitude in km, greater than 120. The documented upper limit is 1,500 km.
  double altitude_km{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Geographic latitude in degrees, from −90 to +90 inclusive.
  double latitude_deg{std::numeric_limits<double>::quiet_NaN()};
  /// @brief East longitude in degrees, wrapped to one revolution.
  double longitude_deg{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Local solar time in hours, wrapped to one day.
  double local_solar_time_hours{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Fractional day of year in [1, 366].
  double day_of_year{std::numeric_limits<double>::quiet_NaN()};
  /// @brief Daily F30 at t − 24 h, rescaled to a positive F10.7 equivalent.
  double f30_previous_day{std::numeric_limits<double>::quiet_NaN()};
  /// @brief 81-day mean F30 at t, rescaled to a positive F10.7 equivalent.
  double f30_average{std::numeric_limits<double>::quiet_NaN()};
  Ap60History ap60{}; ///< Hourly activity and means ending at the evaluation time.
};
#endif

} // namespace dtm2020
