/**
 * @file dtm2020_operational.hpp
 * @brief Legacy operational evaluator and coefficient layout for CGS applications.
 * @author Watson
 */
#pragma once

#include <array>
#include <filesystem>
#include <optional>

#include "dtm2020/error.hpp"
#include "dtm2020/output.hpp"
#include "dtm2020/result.hpp"

namespace dtm2020 {
namespace detail {
struct ProfileData;
}

/**
 * @brief Inputs for the operational DTM2020 model (F10.7/Kp forcing).
 */
struct OperationalInputs {
  /// @brief Altitude in km, greater than 120. The documented upper limit is 1,500 km.
  double altitude_km{};
  /// @brief Geographic latitude in degrees, from −90 to +90 inclusive.
  double latitude_deg{};
  /// @brief East longitude in degrees, wrapped to one revolution.
  double longitude_deg{};
  /// @brief Local solar time in hours, wrapped to one day.
  double local_time_h{};
  /// @brief Fractional day of year in [1, 366].
  double day_of_year{};
  /// @brief Positive daily F10.7 flux in solar flux units at t − 24 h.
  double f107{};
  /// @brief Positive trailing 81-day mean F10.7 flux in solar flux units at t.
  double f107m{};
  /// @brief Kp in [0, 9] at t − 3 h. Interpolate ap before converting it to Kp.
  double kp_delayed_3h{};
  /// @brief Mean Kp in [0, 9] over the preceding 24 hours.
  double kp_mean_24h{};
};

/**
 * @brief Operational DTM2020 evaluator backed by a parsed coefficient table.
 */
class Dtm2020Operational {
public:
  /**
   * @brief Loader options that control behavioral compatibility.
   */
  struct Options {
    /// @brief Attenuate selected N₂ terms between 120 and 150 km for MCM compatibility.
    bool emulate_mcm_transition{true};
  };

  /**
   * @brief Load operational coefficients from a file.
   * @param coeff_file Path to the DTM2020 operational coefficient file.
   * @return Loaded model on success, or an Error on failure.
   */
  [[nodiscard]] static Result<Dtm2020Operational, Error>
  LoadFromFile(const std::filesystem::path& coeff_file);

  /**
   * @brief Load operational coefficients from a file with explicit options.
   * @param coeff_file Path to the DTM2020 operational coefficient file.
   * @param options Loader/runtime compatibility options.
   * @return Loaded model on success, or an Error on failure.
   */
  [[nodiscard]] static Result<Dtm2020Operational, Error>
  LoadFromFile(const std::filesystem::path& coeff_file, Options options);

  /**
   * @brief Evaluate the model for one geophysical state vector.
   * @param in Operational model inputs.
   * @return Temperatures in kelvin and mass densities in g/cm³, or an input or numerical error.
   */
  [[nodiscard]] Result<Outputs, Error> Evaluate(const OperationalInputs& in) const;

  /**
   * @brief Estimate 1-sigma density uncertainty in percent for the given inputs.
   * @param in Operational model inputs.
   * @note This raw path assumes valid inputs. Use OperationalModel::density_uncertainty_percent
   *       for domain checks and rejection of negative estimates.
   * @return Raw empirical estimate. Check for negative or nonfinite values before use.
   */
  double DensityUncertaintyPercent(const OperationalInputs& in) const;

  /**
   * @brief Coefficient series indexed from one to match the Fortran table.
   *
   * Element zero is unused. Entries beyond the declared row count are zero-filled.
   */
  struct Coefficients {
    static constexpr int kNlatm = 96;     ///< Maximum number of coefficient records.
    std::array<double, kNlatm + 1> tt{};  ///< Exospheric temperature.
    std::array<double, kNlatm + 1> h{};   ///< Atomic hydrogen.
    std::array<double, kNlatm + 1> he{};  ///< Helium.
    std::array<double, kNlatm + 1> o{};   ///< Atomic oxygen.
    std::array<double, kNlatm + 1> az2{}; ///< Molecular nitrogen.
    std::array<double, kNlatm + 1> o2{};  ///< Molecular oxygen.
    std::array<double, kNlatm + 1> az{};  ///< Atomic nitrogen.
    std::array<double, kNlatm + 1> t0{};  ///< Temperature at 120 km.
    std::array<double, kNlatm + 1> tp{};  ///< Vertical temperature gradient at 120 km.
  };

private:
  /// @brief Share the legacy evaluation path with the checked operational API.
  friend class OperationalModel;
  /**
   * @brief Check the domain of the supplied operational drivers.
   * @param in Complete operational query before conversion to model precision.
   * @return The first input error, or an empty optional on success.
   */
  static std::optional<Error> ValidateInputs(const OperationalInputs& in);

  /**
   * @brief Evaluate a point and optionally retain the vertical boundary conditions.
   * @param[in] in Complete operational state.
   * @param[out] profile Optional profile storage. Pass null for a scalar-only evaluation.
   * @return CGS outputs or a validation or numerical error. Use the profile only on success.
   */
  Result<Outputs, Error> EvaluateImpl(const OperationalInputs& in,
                                      detail::ProfileData* profile) const;

  /**
   * @brief Construct an operational evaluator from the validated table.
   * @param coeffs Parsed operational coefficient series.
   * @param options Transition policy to apply to every evaluation.
   */
  explicit Dtm2020Operational(Coefficients coeffs, Options options)
      : coeffs_(coeffs), options_(options) {}

  Coefficients coeffs_{}; ///< Model coefficients retained for subsequent evaluations.
  Options options_{};     ///< Low-altitude compatibility policy.
};

} // namespace dtm2020
