/**
 * @file dtm2020_research.hpp
 * @brief Legacy research evaluator and coefficient layout for CGS applications.
 * @author Watson
 */
#pragma once

#include <array>
#include <filesystem>

#include "dtm2020/dtm2020_operational.hpp"

namespace dtm2020 {

/**
 * @brief Inputs for the research DTM2020 model (F30/ap60 forcing).
 */
struct ResearchInputs {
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
  /// @brief Daily F30 at t − 24 h, rescaled to a positive F10.7 equivalent.
  double f30{};
  /// @brief 81-day mean F30 at t, rescaled to a positive F10.7 equivalent.
  double f30m{};
  /**
   * @brief Hourly ap60 in [0, 657], in the order returned by Ap60History::as_array().
   *
   * Supply delays 4, 0, 1, 2 and 3 h, the 24-hour mean, then means for delays
   * 5–7, 9–11, 14–16 and 19–21 h. Both endpoints are included.
   */
  std::array<double, 10> ap60{};
};

/**
 * @brief Research DTM2020 evaluator for the F30/Hp60 driver path.
 */
class Dtm2020Research {
public:
  /**
   * @brief Load research coefficients from a file.
   * @param coeff_file Path to the DTM2020 research coefficient file.
   * @return Loaded model on success, or an Error on failure.
   */
  [[nodiscard]] static Result<Dtm2020Research, Error>
  LoadFromFile(const std::filesystem::path& coeff_file);

  /**
   * @brief Evaluate the research model for one geophysical state vector.
   * @param in Research model inputs.
   * @return Temperatures in kelvin and mass densities in g/cm³, or an input or numerical error.
   */
  [[nodiscard]] Result<Outputs, Error> Evaluate(const ResearchInputs& in) const;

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
  /// @brief Share the legacy evaluation path with the checked research API.
  friend class ResearchModel;

  /**
   * @brief Evaluate a point and optionally retain the vertical boundary conditions.
   * @param[in] in Complete research state.
   * @param[out] profile Optional profile storage. Pass null for a scalar-only evaluation.
   * @return CGS outputs or a validation or numerical error. Use the profile only on success.
   */
  Result<Outputs, Error> EvaluateImpl(const ResearchInputs& in, detail::ProfileData* profile) const;

  /**
   * @brief Construct a research evaluator from the validated table.
   * @param coeffs Parsed research coefficient series.
   */
  explicit Dtm2020Research(Coefficients coeffs) : coeffs_(coeffs) {}
  Coefficients coeffs_{}; ///< Model coefficients retained for subsequent evaluations.
};

} // namespace dtm2020
