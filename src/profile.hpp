/**
 * @file profile.hpp
 * @brief Shared thermospheric boundary conditions and prepared profile storage.
 * @author Watson
 */
#pragma once

#include "dtm2020/error.hpp"
#include "dtm2020/output.hpp"
#include "dtm2020/result.hpp"

#include <array>
#include <functional>
#include <limits>

/**
 * @namespace dtm2020::detail
 * @brief Internal coefficient readers, harmonic functions and vertical profile calculations.
 */
namespace dtm2020::detail {

// Keep the original driver's input range without rounding the supplied doubles.
/// @brief Largest altitude and operational flux supported by the reference inputs.
inline constexpr double kMaxDriver = std::numeric_limits<float>::max();
/// @brief Smallest positive solar flux supported by the reference inputs.
inline constexpr double kMinFlux = std::numeric_limits<float>::denorm_min();

/** @brief Temperature parameters and species abundances for the dtm3 and dtm5 vertical law. */
struct Column {
  double tinf;                 ///< Exospheric temperature in kelvin.
  double t120;                 ///< Temperature at 120 km in kelvin.
  double tp120;                ///< Temperature gradient at 120 km in kelvin per kilometer.
  std::array<double, 6> dbase; ///< Number densities at 120 km in cm⁻³, ordered H, He, O, N2, O2, N.
};

/** @brief Self-contained state for repeated altitude evaluations at fixed forcing. */
struct ProfileData {
  Column column{}; ///< Boundary conditions before any MCM attenuation of molecular nitrogen.
  /**
   * @brief Optional MCM correction for target altitudes up to 150 km.
   *
   * The callable owns the drivers, harmonic basis and nitrogen coefficients.
   * It maps target altitude in km to the adjusted N2 boundary number density in cm⁻³.
   */
  std::function<double(double)> transition_n2;
};

/**
 * @brief Evaluate the temperature profile and diffusive equilibrium of all six species.
 * @param column Boundary conditions including any altitude-specific N2 correction.
 * @param altitude Target altitude in km, validated by the caller before narrowing.
 * @param location Calling evaluator name for numerical diagnostics.
 * @return Temperatures in kelvin, mass densities in g/cm³ and mean relative mass,
 *         or a numerical error for an invalid profile or output.
 */
Result<Outputs, Error> EvaluateColumn(const Column& column, double altitude, const char* location);

} // namespace dtm2020::detail
