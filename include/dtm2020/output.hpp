/**
 * @file output.hpp
 * @brief Model temperatures, species mass densities and conversions from legacy CGS output.
 * @author Watson
 */
#pragma once

#include <array>
#include <cstddef>
#include <optional>

namespace dtm2020 {

/**
 * @brief Legacy thermospheric outputs in kelvin and g/cm³.
 *
 * The model returns partial mass densities in the order H, He, O, N₂, O₂ and N.
 * Use Sample to read the same results in SI units.
 */
struct Outputs {
  double temperature_k{};     ///< Local temperature in kelvin.
  double exospheric_temp_k{}; ///< Exospheric temperature in kelvin.
  double density_g_cm3{};     ///< Total mass density in g/cm³.
  double mean_mol_mass_g{};   ///< Dimensionless mean mass relative to the model hydrogen mass.

  /**
   * @brief Read the dimensionless mean mass ratio.
   * @return Mean particle mass divided by the model hydrogen mass.
   */
  [[nodiscard]] constexpr double mean_relative_mass() const noexcept { return mean_mol_mass_g; }

  /**
   * @brief Convert the total mass density to SI units.
   * @return Total density in kg/m³, equal to 1,000 times the value in g/cm³.
   */
  [[nodiscard]] constexpr double mass_density_kg_m3() const noexcept {
    return 1000.0 * density_g_cm3;
  }

  double d_h_g_cm3{};  ///< Atomic hydrogen mass density in g/cm³.
  double d_he_g_cm3{}; ///< Helium mass density in g/cm³.
  double d_o_g_cm3{};  ///< Atomic oxygen mass density in g/cm³.
  double d_n2_g_cm3{}; ///< Molecular nitrogen mass density in g/cm³.
  double d_o2_g_cm3{}; ///< Molecular oxygen mass density in g/cm³.
  double d_n_g_cm3{};  ///< Atomic nitrogen mass density in g/cm³.
};

/// @brief Species for which DTM2020 supplies a partial mass density.
enum class Species {
  AtomicHydrogen,    ///< H.
  Helium,            ///< He.
  AtomicOxygen,      ///< O.
  MolecularNitrogen, ///< N₂.
  MolecularOxygen,   ///< O₂.
  AtomicNitrogen     ///< N.
};

/**
 * @brief Temperature, composition and SI mass densities at one evaluated point.
 *
 * Default construction initializes an output slot for a batch result. Read a sample only after
 * successful evaluation or within the completed prefix reported by BatchError.
 */
class Sample {
public:
  /// @brief Create a zero-initialized destination for batch output.
  constexpr Sample() = default;

  /**
   * @brief Wrap an existing legacy output without recomputing the model.
   * @param out CGS values to copy. The constructor does not validate them.
   */
  explicit constexpr Sample(const Outputs& out) : out_(out) {}

  /**
   * @brief Convert the total mass density to SI units.
   * @return Total density in kg/m³, equal to 1,000 times the value in g/cm³.
   */
  [[nodiscard]] constexpr double mass_density_kg_m3() const noexcept {
    return out_.mass_density_kg_m3();
  }

  /**
   * @brief Read the temperature at the query altitude.
   * @return Local temperature in kelvin.
   */
  [[nodiscard]] constexpr double temperature_k() const noexcept { return out_.temperature_k; }

  /**
   * @brief Read the asymptotic temperature of the profile.
   * @return Exospheric temperature in kelvin.
   */
  [[nodiscard]] constexpr double exospheric_temperature_k() const noexcept {
    return out_.exospheric_temp_k;
  }

  /**
   * @brief Read the dimensionless mean mass ratio.
   * @return Mean particle mass divided by the model hydrogen mass.
   */
  [[nodiscard]] constexpr double mean_relative_mass() const noexcept {
    return out_.mean_relative_mass();
  }

  /**
   * @brief Convert the relative mass to a particle mass.
   * @return Mean particle mass in kg using the model mass unit of 1.6606 × 10⁻²⁷ kg.
   */
  [[nodiscard]] constexpr double mean_particle_mass_kg() const noexcept {
    return mean_relative_mass() * 1.6606e-27;
  }

  /**
   * @brief Look up one species in the model composition.
   * @param species Constituent whose mass density is requested.
   * @return Partial mass density in kg/m³, including zero for a modeled zero,
   *         or an empty optional for an unrecognized species.
   */
  [[nodiscard]] constexpr std::optional<double>
  partial_density_kg_m3(Species species) const noexcept {
    const std::array partial{out_.d_h_g_cm3,  out_.d_he_g_cm3, out_.d_o_g_cm3,
                             out_.d_n2_g_cm3, out_.d_o2_g_cm3, out_.d_n_g_cm3};
    const auto i = static_cast<std::size_t>(species);
    if (i >= partial.size())
      return std::nullopt;
    return 1000.0 * partial[i];
  }

  /**
   * @brief Copy the underlying values for a CGS consumer.
   * @return Legacy outputs including density in g/cm³ and the dimensionless mass ratio.
   */
  [[nodiscard]] constexpr Outputs legacy() const noexcept { return out_; }

private:
  Outputs out_{}; ///< Original CGS result, converted only by the SI accessors.
};

} // namespace dtm2020
