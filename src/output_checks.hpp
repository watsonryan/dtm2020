/**
 * @file output_checks.hpp
 * @brief Physical output checks shared by both DTM2020 variants.
 * @author Watson
 */
#pragma once

#include "dtm2020/output.hpp"

#include <cmath>

namespace dtm2020::detail {

/**
 * @brief Check finite values and the sign of each modeled quantity.
 * @param out Temperatures in kelvin, mass densities in g/cm³ and mean relative mass.
 * @return True if every value is finite, temperatures, total density and mean mass
 *         are positive, and each species density is nonnegative.
 */
inline bool ValidOutputs(const Outputs& out) {
  for (const double x :
       {out.temperature_k, out.exospheric_temp_k, out.density_g_cm3, out.mean_mol_mass_g}) {
    if (!std::isfinite(x) || x <= 0)
      return false;
  }
  for (const double x : {out.d_h_g_cm3, out.d_he_g_cm3, out.d_o_g_cm3, out.d_n2_g_cm3,
                         out.d_o2_g_cm3, out.d_n_g_cm3}) {
    if (!std::isfinite(x) || x < 0)
      return false;
  }
  return true;
}

} // namespace dtm2020::detail
