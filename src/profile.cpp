/**
 * @file profile.cpp
 * @brief Vertical temperature and species density calculations for both DTM2020 variants.
 * @author Watson
 */
#include "profile.hpp"
#include "dtm2020/model.hpp"
#include "output_checks.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

namespace dtm2020::detail {

Result<Outputs, Error> EvaluateColumn(const Column& column, float alti, const char* location) {
  const auto& [tinf, t120, tp120, dbase] = column;
  const auto fail = [&](const char* message) {
    return Result<Outputs, Error>::Err(
        MakeError(ErrorCode::kNumericalFailure, message, {}, location));
  };
  if (!std::isfinite(tinf) || !std::isfinite(t120) || !std::isfinite(tp120) || tinf <= 0 ||
      t120 <= 0 || tinf == t120 || tp120 == 0)
    return fail("invalid temperature profile");

  // In boundary-density order, use the reference thermal diffusion factors,
  // integer mass numbers and particle masses in grams.
  constexpr std::array<float, 6> alefa = {-0.40F, -0.38F, 0.0F, 0.0F, 0.0F, 0.0F};
  constexpr std::array<int, 6> ma = {1, 4, 16, 28, 32, 14};
  constexpr std::array<float, 6> vma = {1.6606e-24F,  6.6423e-24F,  26.569e-24F,
                                        46.4958e-24F, 53.1381e-24F, 23.2479e-24F};

  // Earth radius and boundary altitude are in km. The scaled gas constant
  // pairs these distances with surface gravity in cm/s².
  constexpr float re = 6356.77F;
  constexpr float rgas = 831.4F;
  constexpr float gsurf = 980.665F;
  constexpr float zlb = 120.0F;

  // The temperature approaches tinf exponentially in geopotential height.
  // sigma is the inverse scale in km⁻¹ and zeta is measured from 120 km.
  const float sigma = tp120 / (tinf - t120);
  if (!std::isfinite(sigma) || sigma == 0)
    return fail("invalid temperature gradient");
  const float dzeta = (re + zlb) / (re + alti);
  const float zeta = (alti - zlb) * dzeta;
  const float sigzeta = sigma * zeta;
  const float expsz = std::exp(-sigzeta);
  const float tz = tinf - (tinf - t120) * expsz;

  if (!std::isfinite(tz) || tz <= 0)
    return fail("invalid temperature");
  float ro = 0.0F;
  std::array<float, 6> cc = {0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};
  std::array<float, 6> d = {0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};

  float glb = gsurf / ((1.0F + zlb / re) * (1.0F + zlb / re));
  glb = glb / (sigma * rgas * tinf);
  const float t120tz = t120 / tz;

  // Transport each boundary number density to the target height, then
  // multiply by particle mass to get its contribution in g/cm³.
  for (std::size_t i = 0; i < d.size(); ++i) {
    const float gamma = static_cast<float>(ma[i]) * glb;
    const float upapg = 1.0F + alefa[i] + gamma;
    const float fz = std::pow(t120tz, upapg) * std::exp(-sigzeta * gamma);
    cc[i] = dbase[i] * fz;
    d[i] = cc[i] * vma[i];
    ro += d[i];
  }

  if (!(ro > 0.0F))
    return fail("invalid total density");
  // Dividing by the equivalent hydrogen mass density makes wmm dimensionless.
  const float mass_scale = vma[0] * (cc[0] + cc[1] + cc[2] + cc[3] + cc[4] + cc[5]);
  if (!(mass_scale > 0))
    return fail("invalid mass scale");
  const float wmm = ro / mass_scale;

  Outputs out;
  out.temperature_k = static_cast<double>(tz);
  out.exospheric_temp_k = static_cast<double>(tinf);
  out.density_g_cm3 = static_cast<double>(ro);
  out.mean_mol_mass_g = static_cast<double>(wmm);
  out.d_h_g_cm3 = static_cast<double>(d[0]);
  out.d_he_g_cm3 = static_cast<double>(d[1]);
  out.d_o_g_cm3 = static_cast<double>(d[2]);
  out.d_n2_g_cm3 = static_cast<double>(d[3]);
  out.d_o2_g_cm3 = static_cast<double>(d[4]);
  out.d_n_g_cm3 = static_cast<double>(d[5]);

  if (!detail::ValidOutputs(out))
    return fail("invalid model output");

  return Result<Outputs, Error>::Ok(out);
}

} // namespace dtm2020::detail

namespace dtm2020 {
std::expected<Sample, Error> Profile::evaluate(double altitude_km) const {
  if (!data_)
    return std::unexpected(MakeError(ErrorCode::kInvalidInput, "empty profile"));
  if (!(altitude_km > 120 && altitude_km <= std::numeric_limits<float>::max())) {
    return std::unexpected(
        MakeError(ErrorCode::kInvalidInput, "invalid profile altitude", {}, "Profile::evaluate"));
  }
  const auto altitude = static_cast<float>(altitude_km);
  // Apply the transition to a local copy so subsequent heights and concurrent
  // readers always start with the unattenuated nitrogen boundary density.
  auto column = data_->column;
  if (altitude <= 150 && data_->transition_n2)
    column.dbase[3] = data_->transition_n2(altitude);
  auto out = detail::EvaluateColumn(column, altitude, "Profile::evaluate");
  if (!out)
    return std::unexpected(std::move(out.error()));
  return Sample(out.value());
}
} // namespace dtm2020
