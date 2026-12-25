/**
 * @file dtm2020_operational.cpp
 * @brief Operational dtm3 series driven by F10.7 and Kp, with optional MCM attenuation.
 * @author Watson
 */

#include "dtm2020/dtm2020_operational.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

#include "coefficient_reader.hpp"
#include "profile.hpp"
#include "harmonics.hpp"

#include "dtm2020/sigma_uncertainty.hpp"

namespace dtm2020 {
/** @brief F10.7 and Kp terms specific to the operational coefficient set. */
namespace {

/** @brief One-based coefficient or basis series for the operational expansion. */
using F1 = detail::Series;
using detail::LegendreContext;
using detail::HarmonicContext;

/**
 * @brief Evaluate the operational expansion for a temperature, gradient or species.
 * @param f Daily F10.7 at a delay of 24 hours in solar flux units, stored at index 1.
 * @param fbar Mean F10.7 over 81 days in solar flux units, stored at index 1.
 * @param akp Kp delayed by three hours at index 1 and the 24-hour mean at index 3.
 * @param day Fractional day of year.
 * @param a Coefficients for the requested quantity.
 * @param ff0 Solar modulation of periodic terms, zero for H and He and one otherwise.
 * @param l Geographic and operational geomagnetic Legendre functions.
 * @param h Longitude and local solar time harmonics.
 * @return Fractional perturbation for temperature or slope, or log ratio for number density.
 */
float Gldtm(const std::array<float, 3>& f,
            const std::array<float, 3>& fbar,
            const std::array<float, 5>& akp,
            float day,
            const F1& a,
            float ff0,
            const LegendreContext& l,
            const HarmonicContext& h) {
  F1 da{};
  da[2] = l.p20;
  da[3] = l.p40;
  da[74] = l.p10;
  da[77] = l.p30;
  da[78] = l.p50;
  da[79] = l.p60;

  const float fmfb1 = f[1] - fbar[1];
  const float fbm1501 = fbar[1] - 150.0F;
  da[4] = fmfb1;
  da[6] = fbm1501;
  da[5] = da[4] * da[4];
  da[69] = da[6] * da[6];
  da[82] = da[4] * l.p10;
  da[83] = da[4] * l.p20;
  da[84] = da[4] * l.p30;
  da[85] = da[6] * l.p20;
  da[86] = da[6] * l.p30;
  da[87] = da[6] * l.p40;

  // dtm3 reserves entries 62, 63 and 67 for corrections to the two Kp
  // drivers. The operational input path supplies zero auxiliary terms.
  const int ikp = 62;
  const int ikpm = 67;
  const float c2fi = 1.0F - l.p10mg * l.p10mg;
  const float dkp = akp[1] + (a[ikp] + c2fi * a[ikp + 1]) * akp[2];
  const float dkpm = akp[3] + a[ikpm] * akp[4];
  da[7] = dkp;
  da[8] = l.p20mg * dkp;
  da[68] = l.p40mg * dkp;
  da[60] = dkp * dkp;
  da[61] = l.p20mg * da[60];
  da[75] = da[60] * da[60];
  da[64] = dkpm;
  da[65] = l.p20mg * dkpm;
  da[72] = l.p40mg * dkpm;
  da[66] = dkpm * dkpm;
  da[73] = l.p20mg * da[66];
  da[76] = da[66] * da[66];

  float f0 = a[4] * da[4] + a[5] * da[5] + a[6] * da[6] + a[69] * da[69] + a[82] * da[82] +
             a[83] * da[83] + a[84] * da[84] + a[85] * da[85] + a[86] * da[86] + a[87] * da[87];
  // Capture the solar contribution before adding the latitude and Kp terms.
  const float f1f = 1.0F + f0 * ff0;
  f0 = f0 + a[2] * da[2] + a[3] * da[3] + a[74] * da[74] + a[77] * da[77] + a[7] * da[7] +
       a[8] * da[8] + a[60] * da[60] + a[61] * da[61] + a[68] * da[68] + a[64] * da[64] +
       a[65] * da[65] + a[66] * da[66] + a[72] * da[72] + a[73] * da[73] + a[75] * da[75] +
       a[76] * da[76] + a[78] * da[78] + a[79] * da[79];

  const auto periodic = detail::SeasonalAndLocalTime(day, da[6], a, l, h);
  float fp = periodic.sum;
  const float coste = periodic.annual;

  da[40] = l.p10 * coste * dkp;
  da[41] = l.p30 * coste * dkp;
  da[42] = l.p50 * coste * dkp;
  da[43] = l.p11 * h.ch * dkp;
  da[44] = l.p31 * h.ch * dkp;
  da[45] = l.p51 * h.ch * dkp;
  da[46] = l.p11 * h.sh * dkp;
  da[47] = l.p31 * h.sh * dkp;
  da[48] = l.p51 * h.sh * dkp;

  fp = fp + a[40] * da[40] + a[41] * da[41] + a[42] * da[42] + a[43] * da[43] + a[44] * da[44] +
       a[45] * da[45] + a[46] * da[46] + a[47] * da[47] + a[48] * da[48];

  fp = detail::AddLongitude(fp, a, l, h);
  return f0 + fp * f1f;
}

/**
 * @brief Attenuate selected molecular nitrogen harmonics across the MCM transition.
 *
 * A cubic weight rises from zero at 120 km to one at 150 km. Only the selected
 * coefficients change, leaving the other terms and the stored table intact.
 * @param alti Target altitude in km within the transition band.
 * @param f Daily F10.7 in solar flux units at index 1.
 * @param fbar Mean F10.7 in solar flux units at index 1.
 * @param akp Delayed and daily mean Kp at indices 1 and 3.
 * @param day Fractional day of year.
 * @param az2 Original molecular nitrogen coefficients.
 * @param l Geographic and geomagnetic Legendre functions.
 * @param hc Longitude and local solar time harmonics.
 * @return Adjusted molecular nitrogen number density at the 120 km boundary in cm⁻³.
 */
float TransitionN2(float alti, const std::array<float, 3>& f, const std::array<float, 3>& fbar,
                   const std::array<float, 5>& akp, float day, const F1& az2,
                   const LegendreContext& l, const HarmonicContext& hc) {
  F1 scaled = az2;
  const float dz = alti - 120.0F;
  const float atten = dz * dz * dz / 27000.0F;
  for (int idx : {21, 22, 23, 26, 27, 28, 31, 33, 35, 36, 90, 91})
    scaled[idx] = atten * az2[idx];
  return az2[1] * std::exp(Gldtm(f, fbar, akp, day, scaled, 1.0F, l, hc));
}

}  // namespace

Result<Dtm2020Operational, Error> Dtm2020Operational::LoadFromFile(
    const std::filesystem::path& coeff_file) {
  return LoadFromFile(coeff_file, Options{});
}

Result<Dtm2020Operational, Error> Dtm2020Operational::LoadFromFile(
    const std::filesystem::path& coeff_file,
    Options options) {
  auto table = detail::ReadCoefficients<Coefficients>(
      coeff_file, "DTM2020_F30_ap60", "Dtm2020Operational::LoadFromFile");
  if (!table) return Result<Dtm2020Operational, Error>::Err(std::move(table.error()));
  return Result<Dtm2020Operational, Error>::Ok(Dtm2020Operational(table.value(), options));
}

Result<Outputs, Error> Dtm2020Operational::Evaluate(const OperationalInputs& in) const {
  return EvaluateImpl(in, nullptr);
}

std::optional<Error> Dtm2020Operational::ValidateInputs(const OperationalInputs& in) {
  if (!std::isfinite(in.altitude_km) || !std::isfinite(in.latitude_deg) ||
      !std::isfinite(in.longitude_deg) || !std::isfinite(in.local_time_h) ||
      !std::isfinite(in.day_of_year) || !std::isfinite(in.f107) || !std::isfinite(in.f107m) ||
      !std::isfinite(in.kp_delayed_3h) || !std::isfinite(in.kp_mean_24h)) {
    return MakeError(ErrorCode::kInvalidInput, "all inputs must be finite", {}, "Dtm2020Operational::Evaluate");
  }
  if (in.altitude_km <= 120.0) {
    return MakeError(ErrorCode::kInvalidInput, "altitude_km must be > 120", {}, "Dtm2020Operational::Evaluate");
  }
  if (in.latitude_deg < -90.0 || in.latitude_deg > 90.0) {
    return MakeError(
        ErrorCode::kInvalidInput, "latitude_deg must be in [-90, 90]", {}, "Dtm2020Operational::Evaluate");
  }
  if (in.day_of_year < 1.0 || in.day_of_year > 366.0) {
    return MakeError(ErrorCode::kInvalidInput, "day_of_year must be in [1, 366]", {}, "Dtm2020Operational::Evaluate");
  }

  if (in.kp_delayed_3h < 0 || in.kp_delayed_3h > 9 || in.kp_mean_24h < 0 || in.kp_mean_24h > 9) {
    return MakeError(ErrorCode::kInvalidInput, "Kp must be in [0, 9]", {}, "Dtm2020Operational::Evaluate");
  }
  // Check range before narrowing and reject positive fluxes that round to zero.
  constexpr double max_float = std::numeric_limits<float>::max();
  if (in.altitude_km > max_float || in.f107 <= 0 || in.f107 > max_float ||
      in.f107m <= 0 || in.f107m > max_float ||
      static_cast<float>(in.f107) == 0 || static_cast<float>(in.f107m) == 0) {
    return MakeError(ErrorCode::kInvalidInput, "invalid flux or altitude", {}, "Dtm2020Operational::Evaluate");
  }
  return std::nullopt;
}

Result<Outputs, Error> Dtm2020Operational::EvaluateImpl(const OperationalInputs& in, detail::ProfileData* profile) const {
  if (auto error = ValidateInputs(in)) return Result<Outputs, Error>::Err(std::move(*error));
  const float alti = static_cast<float>(in.altitude_km);
  const float day = static_cast<float>(in.day_of_year);
  const float latitude_rad = detail::ToRadians(static_cast<float>(in.latitude_deg));
  const float longitude_rad = detail::ToRadians(static_cast<float>(detail::NormalizeLongitudeDeg(in.longitude_deg)));
  const float hl = detail::LocalTimeHoursToRadians(static_cast<float>(detail::NormalizeLocalTimeHours(in.local_time_h)));

  std::array<float, 3> f = {0.0F, static_cast<float>(in.f107), 0.0F};
  std::array<float, 3> fbar = {0.0F, static_cast<float>(in.f107m), 0.0F};
  std::array<float, 5> akp = {0.0F, static_cast<float>(in.kp_delayed_3h), 0.0F,
                              static_cast<float>(in.kp_mean_24h), 0.0F};

  // dtm3 uses rounded direction cosines and east longitude in radians for
  // its magnetic pole. Preserve these values when building the magnetic basis.
  constexpr float cpmg = 0.19081F;
  constexpr float spmg = 0.98163F;
  constexpr float xlmg = -1.2392F;
  const F1& tt = coeffs_.tt;
  const F1& h = coeffs_.h;
  const F1& he = coeffs_.he;
  const F1& o = coeffs_.o;
  const F1& az2 = coeffs_.az2;
  const F1& o2 = coeffs_.o2;
  const F1& az = coeffs_.az;
  const F1& t0 = coeffs_.t0;
  const F1& tp = coeffs_.tp;

  auto l = detail::GeographicBasis(latitude_rad);
  const float s = l.p11;
  const float c = l.p10;
  const float clmlmg = std::cos(longitude_rad - xlmg);
  const float sp = s * cpmg * clmlmg + c * spmg;
  const float cmg = sp;
  const float cmg2 = cmg * cmg;
  const float cmg4 = cmg2 * cmg2;
  l.p10mg = cmg;
  l.p20mg = 1.5F * cmg2 - 0.5F;
  l.p40mg = 4.375F * cmg4 - 3.75F * cmg2 + 0.375F;

  const auto hc = detail::AngularHarmonics(hl, longitude_rad);

  float gdelt = Gldtm(f, fbar, akp, day, tt, 1.0F, l, hc);
  const float tinf = tt[1] * (1.0F + gdelt);

  float gdelt0 = Gldtm(f, fbar, akp, day, t0, 1.0F, l, hc);
  const float t120 = t0[1] * (1.0F + gdelt0);

  float gdeltp = Gldtm(f, fbar, akp, day, tp, 1.0F, l, hc);
  const float tp120 = tp[1] * (1.0F + gdeltp);

  std::array<float, 6> dbase = {0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};

  const float gdelh = Gldtm(f, fbar, akp, day, h, 0.0F, l, hc);
  dbase[0] = h[1] * std::exp(gdelh);

  const float gdelhe = Gldtm(f, fbar, akp, day, he, 0.0F, l, hc);
  dbase[1] = he[1] * std::exp(gdelhe);

  const float gdelo = Gldtm(f, fbar, akp, day, o, 1.0F, l, hc);
  dbase[2] = o[1] * std::exp(gdelo);

  // Even a profile prepared below 150 km needs the full N2 series for later
  // samples above the transition. A single low-altitude sample can skip it.
  if (profile || !options_.emulate_mcm_transition || alti > 150.0F) {
    dbase[3] = az2[1] * std::exp(Gldtm(f, fbar, akp, day, az2, 1.0F, l, hc));
  }

  const float gdelo2 = Gldtm(f, fbar, akp, day, o2, 1.0F, l, hc);
  dbase[4] = o2[1] * std::exp(gdelo2);

  const float gdelaz = Gldtm(f, fbar, akp, day, az, 1.0F, l, hc);
  dbase[5] = az[1] * std::exp(gdelaz);

  detail::Column column{tinf, t120, tp120, dbase};
  if (profile) {
    profile->column = column;
    if (options_.emulate_mcm_transition) {
      // Value captures keep the correction usable after the model is destroyed.
      profile->transition_n2 = [f, fbar, akp, day, az2, l, hc](float altitude) {
        return TransitionN2(altitude, f, fbar, akp, day, az2, l, hc);
      };
    }
  }
  if (options_.emulate_mcm_transition && alti <= 150.0F) {
    column.dbase[3] = TransitionN2(alti, f, fbar, akp, day, az2, l, hc);
  }
  return detail::EvaluateColumn(column, alti, "Dtm2020Operational::Evaluate");
}

float Dtm2020Operational::DensityUncertaintyPercent(const OperationalInputs& in) const {
  return SigmaFunctionPercent(static_cast<float>(in.latitude_deg),
                              static_cast<float>(detail::NormalizeLocalTimeHours(in.local_time_h)),
                              static_cast<float>(in.day_of_year),
                              static_cast<float>(in.altitude_km),
                              static_cast<float>(in.f107m),
                              static_cast<float>(in.kp_delayed_3h));
}

}  // namespace dtm2020
