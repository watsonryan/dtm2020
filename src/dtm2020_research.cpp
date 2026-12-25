/**
 * @file dtm2020_research.cpp
 * @brief Research dtm5 series driven by rescaled F30 and an hourly ap60 history.
 * @author Watson
 */

#include "dtm2020/dtm2020_research.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

#include "coefficient_reader.hpp"
#include "profile.hpp"
#include "harmonics.hpp"

namespace dtm2020 {
/** @brief Hp60 interpolation, magnetic latitude and activity terms specific to dtm5. */
namespace {

/** @brief One-based coefficient or basis series for the research expansion. */
using F1 = detail::Series;
using detail::LegendreContext;
using detail::HarmonicContext;
using detail::kPiF;

/**
 * @brief Convert ap60 to Hp60 by linear interpolation in the open-ended activity table.
 * @param ap Hourly or averaged ap60 on the model scale from 0 to 657.
 * @return Hp60 from 0 to 12.33, retaining the tabulated values at exact knots.
 */
float BintOpenEnded(float ap) {
  // The two arrays pair ap60 knots with the rounded Hp60 values used by dtm5.
  static constexpr std::array<float, 38> aap = {
      0.0F, 2.0F, 3.0F, 4.0F, 5.0F, 6.0F, 7.0F, 9.0F, 12.0F, 15.0F, 18.0F, 22.0F, 27.0F,
      32.0F, 39.0F, 48.0F, 56.0F, 67.0F, 80.0F, 94.0F, 111.0F, 132.0F, 154.0F, 179.0F,
      207.0F, 236.0F, 265.0F, 294.0F, 324.0F, 355.0F, 388.0F, 421.0F, 456.0F, 494.0F,
      534.0F, 574.0F, 617.0F, 657.0F};
  static constexpr std::array<float, 38> kp = {
      0.0F, 0.33F, 0.66F, 1.0F, 1.33F, 1.66F, 2.0F, 2.33F, 2.66F, 3.0F, 3.33F, 3.66F,
      4.0F, 4.33F, 4.66F, 5.0F, 5.33F, 5.66F, 6.0F, 6.33F, 6.66F, 7.0F, 7.33F, 7.66F,
      8.0F, 8.33F, 8.66F, 9.0F, 9.33F, 9.66F, 10.0F, 10.33F, 10.66F, 11.0F, 11.33F,
      11.66F, 12.0F, 12.33F};

  if (ap <= aap.front()) {
    return kp.front();
  }
  if (ap >= aap.back()) {
    return kp.back();
  }
  const auto it = std::upper_bound(aap.begin(), aap.end(), ap);
  const std::size_t i = static_cast<std::size_t>(std::distance(aap.begin(), it));
  const std::size_t i1 = i - 1;
  if (aap[i1] == ap) {
    return kp[i1];
  }
  return kp[i1] + ((kp[i] - kp[i1]) / (aap[i] - aap[i1])) * (ap - aap[i1]);
}

/**
 * @brief Project a geographic location onto the fixed magnetic axis used by GEOGM.
 * @param xlat_deg Geographic latitude in degrees.
 * @param xlon_deg Geographic longitude in degrees east.
 * @return Geomagnetic latitude in degrees, with the sine clamped for polar roundoff.
 */
float GeomagneticLatitude(float xlat_deg, float xlon_deg) {
  const float rfac = kPiF / 180.0F;
  const float platr = 78.5F * rfac;
  const float plongr = 291.0F * rfac;
  const float spl = std::sin(platr);
  const float cpl = std::cos(platr);
  const float rlat = xlat_deg * rfac;

  // GEOGM offsets the pole meridian by 0.1 degree for this projection only.
  float xlong_local = xlon_deg;
  if (xlong_local == 291.0F) {
    xlong_local = 291.1F;
  }
  const float rlong = xlong_local * rfac;

  const float slm = spl * std::sin(rlat) + cpl * std::cos(rlat) * std::cos(plongr - rlong);
  // Only latitude is consumed. Longitude is singular at the magnetic poles.
  return std::asin(std::clamp(slm, -1.0F, 1.0F)) / rfac;
}

/**
 * @brief Evaluate one research series and update the local activity vector.
 *
 * dtm5 passes the same vector through all nine series in sequence. During high
 * activity each call damps the values left by the preceding call. Reordering
 * temperature or species calculations would change the result.
 * @param f Daily F30 rescaled to the F10.7 scale at index 1.
 * @param fbar Rescaled 81-day mean F30 at index 1.
 * @param[in,out] akp One-based Hp60 drivers shared within this evaluation.
 * @param day Fractional day of year.
 * @param a Coefficients for the requested quantity.
 * @param ff0 Solar modulation of periodic terms, zero for H and He and one otherwise.
 * @param l Geographic and research geomagnetic Legendre functions.
 * @param hctx Longitude and local solar time harmonics.
 * @return Fractional perturbation for temperature or slope, or log ratio for number density.
 */
float GldtmHp(const std::array<float, 3>& f,
              const std::array<float, 3>& fbar,
              std::array<float, 9>& akp,
              float day,
              const F1& a,
              float ff0,
              const LegendreContext& l,
              const HarmonicContext& hctx) {
  F1 da{};
  da[2] = l.p20;
  da[3] = l.p40;
  da[74] = l.p10;
  da[77] = l.p30;
  da[78] = l.p50;
  da[79] = l.p60;

  da[4] = f[1] - fbar[1];
  da[6] = fbar[1] - 150.0F;
  da[5] = da[4] * da[4];
  da[69] = da[6] * da[6];
  da[82] = da[4] * l.p10;
  da[83] = da[4] * l.p20;
  da[84] = da[4] * l.p30;
  da[85] = da[6] * l.p20;
  da[86] = da[6] * l.p30;
  da[87] = da[6] * l.p40;

  if (akp[1] >= 9.0F && akp[3] > 7.5F) akp[1] = 9.0F + (akp[1] - 9.0F) / 5.0F;
  if (akp[4] >= 9.0F && akp[3] > 7.5F) akp[4] = 9.0F + (akp[4] - 9.0F) / 5.0F;
  if (akp[5] >= 9.0F && akp[3] > 7.5F) akp[5] = 9.0F + (akp[5] - 9.0F) / 5.0F;
  if (akp[6] >= 9.0F && akp[3] > 7.5F) akp[6] = 9.0F + (akp[6] - 9.0F) / 5.0F;
  if (akp[7] >= 9.0F && akp[3] > 7.5F) akp[7] = 9.0F + (akp[7] - 9.0F) / 5.0F;
  if (akp[8] >= 9.0F && akp[3] > 7.5F) akp[8] = 9.0F + (akp[8] - 9.0F) / 5.0F;

  const float dkp = akp[1];
  const float dkpm = akp[3];

  da[7] = dkp;
  da[8] = l.p20mg * dkp;
  da[60] = dkp * dkp;
  da[61] = l.p20mg * da[60];
  da[62] = l.p30mg * dkp;
  da[63] = l.p10mg * dkp;
  da[67] = l.p60mg * dkp;
  da[68] = l.p40mg * dkp;

  da[64] = dkpm;
  da[65] = l.p20mg * dkpm;
  da[66] = dkpm * dkpm;
  da[73] = l.p20mg * da[66];

  // The larger flux selects the weights on fourth powers of the current
  // activity estimate and the four delayed activity averages.
  const float flux = std::max(f[1], fbar[1]);

  if (flux >= 200) {
    da[75] = 0.333F * da[60] * da[60];
    da[76] = 0.1F * akp[7] * akp[7] * akp[7] * akp[7];
    da[79] = 0.1F * akp[8] * akp[8] * akp[8] * akp[8];
    da[71] = 0.1F * akp[5] * akp[5] * akp[5] * akp[5];
    da[72] = 0.1F * akp[6] * akp[6] * akp[6] * akp[6];
  } else if (flux >= 190) {
    da[75] = 0.55F * da[60] * da[60];
    da[76] = 0.15F * akp[7] * akp[7] * akp[7] * akp[7];
    da[79] = 0.15F * akp[8] * akp[8] * akp[8] * akp[8];
    da[71] = 0.15F * akp[5] * akp[5] * akp[5] * akp[5];
    da[72] = 0.15F * akp[6] * akp[6] * akp[6] * akp[6];
  } else if (flux >= 180) {
    da[75] = 0.733F * da[60] * da[60];
    da[76] = 0.2F * akp[7] * akp[7] * akp[7] * akp[7];
    da[79] = 0.2F * akp[8] * akp[8] * akp[8] * akp[8];
    da[71] = 0.2F * akp[5] * akp[5] * akp[5] * akp[5];
    da[72] = 0.2F * akp[6] * akp[6] * akp[6] * akp[6];
  } else if (flux >= 160) {
    da[75] = da[60] * da[60];
    da[76] = 0.4F * akp[7] * akp[7] * akp[7] * akp[7];
    da[79] = 0.4F * akp[8] * akp[8] * akp[8] * akp[8];
    da[71] = 0.4F * akp[5] * akp[5] * akp[5] * akp[5];
    da[72] = 0.4F * akp[6] * akp[6] * akp[6] * akp[6];
  } else if (flux >= 140) {
    da[75] = da[60] * da[60];
    da[76] = 0.8F * akp[7] * akp[7] * akp[7] * akp[7];
    da[79] = 0.8F * akp[8] * akp[8] * akp[8] * akp[8];
    da[71] = 0.8F * akp[5] * akp[5] * akp[5] * akp[5];
    da[72] = 0.8F * akp[6] * akp[6] * akp[6] * akp[6];
  } else {
    da[75] = da[60] * da[60];
    da[71] = akp[5] * akp[5] * akp[5] * akp[5];
    da[72] = akp[6] * akp[6] * akp[6] * akp[6];
    da[76] = akp[7] * akp[7] * akp[7] * akp[7];
    da[79] = akp[8] * akp[8] * akp[8] * akp[8];
  }
  da[70] = akp[2];

  float f0 = a[4] * da[4] + a[5] * da[5] + a[6] * da[6] + a[69] * da[69] + a[82] * da[82] +
             a[83] * da[83] + a[84] * da[84] + a[85] * da[85] + a[86] * da[86] + a[87] * da[87];
  const float f1f = 1.0F + f0 * ff0;

  f0 = f0 + a[2] * da[2] + a[3] * da[3] + a[74] * da[74] + a[77] * da[77] + a[7] * da[7] +
       a[8] * da[8] + a[60] * da[60] + a[61] * da[61] + a[68] * da[68] + a[64] * da[64] +
       a[65] * da[65] + a[66] * da[66] + a[72] * da[72] + a[73] * da[73] + a[75] * da[75] +
       a[76] * da[76] + a[78] * da[78] + a[79] * da[79] + a[70] * da[70] + a[71] * da[71] +
       a[62] * da[62] + a[63] * da[63] + a[67] * da[67];

  const auto periodic = detail::SeasonalAndLocalTime(day, da[6], a, l, hctx);
  float fp = periodic.sum;
  const float coste = periodic.annual;
  const float cos2te = periodic.semiannual;

  da[40] = l.p10mg * cos2te * dkpm;
  da[41] = l.p10mg * coste * dkpm;
  da[42] = l.p10mg * cos2te * dkp;
  da[43] = l.p11mg * hctx.ch * dkp;
  da[44] = l.p31mg * hctx.ch * dkp;
  da[45] = l.p22mg * hctx.c2h * dkp;
  da[46] = l.p11mg * hctx.sh * dkp;
  da[47] = l.p31mg * hctx.sh * dkp;
  da[48] = l.p22mg * hctx.s2h * dkp;

  fp = fp + a[40] * da[40] + a[41] * da[41] + a[42] * da[42] + a[43] * da[43] + a[44] * da[44] +
       a[45] * da[45] + a[46] * da[46] + a[47] * da[47] + a[48] * da[48];

  fp = detail::AddLongitude(fp, a, l, hctx);
  return f0 + fp * f1f;
}

}  // namespace

Result<Dtm2020Research, Error> Dtm2020Research::LoadFromFile(const std::filesystem::path& coeff_file) {
  auto table = detail::ReadCoefficients<Coefficients>(
      coeff_file, "DTM2020_F107_Kp", "Dtm2020Research::LoadFromFile");
  if (!table) return Result<Dtm2020Research, Error>::Err(std::move(table.error()));
  return Result<Dtm2020Research, Error>::Ok(Dtm2020Research(table.value()));
}

Result<Outputs, Error> Dtm2020Research::Evaluate(const ResearchInputs& in) const {
  return EvaluateImpl(in, nullptr);
}

Result<Outputs, Error> Dtm2020Research::EvaluateImpl(const ResearchInputs& in, detail::ProfileData* profile) const {
  if (!std::isfinite(in.altitude_km) || !std::isfinite(in.latitude_deg) || !std::isfinite(in.longitude_deg) ||
      !std::isfinite(in.local_time_h) || !std::isfinite(in.day_of_year) || !std::isfinite(in.f30) ||
      !std::isfinite(in.f30m)) {
    return Result<Outputs, Error>::Err(
        MakeError(ErrorCode::kInvalidInput, "all scalar inputs must be finite", {}, "Dtm2020Research::Evaluate"));
  }
  for (double ap : in.ap60) {
    if (!std::isfinite(ap) || ap < 0 || ap > 657) {
      return Result<Outputs, Error>::Err(
          MakeError(ErrorCode::kInvalidInput, "ap60 inputs must be in [0, 657]", {}, "Dtm2020Research::Evaluate"));
    }
  }
  if (in.altitude_km <= 120.0) {
    return Result<Outputs, Error>::Err(
        MakeError(ErrorCode::kInvalidInput, "altitude_km must be > 120", {}, "Dtm2020Research::Evaluate"));
  }
  if (in.latitude_deg < -90.0 || in.latitude_deg > 90.0) {
    return Result<Outputs, Error>::Err(
        MakeError(ErrorCode::kInvalidInput, "latitude_deg must be in [-90, 90]", {}, "Dtm2020Research::Evaluate"));
  }
  if (in.day_of_year < 1.0 || in.day_of_year > 366.0) {
    return Result<Outputs, Error>::Err(
        MakeError(ErrorCode::kInvalidInput, "day_of_year must be in [1, 366]", {}, "Dtm2020Research::Evaluate"));
  }

  constexpr double max_float = std::numeric_limits<float>::max();
  // dtm5 selects a flux bin with INT(MAX(f, fbar)). Reject values outside
  // that domain and compare float thresholds directly in GldtmHp.
  constexpr double max_flux = std::numeric_limits<int>::max();
  if (in.altitude_km > max_float || in.f30 <= 0 || in.f30 > max_flux ||
      in.f30m <= 0 || in.f30m > max_flux ||
      static_cast<float>(in.f30) == 0 || static_cast<float>(in.f30m) == 0) {
    return Result<Outputs, Error>::Err(
        MakeError(ErrorCode::kInvalidInput, "invalid flux or altitude", {}, "Dtm2020Research::Evaluate"));
  }
  const float alti = static_cast<float>(in.altitude_km);
  const float day = static_cast<float>(in.day_of_year);
  const float alat = detail::ToRadians(static_cast<float>(in.latitude_deg));
  const float xlon = detail::ToRadians(static_cast<float>(detail::NormalizeLongitudeDeg(in.longitude_deg)));
  // Match dtm5 rounding before truncation to integer latitude bins.
  const float dlat_deg = alat * (180.0F / kPiF);
  const float dlon_deg = xlon * (180.0F / kPiF);
  const float hl = detail::LocalTimeHoursToRadians(static_cast<float>(detail::NormalizeLocalTimeHours(in.local_time_h)));

  std::array<float, 3> f = {0.0F, static_cast<float>(in.f30), 0.0F};
  std::array<float, 3> fbar = {0.0F, static_cast<float>(in.f30m), 0.0F};

  std::array<float, 9> akp = {0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};
  std::array<float, 10> ap60f{};
  for (std::size_t i = 0; i < ap60f.size(); ++i) {
    ap60f[i] = static_cast<float>(in.ap60[i]);
  }
  std::array<float, 10> kp60{};
  for (std::size_t i = 0; i < kp60.size(); ++i) {
    kp60[i] = BintOpenEnded(ap60f[i]);
  }

  // Blend three-hour windows on the ap60 scale before converting to Hp60.
  // The delays shift from 2–4 hours at low latitudes to 0–2 hours at the poles.
  const int latabs = static_cast<int>(std::abs(dlat_deg));
  if (latabs >= 70 && latabs <= 90) {
    const float xl75 = (90.0F - static_cast<float>(latabs)) / 20.0F;
    akp[1] = BintOpenEnded((1.0F - xl75) *
                               ((ap60f[2] + ap60f[1] + ap60f[3]) / 3.0F) +
                           xl75 * ((ap60f[2] + ap60f[3] + ap60f[4]) / 3.0F));
  } else if (latabs >= 30 && latabs <= 69) {
    const float xl45 = (69.0F - static_cast<float>(latabs)) / 40.0F;
    akp[1] = BintOpenEnded((1.0F - xl45) *
                               ((ap60f[2] + ap60f[3] + ap60f[4]) / 3.0F) +
                           xl45 * ((ap60f[4] + ap60f[3] + ap60f[0]) / 3.0F));
  } else {
    akp[1] = BintOpenEnded((ap60f[3] + ap60f[4] + ap60f[0]) / 3.0F);
  }

  // The hourly difference uses converted values. Index 3 is the converted
  // 24-hour mean and indices 5 through 8 hold the delayed three-hour means.
  akp[2] = kp60[1] - kp60[2];
  akp[3] = kp60[5];
  akp[4] = 0.0F;
  akp[5] = kp60[6];
  akp[6] = kp60[7];
  akp[7] = kp60[8];
  akp[8] = kp60[9];

  const F1& tt = coeffs_.tt;
  const F1& h = coeffs_.h;
  const F1& he = coeffs_.he;
  const F1& o = coeffs_.o;
  const F1& az2 = coeffs_.az2;
  const F1& o2 = coeffs_.o2;
  const F1& az = coeffs_.az;
  const F1& t0 = coeffs_.t0;
  const F1& tp = coeffs_.tp;

  auto l = detail::GeographicBasis(alat);
  const float gmlat_deg = GeomagneticLatitude(dlat_deg, dlon_deg);

  const float gmlat = gmlat_deg * (kPiF / 180.0F);
  const float cm = std::sin(gmlat);
  const float cm2 = cm * cm;
  const float cm4 = cm2 * cm2;
  const float sm = std::cos(gmlat);
  const float sm2 = sm * sm;

  l.p10mg = cm;
  l.p20mg = 1.5F * cm2 - 0.5F;
  l.p30mg = cm * (2.5F * cm2 - 1.5F);
  l.p40mg = 4.375F * cm4 - 3.75F * cm2 + 0.375F;
  l.p50mg = cm * (7.875F * cm4 - 8.75F * cm2 + 1.875F);
  l.p60mg = (5.5F * cm * l.p50mg - 2.5F * l.p40mg) / 3.0F;
  l.p11mg = sm;
  l.p22mg = sm2 * 3.0F;
  l.p31mg = sm * (7.5F * cm2 - 1.5F);

  const auto hc = detail::AngularHarmonics(hl, xlon);

  float gdelt = GldtmHp(f, fbar, akp, day, tt, 1.0F, l, hc);
  const float tinf = tt[1] * (1.0F + gdelt);

  float gdelt0 = GldtmHp(f, fbar, akp, day, t0, 1.0F, l, hc);
  const float t120 = t0[1] * (1.0F + gdelt0);

  float gdeltp = GldtmHp(f, fbar, akp, day, tp, 1.0F, l, hc);
  const float tp120 = tp[1] * (1.0F + gdeltp);

  std::array<float, 6> dbase = {0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};

  dbase[0] = h[1] * std::exp(GldtmHp(f, fbar, akp, day, h, 0.0F, l, hc));

  dbase[1] = he[1] * std::exp(GldtmHp(f, fbar, akp, day, he, 0.0F, l, hc));

  dbase[2] = o[1] * std::exp(GldtmHp(f, fbar, akp, day, o, 1.0F, l, hc));

  dbase[3] = az2[1] * std::exp(GldtmHp(f, fbar, akp, day, az2, 1.0F, l, hc));

  dbase[4] = o2[1] * std::exp(GldtmHp(f, fbar, akp, day, o2, 1.0F, l, hc));

  dbase[5] = az[1] * std::exp(GldtmHp(f, fbar, akp, day, az, 1.0F, l, hc));

  const detail::Column column{tinf, t120, tp120, dbase};
  if (profile) profile->column = column;
  return detail::EvaluateColumn(column, alti, "Dtm2020Research::Evaluate");
}

}  // namespace dtm2020
