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
#include "harmonics.hpp"
#include "profile.hpp"

namespace dtm2020 {
/** @brief Hp60 interpolation, magnetic latitude and activity terms specific to dtm5. */
namespace {

/** @brief One-based coefficient or basis series for the research expansion. */
using F1 = detail::Series;
using detail::HarmonicContext;
using detail::kPi;
using detail::LegendreContext;

/**
 * @brief Convert ap60 to Hp60 by linear interpolation in the open-ended activity table.
 * @param ap Hourly or averaged ap60 on the model scale from 0 to 657.
 * @return Hp60 from 0 to 12.33, retaining the tabulated values at exact knots.
 */
double BintOpenEnded(double ap) {
  // The two arrays pair ap60 knots with the rounded Hp60 values used by dtm5.
  static constexpr std::array<double, 38> aap = {
      0.0,   2.0,   3.0,   4.0,   5.0,   6.0,   7.0,   9.0,   12.0,  15.0,  18.0,  22.0,  27.0,
      32.0,  39.0,  48.0,  56.0,  67.0,  80.0,  94.0,  111.0, 132.0, 154.0, 179.0, 207.0, 236.0,
      265.0, 294.0, 324.0, 355.0, 388.0, 421.0, 456.0, 494.0, 534.0, 574.0, 617.0, 657.0};
  static constexpr std::array<double, 38> kp = {
      0.0,  0.33, 0.66, 1.0,  1.33, 1.66,  2.0,   2.33, 2.66,  3.0,   3.33, 3.66, 4.0,
      4.33, 4.66, 5.0,  5.33, 5.66, 6.0,   6.33,  6.66, 7.0,   7.33,  7.66, 8.0,  8.33,
      8.66, 9.0,  9.33, 9.66, 10.0, 10.33, 10.66, 11.0, 11.33, 11.66, 12.0, 12.33};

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
double GeomagneticLatitude(double xlat_deg, double xlon_deg) {
  const double rfac = kPi / 180.0;
  const double platr = 78.5 * rfac;
  const double plongr = 291.0 * rfac;
  const double spl = std::sin(platr);
  const double cpl = std::cos(platr);
  const double rlat = xlat_deg * rfac;

  // GEOGM offsets the pole meridian by 0.1 degree for this projection only.
  double xlong_local = xlon_deg;
  if (xlong_local == 291.0) {
    xlong_local = 291.1;
  }
  const double rlong = xlong_local * rfac;

  const double slm = spl * std::sin(rlat) + cpl * std::cos(rlat) * std::cos(plongr - rlong);
  // Only latitude is consumed. Longitude is singular at the magnetic poles.
  return std::asin(std::clamp(slm, -1.0, 1.0)) / rfac;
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
double GldtmHp(const std::array<double, 3>& f, const std::array<double, 3>& fbar,
               std::array<double, 9>& akp, double day, const F1& a, double ff0,
               const LegendreContext& l, const HarmonicContext& hctx) {
  F1 da{};
  da[2] = l.p20;
  da[3] = l.p40;
  da[74] = l.p10;
  da[77] = l.p30;
  da[78] = l.p50;
  da[79] = l.p60;

  da[4] = f[1] - fbar[1];
  da[6] = fbar[1] - 150.0;
  da[5] = da[4] * da[4];
  da[69] = da[6] * da[6];
  da[82] = da[4] * l.p10;
  da[83] = da[4] * l.p20;
  da[84] = da[4] * l.p30;
  da[85] = da[6] * l.p20;
  da[86] = da[6] * l.p30;
  da[87] = da[6] * l.p40;

  if (akp[1] >= 9.0 && akp[3] > 7.5)
    akp[1] = 9.0 + (akp[1] - 9.0) / 5.0;
  if (akp[4] >= 9.0 && akp[3] > 7.5)
    akp[4] = 9.0 + (akp[4] - 9.0) / 5.0;
  if (akp[5] >= 9.0 && akp[3] > 7.5)
    akp[5] = 9.0 + (akp[5] - 9.0) / 5.0;
  if (akp[6] >= 9.0 && akp[3] > 7.5)
    akp[6] = 9.0 + (akp[6] - 9.0) / 5.0;
  if (akp[7] >= 9.0 && akp[3] > 7.5)
    akp[7] = 9.0 + (akp[7] - 9.0) / 5.0;
  if (akp[8] >= 9.0 && akp[3] > 7.5)
    akp[8] = 9.0 + (akp[8] - 9.0) / 5.0;

  const double dkp = akp[1];
  const double dkpm = akp[3];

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
  const double flux = std::max(f[1], fbar[1]);

  if (flux >= 200) {
    da[75] = 0.333 * da[60] * da[60];
    da[76] = 0.1 * akp[7] * akp[7] * akp[7] * akp[7];
    da[79] = 0.1 * akp[8] * akp[8] * akp[8] * akp[8];
    da[71] = 0.1 * akp[5] * akp[5] * akp[5] * akp[5];
    da[72] = 0.1 * akp[6] * akp[6] * akp[6] * akp[6];
  } else if (flux >= 190) {
    da[75] = 0.55 * da[60] * da[60];
    da[76] = 0.15 * akp[7] * akp[7] * akp[7] * akp[7];
    da[79] = 0.15 * akp[8] * akp[8] * akp[8] * akp[8];
    da[71] = 0.15 * akp[5] * akp[5] * akp[5] * akp[5];
    da[72] = 0.15 * akp[6] * akp[6] * akp[6] * akp[6];
  } else if (flux >= 180) {
    da[75] = 0.733 * da[60] * da[60];
    da[76] = 0.2 * akp[7] * akp[7] * akp[7] * akp[7];
    da[79] = 0.2 * akp[8] * akp[8] * akp[8] * akp[8];
    da[71] = 0.2 * akp[5] * akp[5] * akp[5] * akp[5];
    da[72] = 0.2 * akp[6] * akp[6] * akp[6] * akp[6];
  } else if (flux >= 160) {
    da[75] = da[60] * da[60];
    da[76] = 0.4 * akp[7] * akp[7] * akp[7] * akp[7];
    da[79] = 0.4 * akp[8] * akp[8] * akp[8] * akp[8];
    da[71] = 0.4 * akp[5] * akp[5] * akp[5] * akp[5];
    da[72] = 0.4 * akp[6] * akp[6] * akp[6] * akp[6];
  } else if (flux >= 140) {
    da[75] = da[60] * da[60];
    da[76] = 0.8 * akp[7] * akp[7] * akp[7] * akp[7];
    da[79] = 0.8 * akp[8] * akp[8] * akp[8] * akp[8];
    da[71] = 0.8 * akp[5] * akp[5] * akp[5] * akp[5];
    da[72] = 0.8 * akp[6] * akp[6] * akp[6] * akp[6];
  } else {
    da[75] = da[60] * da[60];
    da[71] = akp[5] * akp[5] * akp[5] * akp[5];
    da[72] = akp[6] * akp[6] * akp[6] * akp[6];
    da[76] = akp[7] * akp[7] * akp[7] * akp[7];
    da[79] = akp[8] * akp[8] * akp[8] * akp[8];
  }
  da[70] = akp[2];

  double f0 = a[4] * da[4] + a[5] * da[5] + a[6] * da[6] + a[69] * da[69] + a[82] * da[82] +
              a[83] * da[83] + a[84] * da[84] + a[85] * da[85] + a[86] * da[86] + a[87] * da[87];
  const double f1f = 1.0 + f0 * ff0;

  f0 = f0 + a[2] * da[2] + a[3] * da[3] + a[74] * da[74] + a[77] * da[77] + a[7] * da[7] +
       a[8] * da[8] + a[60] * da[60] + a[61] * da[61] + a[68] * da[68] + a[64] * da[64] +
       a[65] * da[65] + a[66] * da[66] + a[72] * da[72] + a[73] * da[73] + a[75] * da[75] +
       a[76] * da[76] + a[78] * da[78] + a[79] * da[79] + a[70] * da[70] + a[71] * da[71] +
       a[62] * da[62] + a[63] * da[63] + a[67] * da[67];

  const auto periodic = detail::SeasonalAndLocalTime(day, da[6], a, l, hctx);
  double fp = periodic.sum;
  const double coste = periodic.annual;
  const double cos2te = periodic.semiannual;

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

} // namespace

Result<Dtm2020Research, Error>
Dtm2020Research::LoadFromFile(const std::filesystem::path& coeff_file) {
  auto table = detail::ReadCoefficients<Coefficients>(coeff_file, "DTM2020_F107_Kp",
                                                      "Dtm2020Research::LoadFromFile");
  if (!table)
    return Result<Dtm2020Research, Error>::Err(std::move(table.error()));
  return Result<Dtm2020Research, Error>::Ok(Dtm2020Research(table.value()));
}

Result<Outputs, Error> Dtm2020Research::Evaluate(const ResearchInputs& in) const {
  return EvaluateImpl(in, nullptr);
}

Result<Outputs, Error> Dtm2020Research::EvaluateImpl(const ResearchInputs& in,
                                                     detail::ProfileData* profile) const {
  if (!std::isfinite(in.altitude_km) || !std::isfinite(in.latitude_deg) ||
      !std::isfinite(in.longitude_deg) || !std::isfinite(in.local_time_h) ||
      !std::isfinite(in.day_of_year) || !std::isfinite(in.f30) || !std::isfinite(in.f30m)) {
    return Result<Outputs, Error>::Err(MakeError(ErrorCode::kInvalidInput,
                                                 "all scalar inputs must be finite", {},
                                                 "Dtm2020Research::Evaluate"));
  }
  for (double ap : in.ap60) {
    if (!std::isfinite(ap) || ap < 0 || ap > 657) {
      return Result<Outputs, Error>::Err(MakeError(ErrorCode::kInvalidInput,
                                                   "ap60 inputs must be in [0, 657]", {},
                                                   "Dtm2020Research::Evaluate"));
    }
  }
  if (in.altitude_km <= 120.0) {
    return Result<Outputs, Error>::Err(MakeError(
        ErrorCode::kInvalidInput, "altitude_km must be > 120", {}, "Dtm2020Research::Evaluate"));
  }
  if (in.latitude_deg < -90.0 || in.latitude_deg > 90.0) {
    return Result<Outputs, Error>::Err(MakeError(ErrorCode::kInvalidInput,
                                                 "latitude_deg must be in [-90, 90]", {},
                                                 "Dtm2020Research::Evaluate"));
  }
  if (in.day_of_year < 1.0 || in.day_of_year > 366.0) {
    return Result<Outputs, Error>::Err(MakeError(ErrorCode::kInvalidInput,
                                                 "day_of_year must be in [1, 366]", {},
                                                 "Dtm2020Research::Evaluate"));
  }

  // dtm5 selects a flux bin with INT(MAX(f, fbar)). Reject values outside
  // that domain and compare double thresholds directly in GldtmHp.
  constexpr double max_flux = std::numeric_limits<int>::max();
  if (in.altitude_km > detail::kMaxDriver || in.f30 < detail::kMinFlux || in.f30 > max_flux ||
      in.f30m < detail::kMinFlux || in.f30m > max_flux) {
    return Result<Outputs, Error>::Err(MakeError(
        ErrorCode::kInvalidInput, "invalid flux or altitude", {}, "Dtm2020Research::Evaluate"));
  }
  const double alti = in.altitude_km;
  const double day = in.day_of_year;
  const double alat = detail::ToRadians(in.latitude_deg);
  const double xlon = detail::ToRadians(detail::NormalizeLongitudeDeg(in.longitude_deg));
  // Match dtm5 rounding before truncation to integer latitude bins.
  const double dlat_deg = alat * (180.0 / kPi);
  const double dlon_deg = xlon * (180.0 / kPi);
  const double hl =
      detail::LocalTimeHoursToRadians(detail::NormalizeLocalTimeHours(in.local_time_h));

  std::array<double, 3> f = {0.0, in.f30, 0.0};
  std::array<double, 3> fbar = {0.0, in.f30m, 0.0};

  std::array<double, 9> akp{};
  const auto& ap60 = in.ap60;
  std::array<double, 10> kp60{};
  for (std::size_t i = 0; i < kp60.size(); ++i) {
    kp60[i] = BintOpenEnded(ap60[i]);
  }

  // Blend three-hour windows on the ap60 scale before converting to Hp60.
  // The delays shift from 2–4 hours at low latitudes to 0–2 hours at the poles.
  const int latabs = static_cast<int>(std::abs(dlat_deg));
  if (latabs >= 70 && latabs <= 90) {
    const double xl75 = (90.0 - static_cast<double>(latabs)) / 20.0;
    akp[1] = BintOpenEnded((1.0 - xl75) * ((ap60[2] + ap60[1] + ap60[3]) / 3.0) +
                           xl75 * ((ap60[2] + ap60[3] + ap60[4]) / 3.0));
  } else if (latabs >= 30 && latabs <= 69) {
    const double xl45 = (69.0 - static_cast<double>(latabs)) / 40.0;
    akp[1] = BintOpenEnded((1.0 - xl45) * ((ap60[2] + ap60[3] + ap60[4]) / 3.0) +
                           xl45 * ((ap60[4] + ap60[3] + ap60[0]) / 3.0));
  } else {
    akp[1] = BintOpenEnded((ap60[3] + ap60[4] + ap60[0]) / 3.0);
  }

  // The hourly difference uses converted values. Index 3 is the converted
  // 24-hour mean and indices 5 through 8 hold the delayed three-hour means.
  akp[2] = kp60[1] - kp60[2];
  akp[3] = kp60[5];
  akp[4] = 0.0;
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
  const double gmlat_deg = GeomagneticLatitude(dlat_deg, dlon_deg);

  const double gmlat = gmlat_deg * (kPi / 180.0);
  const double cm = std::sin(gmlat);
  const double cm2 = cm * cm;
  const double cm4 = cm2 * cm2;
  const double sm = std::cos(gmlat);
  const double sm2 = sm * sm;

  l.p10mg = cm;
  l.p20mg = 1.5 * cm2 - 0.5;
  l.p30mg = cm * (2.5 * cm2 - 1.5);
  l.p40mg = 4.375 * cm4 - 3.75 * cm2 + 0.375;
  l.p50mg = cm * (7.875 * cm4 - 8.75 * cm2 + 1.875);
  l.p60mg = (5.5 * cm * l.p50mg - 2.5 * l.p40mg) / 3.0;
  l.p11mg = sm;
  l.p22mg = sm2 * 3.0;
  l.p31mg = sm * (7.5 * cm2 - 1.5);

  const auto hc = detail::AngularHarmonics(hl, xlon);

  double gdelt = GldtmHp(f, fbar, akp, day, tt, 1.0, l, hc);
  const double tinf = tt[1] * (1.0 + gdelt);

  double gdelt0 = GldtmHp(f, fbar, akp, day, t0, 1.0, l, hc);
  const double t120 = t0[1] * (1.0 + gdelt0);

  double gdeltp = GldtmHp(f, fbar, akp, day, tp, 1.0, l, hc);
  const double tp120 = tp[1] * (1.0 + gdeltp);

  std::array<double, 6> dbase{};

  dbase[0] = h[1] * std::exp(GldtmHp(f, fbar, akp, day, h, 0.0, l, hc));

  dbase[1] = he[1] * std::exp(GldtmHp(f, fbar, akp, day, he, 0.0, l, hc));

  dbase[2] = o[1] * std::exp(GldtmHp(f, fbar, akp, day, o, 1.0, l, hc));

  dbase[3] = az2[1] * std::exp(GldtmHp(f, fbar, akp, day, az2, 1.0, l, hc));

  dbase[4] = o2[1] * std::exp(GldtmHp(f, fbar, akp, day, o2, 1.0, l, hc));

  dbase[5] = az[1] * std::exp(GldtmHp(f, fbar, akp, day, az, 1.0, l, hc));

  const detail::Column column{tinf, t120, tp120, dbase};
  if (profile)
    profile->column = column;
  return detail::EvaluateColumn(column, alti, "Dtm2020Research::Evaluate");
}

} // namespace dtm2020
