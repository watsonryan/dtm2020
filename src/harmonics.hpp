/**
 * @file harmonics.hpp
 * @brief Latitude, longitude, seasonal and local-time terms common to dtm3 and dtm5.
 * @author Watson
 */
#pragma once

#include <array>
#include <cmath>
#include <numbers>

namespace dtm2020::detail {

/** @brief Double-precision value of pi for all angular conversions. */
inline constexpr double kPi = std::numbers::pi;

/**
 * @brief Associated Legendre functions of the sine of latitude in the DTM convention.
 *
 * The two digits give degree and order. Each model fills the geomagnetic terms
 * it needs after computing the shared geographic terms.
 */
struct LegendreContext {
  double p10 = 0.0; ///< Sine of geographic latitude.
  double p20 = 0.0; ///< Geographic zonal term of degree 2.
  double p30 = 0.0; ///< Geographic zonal term of degree 3.
  double p40 = 0.0; ///< Geographic zonal term of degree 4.
  double p50 = 0.0; ///< Geographic zonal term of degree 5.
  double p60 = 0.0; ///< Geographic zonal term of degree 6.
  double p11 = 0.0; ///< Cosine of geographic latitude.
  double p21 = 0.0; ///< Geographic order-1 term of degree 2.
  double p31 = 0.0; ///< Geographic order-1 term of degree 3.
  double p41 = 0.0; ///< Geographic order-1 term of degree 4.
  double p51 = 0.0; ///< Geographic order-1 term of degree 5.
  double p22 = 0.0; ///< Semidiurnal latitude term of degree 2.
  double p32 = 0.0; ///< Semidiurnal latitude term of degree 3.
  double p42 = 0.0; ///< Semidiurnal latitude term of degree 4.
  double p52 = 0.0; ///< Degree-5 intermediate in the order-2 recurrence.
  double p62 = 0.0; ///< Semidiurnal latitude term of degree 6.
  double p33 = 0.0; ///< Terdiurnal latitude term of degree 3.

  double p10mg = 0.0; ///< Sine of geomagnetic latitude.
  double p20mg = 0.0; ///< Geomagnetic zonal term of degree 2.
  double p40mg = 0.0; ///< Geomagnetic zonal term of degree 4.
  double p11mg = 0.0; ///< Cosine of geomagnetic latitude.
  double p22mg = 0.0; ///< Geomagnetic semidiurnal term of degree 2.
  double p31mg = 0.0; ///< Geomagnetic diurnal term of degree 3.
  double p30mg = 0.0; ///< Geomagnetic zonal term of degree 3.
  double p50mg = 0.0; ///< Degree-5 intermediate in the geomagnetic zonal recurrence.
  double p60mg = 0.0; ///< Geomagnetic zonal term of degree 6.
};

/** @brief Trigonometric factors shared by all temperature and species series at one point. */
struct HarmonicContext {
  double cos_lon = 0.0; ///< Cosine of east longitude.
  double sin_lon = 0.0; ///< Sine of east longitude.
  double ch = 0.0;      ///< Cosine of the diurnal phase.
  double sh = 0.0;      ///< Sine of the diurnal phase.
  double c2h = 0.0;     ///< Cosine of the semidiurnal phase.
  double s2h = 0.0;     ///< Sine of the semidiurnal phase.
  double c3h = 0.0;     ///< Cosine of the terdiurnal phase.
  double s3h = 0.0;     ///< Sine of the terdiurnal phase.
};

/**
 * @brief Convert a geographic angle in the reference operation order.
 * @param deg Angle in degrees.
 * @return Angle in radians.
 */
inline double ToRadians(double deg) { return deg * kPi / 180.0; }

/**
 * @brief Convert local solar time to a diurnal phase measured from midnight.
 * @param hours Local solar time in hours.
 * @return Phase in radians, with pi at noon.
 */
inline double LocalTimeHoursToRadians(double hours) { return hours * kPi / 12.0; }

/**
 * @brief Wrap a longitude before conversion to radians.
 * @param longitude_deg Finite longitude in degrees east.
 * @return Equivalent nonnegative longitude modulo 360 degrees.
 */
inline double NormalizeLongitudeDeg(double longitude_deg) {
  if (longitude_deg >= 0.0 && longitude_deg < 360.0) {
    return longitude_deg;
  }
  double x = std::fmod(longitude_deg, 360.0);
  if (x < 0.0) {
    x += 360.0;
  }
  return x;
}

/**
 * @brief Wrap local solar time before evaluating daily harmonics or uncertainty.
 * @param local_time_h Finite local solar time in hours.
 * @return Equivalent nonnegative time modulo 24 hours.
 */
inline double NormalizeLocalTimeHours(double local_time_h) {
  if (local_time_h >= 0.0 && local_time_h < 24.0) {
    return local_time_h;
  }
  double x = std::fmod(local_time_h, 24.0);
  if (x < 0.0) {
    x += 24.0;
  }
  return x;
}

/**
 * @brief Compute the shared geographic Legendre functions through degree six.
 * @param latitude_rad Geographic latitude in radians.
 * @return Geographic basis with all geomagnetic entries initialized to zero.
 */
inline LegendreContext GeographicBasis(double latitude_rad) {
  const double c = std::sin(latitude_rad);
  const double c2 = c * c;
  const double c4 = c2 * c2;
  const double s = std::cos(latitude_rad);
  const double s2 = s * s;

  LegendreContext l;
  l.p10 = c;
  l.p20 = 1.5 * c2 - 0.5;
  l.p30 = c * (2.5 * c2 - 1.5);
  l.p40 = 4.375 * c4 - 3.75 * c2 + 0.375;
  l.p50 = c * (7.875 * c4 - 8.75 * c2 + 1.875);
  l.p60 = (5.5 * c * l.p50 - 2.5 * l.p40) / 3.0;
  l.p11 = s;
  l.p21 = 3.0 * c * s;
  l.p31 = s * (7.5 * c2 - 1.5);
  l.p41 = c * s * (17.5 * c2 - 7.5);
  l.p51 = s * (39.375 * c4 - 26.25 * c2 + 1.875);
  l.p22 = 3.0 * s2;
  l.p32 = 15.0 * c * s2;
  l.p42 = s2 * (52.5 * c2 - 7.5);
  l.p52 = 3.0 * c * l.p42 - 2.0 * l.p32;
  l.p62 = 2.75 * c * l.p52 - 1.75 * l.p42;
  l.p33 = 15.0 * s * s2;

  return l;
}

/**
 * @brief Compute longitude factors and the first three harmonics of local solar time.
 * @param hl Diurnal phase measured from local midnight in radians.
 * @param longitude_rad East longitude in radians.
 * @return Sine and cosine factors for the temperature and species series.
 */
inline HarmonicContext AngularHarmonics(double hl, double longitude_rad) {
  HarmonicContext hc;
  hc.cos_lon = std::cos(longitude_rad);
  hc.sin_lon = std::sin(longitude_rad);
  hc.ch = std::cos(hl);
  hc.sh = std::sin(hl);
  hc.c2h = hc.ch * hc.ch - hc.sh * hc.sh;
  hc.s2h = 2.0 * hc.ch * hc.sh;
  hc.c3h = hc.c2h * hc.ch - hc.s2h * hc.sh;
  hc.s3h = hc.s2h * hc.ch + hc.c2h * hc.sh;

  return hc;
}

/** @brief One coefficient or basis series, with index zero unused for Fortran parity. */
using Series = std::array<double, 96 + 1>;

/** @brief Periodic contribution and the phase factors reused by geomagnetic terms. */
struct PeriodicTerms {
  double sum;        ///< Seasonal and local-time sum before activity and longitude terms.
  double annual;     ///< Annual cosine with the phase offset from coefficient 18.
  double semiannual; ///< Semiannual cosine with the phase offset from coefficient 20.
};

/**
 * @brief Sum the seasonal and local solar time terms in the common dtm3 and dtm5 order.
 * @param day Fractional day of year.
 * @param mean_flux_offset Mean flux on the F10.7 scale minus 150 solar flux units.
 * @param a Coefficients for one temperature, gradient or species.
 * @param l Geographic Legendre functions.
 * @param h Local solar time harmonics.
 * @return Dimensionless partial sum and the phases needed by the activity terms.
 */
inline PeriodicTerms SeasonalAndLocalTime(double day, double mean_flux_offset, const Series& a,
                                          const LegendreContext& l, const HarmonicContext& h) {
  // Reference annual and semiannual angular rates in radians per day.
  constexpr double rot = 0.017214206;
  constexpr double rot2 = 0.034428412;
  Series da{};
  da[6] = mean_flux_offset;
  da[9] = std::cos(rot * (day - a[11]));
  da[10] = l.p20 * da[9];
  da[12] = std::cos(rot2 * (day - a[14]));
  da[13] = l.p20 * da[12];

  const double coste = std::cos(rot * (day - a[18]));
  da[15] = l.p10 * coste;
  da[16] = l.p30 * coste;
  da[17] = da[6] * da[15];
  const double cos2te = std::cos(rot2 * (day - a[20]));
  da[19] = l.p10 * cos2te;
  da[39] = l.p30 * cos2te;
  da[59] = da[6] * da[19];

  da[21] = l.p11 * h.ch;
  da[22] = l.p31 * h.ch;
  da[23] = da[6] * da[21];
  da[24] = da[21] * coste;
  da[25] = l.p21 * h.ch * coste;
  da[26] = l.p11 * h.sh;
  da[27] = l.p31 * h.sh;
  da[28] = da[6] * da[26];
  da[29] = da[26] * coste;
  da[30] = l.p21 * h.sh * coste;
  da[94] = l.p51 * h.ch;
  da[95] = l.p51 * h.sh;

  da[31] = l.p22 * h.c2h;
  da[37] = l.p42 * h.c2h;
  da[32] = l.p32 * h.c2h * coste;
  da[33] = l.p22 * h.s2h;
  da[38] = l.p42 * h.s2h;
  da[34] = l.p32 * h.s2h * coste;
  da[88] = l.p32 * h.c2h;
  da[89] = l.p32 * h.s2h;
  da[90] = da[6] * da[31];
  da[91] = da[6] * da[33];
  da[92] = l.p62 * h.c2h;
  da[93] = l.p62 * h.s2h;
  da[35] = l.p33 * h.c3h;
  da[36] = l.p33 * h.s3h;

  const double fp = a[9] * da[9] + a[10] * da[10] + a[12] * da[12] + a[13] * da[13] +
                    a[15] * da[15] + a[16] * da[16] + a[17] * da[17] + a[19] * da[19] +
                    a[21] * da[21] + a[22] * da[22] + a[23] * da[23] + a[24] * da[24] +
                    a[25] * da[25] + a[26] * da[26] + a[27] * da[27] + a[28] * da[28] +
                    a[29] * da[29] + a[30] * da[30] + a[31] * da[31] + a[32] * da[32] +
                    a[33] * da[33] + a[34] * da[34] + a[35] * da[35] + a[36] * da[36] +
                    a[37] * da[37] + a[38] * da[38] + a[39] * da[39] + a[59] * da[59] +
                    a[88] * da[88] + a[89] * da[89] + a[90] * da[90] + a[91] * da[91] +
                    a[92] * da[92] + a[93] * da[93] + a[94] * da[94] + a[95] * da[95];

  return {fp, coste, cos2te};
}

/**
 * @brief Accumulate longitude terms with the partial sum first to preserve reference rounding.
 * @param fp Periodic sum including the model-specific activity terms.
 * @param a Series containing longitude coefficients 49 through 58.
 * @param l Geographic Legendre functions.
 * @param h Longitude sine and cosine factors.
 * @return Completed periodic sum before solar flux modulation.
 */
inline double AddLongitude(double fp, const Series& a, const LegendreContext& l,
                           const HarmonicContext& h) {
  return fp + a[49] * (l.p11 * h.cos_lon) + a[50] * (l.p21 * h.cos_lon) +
         a[51] * (l.p31 * h.cos_lon) + a[52] * (l.p41 * h.cos_lon) + a[53] * (l.p51 * h.cos_lon) +
         a[54] * (l.p11 * h.sin_lon) + a[55] * (l.p21 * h.sin_lon) + a[56] * (l.p31 * h.sin_lon) +
         a[57] * (l.p41 * h.sin_lon) + a[58] * (l.p51 * h.sin_lon);
}

} // namespace dtm2020::detail
