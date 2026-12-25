# Inputs, units and files

## Query coordinates and time

Every input must be finite. Modern queries initialize missing fields to NaN. The caller supplies the location and time consistently. Neither model computes terrestrial coordinates, Earth orientation, local solar time or space weather from a timestamp.

| Input | Convention |
|---|---|
| `altitude_km` | Greater than 120 km. Use the documented range through 1,500 km. Successful extrapolation above that range carries no accuracy guarantee. |
| `latitude_deg` | −90° to +90° inclusive |
| `longitude_deg` | Degrees east, wrapped to one revolution |
| `local_solar_time_hours` | Hours, wrapped to one day |
| `day_of_year` | Fractional day number in [1, 366]. The evaluator has no year or leap-day context. |

## Weather at evaluation time t

Follow the [SWAMI DTM2020 implementation instructions](https://github.com/swami-h2020-eu/mcm/blob/a488a7c9d030bfbe86e88ab3d28a7ec5589b92e0/docs/dtm2020.rst). The instantaneous solar flux is interpolated at **t − 24 h**. Interpolate the 81-day mean at **t**. Both flux inputs must be positive. The input checks retain the original driver's range for altitude and flux. All calculations use the supplied double values directly.

- **Operational** uses daily F10.7 and its trailing 81-day mean, Kp at **t − 3 h**, and mean Kp over the preceding 24 h. Kp must be in [0, 9]. Interpolate the three-hour ap series before converting back to Kp. A current Kp slot or a calendar-day summary can produce different densities. See the [adapter audit](astroforces.md).
- **Research** uses daily and mean F30 rescaled to the F10.7 scale before evaluation. Follow the upstream decimal-year regression. Each ap60 entry must be in [0, 657]. The library performs the conversion to Hp internally.

The [hourly builder](operational_vs_research.md) takes 24 values in **newest-first** order. Use directly supplied aggregates for a different observational time-tag convention. The original research API expects this ten-element order.

| C++ index | Hours before t |
|---|---|
| 0 | 4 |
| 1–4 | 0, 1, 2, 3 respectively |
| 5 | 24-hour mean, implemented as 0–23 in the builder |
| 6–9 | Means over 5–7, 9–11, 14–16 and 19–21 respectively, inclusive |

## Coefficient files

Use the matching table for each model. The [reference manifest](../validation/reference.json) identifies the exact files used for comparison. The loader rejects the opposite SWAMI model tag in the title. Custom titles remain supported, so this check cannot establish provenance. Record a checksum for the table used by your application.

The first line is a nonblank title. The second declares 1 to 96 rows, optionally followed by the width `9` and the complete labels `TT H HE O N2 O2 N T0 TP`. Records are numbered consecutively from 1. Each contains nine value/uncertainty pairs, using Fortran `I4,9(E13.6,E9.2)` widths or whitespace-separated numbers. The reader accepts E and D exponents, validates the uncertainties and retains the coefficients. Short custom tables zero-fill undeclared rows. Missing rows, duplicate indices, nonfinite numbers and unexpected trailing data are errors.

## Outputs

Temperatures are in kelvin. `Sample` reports total and partial mass densities in kg/m³. The six species are H, He, O, N₂, O₂ and N. Their sum can differ slightly from total density because of floating-point rounding during summation and unit conversion. `Outputs` in the original interface reports g/cm³. Multiply by 1,000 exactly once for SI.

The legacy `mean_mol_mass_g` field holds the dimensionless ratio of mass density to number density times the model hydrogen mass, computed as ρ / (n × mₕ). Use `mean_relative_mass()` for that ratio and `mean_particle_mass_kg()` for its product with 1.6606 × 10⁻²⁷ kg. See [numerical conventions](numerical_fidelity.md) for the raw and checked uncertainty calculations.
