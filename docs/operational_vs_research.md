# Choosing a model and migrating existing code

Use the operational model with daily F10.7 and three-hourly Kp. The research path needs a different coefficient file, a rescaled F30 series and hourly ap60 observations. Do not substitute one model's drivers for the other. See [model notes](model_notes.md) for the time convention.

## Research example

The build enables research by default. The exported target defines `DTM2020_ENABLE_RESEARCH` when available. Requiring the `research` component in CMake catches an incompatible installation at configuration time.

```cpp
#include <dtm2020/dtm2020.hpp>
#include <array>
#include <iostream>

int main() {
  auto model = dtm2020::ResearchModel::load("DTM_2020_F30_ap60.dat");
  if (!model) {
    std::cerr << dtm2020::FormatError(model.error()) << '\n';
    return 1;
  }

  // Example observations, newest first. Entry i is ap60 at t minus i hours.
  const std::array<double, 24> hourly{
      18, 12, 9, 15, 15, 8, 9, 10, 7, 6, 8, 10,
      9,  8,  5,  7,  9, 8, 7,  4, 6, 8, 7,  6};
  auto history = dtm2020::Ap60History::from_hourly(hourly);
  if (!history) {
    std::cerr << dtm2020::FormatError(history.error()) << '\n';
    return 2;
  }
  const auto sample = model->evaluate({
      .altitude_km = 400, .latitude_deg = 45, .longitude_deg = -75,
      .local_solar_time_hours = 12, .day_of_year = 100,
      .f30_previous_day = 120, .f30_average = 115, .ap60 = *history});
  if (!sample) {
    std::cerr << dtm2020::FormatError(sample.error()) << '\n';
    return 3;
  }
  std::cout << sample->mass_density_kg_m3() << " kg/m^3\n";
}
```

The builder checks every observation, averages the supplied 24 samples and computes four three-hour means. The model converts ap60 to Hp internally. If you have precomputed aggregates, set the ten named members of [Ap60History](../include/dtm2020/input.hpp) directly. Default query fields use NaN so an omitted driver fails validation. Explicit zero activity is valid.

## Migration from the original interface

Rebuild consumers with C++23. Existing source using the operational or research headers can continue to use `LoadFromFile`, `Evaluate`, `Result<T, Error>` and `Outputs`. The modern interface is available in `<dtm2020/dtm2020.hpp>`.

| Existing call or value | Modern equivalent | Meaning |
|---|---|---|
| `Dtm2020Operational::LoadFromFile` | `OperationalModel::load` | Optional second argument controls the MCM transition |
| `Dtm2020Research::LoadFromFile` | `ResearchModel::load` | Requires the research table |
| `Evaluate(inputs)` | `evaluate(query)` | Returns `std::expected<Sample, Error>` |
| `local_time_h` | `local_solar_time_hours` | Local solar time in hours |
| `f107`, `f107m` | `f107_previous_day`, `f107_average` | Daily lagged flux and trailing 81-day mean |
| `f30`, `f30m` | `f30_previous_day`, `f30_average` | Same timing, rescaled F30 |
| `ap60[10]` | `Ap60History` | Use the named values or the checked builder |
| `density_g_cm3 * 1000` | `mass_density_kg_m3()` | Apply the conversion only once |
| `d_o_g_cm3 * 1000` | `partial_density_kg_m3(Species::AtomicOxygen)` | Optional SI mass density, empty for unknown species |
| `mean_mol_mass_g` | `mean_relative_mass()` | Dimensionless ratio. Use `mean_particle_mass_kg()` for mass |
| `DensityUncertaintyPercent` | `density_uncertainty_percent` | Operational only. Checked API rejects a negative or nonfinite estimate |

`Sample::legacy()` returns an `Outputs` copy for callers that still use CGS. No model call changes the application's logger. Inspect `error().code` for control flow and use `FormatError` for single-line diagnostics. Optional logging helpers live in `<dtm2020/logging.hpp>`.

The high-activity research correction and tighter validation affect both interfaces. Review the [change log](../CHANGELOG.md) before updating stored baselines.
