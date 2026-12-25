# DTM2020 for C++23

Compute thermospheric temperature, total mass density and six species mass densities from location, local solar time, season and space weather. The self-contained C++23 library uses double precision for both models, including coefficient parsing and prepared profiles. It reads an external coefficient table once and supports independent queries, batches and altitude profiles.

| Model | Coefficient file | Required solar and geomagnetic inputs |
|---|---|---|
| `OperationalModel` | `DTM_2020_F107_Kp.dat` | F10.7 at t − 24 h, trailing 81-day F10.7 mean, Kp at t − 3 h and preceding 24-hour mean |
| `ResearchModel` | `DTM_2020_F30_ap60.dat` | Rescaled F30 at t − 24 h, 81-day mean and hourly ap60 history |

**Upgrading an existing build** — Rebuild every consumer after the precision change. Research users should check [integer latitude bins](docs/numerical_fidelity.md) when comparing stored densities.

**Release status** — The repository carries a [GPL-3.0 notice](LICENSE). Permissions for use and redistribution of the translation, fixtures and external tables under the [upstream terms](THIRD_PARTY_NOTICES.md) need confirmation before release. Obtain authorized tables separately. Synthetic test coefficients have no physical interpretation.

## Build and test offline

Use CMake 3.25 or newer and a C++23 compiler and standard library with `std::expected`. These commands use Ninja. The build does not download dependencies.

```sh
cmake -S . -B build/release -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/release --parallel
ctest --test-dir build/release --output-on-failure
```

Two tests report **Skipped** if neither external table is available. To require both model comparisons, add the following options to the configure command, substituting your paths.

```sh
-DDTM2020_REQUIRE_REFERENCE_DATA=ON \
-DDTM2020_OPERATIONAL_COEFF_FILE=/path/to/DTM_2020_F107_Kp.dat \
-DDTM2020_RESEARCH_COEFF_FILE=/path/to/DTM_2020_F30_ap60.dat
```

Use `-DDTM2020_ENABLE_RESEARCH=OFF` for an operational-only package. In that configuration only the operational table is needed for required-data tests.

## Evaluate a point

```cpp
#include <dtm2020/dtm2020.hpp>
#include <iostream>

int main() {
  auto model = dtm2020::OperationalModel::load("DTM_2020_F107_Kp.dat");
  if (!model) {
    std::cerr << dtm2020::FormatError(model.error()) << '\n';
    return 1;
  }
  const dtm2020::OperationalQuery query{
      .altitude_km = 400, .latitude_deg = 45, .longitude_deg = -75,
      .local_solar_time_hours = 12, .day_of_year = 100,
      .f107_previous_day = 120, .f107_average = 115,
      .kp_delayed_3h = 3, .kp_mean_24h = 2};
  const auto sample = model->evaluate(query);
  if (!sample) {
    std::cerr << dtm2020::FormatError(sample.error()) << '\n';
    return 2;
  }
  std::cout << sample->mass_density_kg_m3() << " kg/m^3 at "
            << sample->temperature_k() << " K\n";
}
```

The [compiled example](examples/sample.cpp) accepts the table path as its only argument. With the [reference table](validation/reference.json), this query gives approximately **3.37989 × 10⁻¹² kg/m³ at 1075.48 K**.

```sh
build/release/dtm2020_sample /path/to/DTM_2020_F107_Kp.dat
build/release/dtm2020_cli --si /path/to/DTM_2020_F107_Kp.dat 400 45 -75 12 100 120 115 3 2
```

CLI arguments follow the example's field order. Without `--si`, output retains the historical CGS density and `mean_mol_mass_g` keys. The latter represents a dimensionless mass ratio. Invalid numbers, missing tables and failed evaluations return a nonzero exit code.

## Integrate with CMake

```sh
cmake --install build/release --prefix "$PWD/build/prefix"
```

Configure your project with `-DCMAKE_PREFIX_PATH=/absolute/path/to/build/prefix`. Link the imported target to inherit the language requirement, include path and enabled features.

```cmake
find_package(dtm2020 0.2 CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE dtm2020::dtm2020)
```

If your application requires the research model, use `find_package(dtm2020 0.2 CONFIG REQUIRED COMPONENTS research)`. For a vendored checkout, `add_subdirectory(external/dtm2020)` defines the same target. Embedded builds default to library only. Neither option installs coefficient tables.

## API reference

With Doxygen installed, run `cmake --build build/release --target docs` after configuring
the project. Open `build/release/doxygen/html/index.html` for the C++ example, model
interfaces, implementation notes and validation tools. The reference includes both
model variants regardless of which one you built. Doxygen is optional for library builds.

## Using the library

- [Model inputs and units](docs/model_notes.md) covers time delays, coordinate conventions, table formats and mass units. Supply solar and geomagnetic inputs yourself. The library does not fetch weather or convert UTC to local solar time.
- [Research example and migration guide](docs/operational_vs_research.md) explains the hourly ap60 builder, optional research support and the original CGS interfaces.
- [Batch and profile examples](docs/thread_safety_and_performance.md) describe ownership, failure handling and concurrent evaluation. [Benchmarks](docs/perf_baseline.md) measure each interface.
- [Numerical conventions](docs/numerical_fidelity.md) and [Fortran validation](docs/validation.md) cover the low-altitude transition, high-activity behavior, uncertainty limits and per-field tolerances.
- [Astroforces integration](docs/astroforces.md) records driver timing, the midnight example and the 2024 weather comparison.

See the [change log](CHANGELOG.md), [contributor guide](CONTRIBUTING.md) and [licensing notes](docs/licensing.md).
