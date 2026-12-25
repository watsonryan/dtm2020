# Change log

## Unreleased

### Upgrade notes

- Request dtm2020 0.2 and rebuild dependents. The 0.1 CMake package predates the binary interface change.

- Both model variants, their coefficients, vertical profiles and the operational uncertainty calculation now use double precision throughout. Rebuild downstream binaries because coefficient storage and uncertainty function signatures changed. Recheck saved research results near integer latitude bins. The [validation guide](docs/validation.md) reports the measured differences against single-precision SWAMI.

- The CMake target now requires C++23 and a standard library with `std::expected`. Rebuild downstream applications. The original operational and research source interfaces and CGS output fields remain available. See the [migration guide](docs/operational_vs_research.md).
- Research outputs change where the original port reset high-activity damping between species or selected an adjacent integer latitude bin. Recheck stored results against the [documented reference](docs/validation.md).
- Evaluation rejects nonfinite inputs, unsupported activity ranges, nonpositive flux and invalid numerical outputs. Loading rejects incompatible official tables, invalid headers, truncated or misnumbered records and trailing data. Custom tables should follow the [file contract](docs/model_notes.md).
- Benchmarks now require `DTM2020_BUILD_BENCHMARKS=ON` or a profile preset. Embedded builds default to the library alone. Fortran vector regeneration writes into the build tree by default.

### Added

- `<dtm2020/dtm2020.hpp>` provides typed model queries, checked results, SI mass density, individual species, mean particle mass and checked operational uncertainty.
- `Ap60History::from_hourly` validates and packs a newest-first 24-hour series. Both models support span-based batches and prepared altitude profiles that can outlive their models.
- The CLI accepts `--si`. Default output retains historical keys and units.
- CMake exports `dtm2020::dtm2020` with an optional `research` component. Tests build and run both relocated and embedded consumers.
- `DTM2020_REQUIRE_REFERENCE_DATA` makes missing reference data a configuration failure. Normal offline runs distinguish skipped external tests from passes.
- A reproducible, opt-in comparison checks both operational modes, research, uncertainty and all output fields against local Fortran sources. The benchmark suite now compares scalar, batch and prepared workloads with external coefficients.

### Corrected

- Research now preserves the reference call order and activity updates within each evaluation, reproduces the reference latitude conversion and avoids singular unused magnetic longitude calculations.
- Both models share coefficient parsing, geographic and periodic harmonics and the vertical density law. The default floating-point settings override inherited fast-math assumptions in library code.
- Strict builds preserve floating-point exceptions after a Clang x86-64 regression raised `FE_INVALID` in unused vector lanes. Package tests preserve compiler flags and multi-architecture settings. Empty coefficient paths fail before opening a stream.
- Regression checks now validate full CSV shape, apply explicit small-density tolerances and use the published research benchmark's local-time angle. Concurrent tests use deterministic read-only synthetic tables.
