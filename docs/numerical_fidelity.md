# Numerical conventions and regression limits

DTM2020 uses single-precision arithmetic to follow the reference routines. Inputs and returned fields are doubles at the C++ boundary. Widening a binary32 result preserves its value without creating more significant digits. With `DTM2020_STRICT_FP=ON` (default), GCC and Clang builds use `-fno-fast-math -ffp-contract=off -ftrapping-math`. MSVC builds use `/fp:strict`. Respecting floating-point exceptions prevents Clang on x86-64 from evaluating 0/0 in unused lanes of a vectorized research calculation. The polar regression checks for unexpected invalid operations and division by zero. Optimized mathematical functions can still vary across toolchains.

## Compatibility choices

- **Operational** follows MCM by default. Between 120 and 150 km it attenuates selected molecular nitrogen terms. Use `OperationalModel::load(path, {.emulate_mcm_transition = false})` for the standalone dtm3 calculation. A prepared profile re-evaluates that transition at the requested height.
- **Research** follows the dtm5 call order. When the mean activity converted to Hp exceeds 7.5, the routine repeatedly reduces selected excursions above 9. Nine calls share one evaluation-local activity vector. Restoring the inputs for each call changes later species results. The [synthetic regression](../tests/research_smoke_test.cpp) isolates hydrogen in the fourth call and checks the expected density ratio exp(0.1 / 625).
- **Latitude bins** follow the reference's binary32 conversion to radians and back before truncating absolute latitude. For example, −32° can select bin 31. The magnetic calculation uses only latitude. Omitting an unused magnetic longitude avoids division by zero near the poles.

## Uncertainty

Operational `SigmaFunctionPercent` and `DensityUncertaintyPercent` preserve the raw empirical polynomial. Its altitude term is held at 200 and 500 km outside that interval. For latitude 8°, local hour 15, day 365, 200 km, mean F10.7 of 220 and delayed Kp of zero, the reference returns approximately −0.06121%. A negative estimate is unusable as a standard deviation. `OperationalModel::density_uncertainty_percent` validates the query and returns `kNumericalFailure` for a negative or nonfinite result.

## Regression policy

| Coverage | Acceptance |
|---|---|
| 256 offline operational vectors | All ten fields within two representable binary32 steps of their frozen values. This covers observed libm differences on macOS and Linux arm64, including combined sine/cosine evaluation. |
| 36 MCM operational vectors | Relative tolerance of 1e−5 for temperatures and 1e−6 for all other outputs. No absolute floor for small densities. |
| Four published research cases | Reproduce the benchmark angle of 3.1415 rad by converting to local hours. Allow 0.001 K absolute for temperatures and 2e−5 relative for total density because the published values are rounded. |
| Two targeted research cases | Check high activity and integer-latitude binning against unrounded dtm5 total density at 1e−5 relative. |
| Independent Fortran comparison | 12,764 cases and 132,844 scalar comparisons. Require at most 1e−5 relative error per nonzero field, exact zero for reference zeros, and identical values between C++ interfaces. |

The two external-table tests explicitly skip when the default files are absent. Use `DTM2020_REQUIRE_REFERENCE_DATA=ON` when skips are unacceptable. The [validation guide](validation.md) explains the temporary reference adaptations, seed, coverage, reports and the separate Fortran gate.

For the initial review of commit `7a26b78`, the largest relative research density differences were 11.07% in 2,500 high-activity cases and 1.85% on the 1,086-case integer-latitude grid. The updated implementation reduced these maxima to about 1.30 × 10⁻⁶ and 1.04 × 10⁻⁶ respectively in the review comparison. The extreme inputs are deliberate stress cases. Agreement with an implementation measures reproducibility. Physical validation would require independent atmospheric observations.
