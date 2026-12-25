# Numerical conventions and regression limits

Operational and research queries use a single double-precision implementation. Coefficients, angular harmonics, activity calculations, vertical profiles, partial densities, total density and the operational uncertainty polynomial all use `double`. Existing input range checks still reject extreme altitudes and solar fluxes without narrowing user inputs. Rebuild consumers because coefficient arrays and the uncertainty functions changed their binary interfaces.

With `DTM2020_STRICT_FP=ON` (default), GCC and Clang builds use `-fno-fast-math -ffp-contract=off -ftrapping-math`. MSVC builds use `/fp:strict`. Respecting floating-point exceptions prevents Clang on x86-64 from evaluating 0/0 in unused lanes of a vectorized research calculation. The polar regression checks for unexpected invalid operations and division by zero. Optimized mathematical functions can still vary across toolchains.

## Compatibility choices

- **Operational** follows MCM by default. Between 120 and 150 km it attenuates selected molecular nitrogen terms. Use `OperationalModel::load(path, {.emulate_mcm_transition = false})` for the standalone dtm3 calculation. A prepared profile re-evaluates that transition at the requested height.
- **Research** follows the dtm5 call order. When the mean activity converted to Hp exceeds 7.5, the routine repeatedly reduces selected excursions above 9. Nine calls share one evaluation-local activity vector. Restoring the inputs for each call changes later species results. The [synthetic regression](../tests/research_smoke_test.cpp) isolates hydrogen in the fourth call and checks the expected density ratio exp(0.1 / 625).
- **Research latitude bins** follow dtm5's conversion to radians and back in double precision before truncating absolute latitude. The arithmetic order matters. At −32° the promoted reference selects bin 32, while at 30° the conversion yields 29.999999999999996°, selecting bin 29. Gradients that cross an activity-bin change can depend on the probe distance. Operational DTM has no such latitude bins. The magnetic calculation uses only latitude. Omitting an unused magnetic longitude avoids division by zero near the poles.

## Uncertainty

Operational `SigmaFunctionPercent` and `DensityUncertaintyPercent` preserve the raw empirical polynomial. Its altitude term is held at 200 and 500 km outside that interval. For latitude 8°, local hour 15, day 365, 200 km, mean F10.7 of 220 and delayed Kp of zero, the reference returns approximately −0.06121%. A negative estimate is unusable as a standard deviation. `OperationalModel::density_uncertainty_percent` validates the query and returns `kNumericalFailure` for a negative or nonfinite result.

## Regression policy

| Coverage | Acceptance |
|---|---|
| 256 offline operational vectors | All ten fields agree with the double-precision Fortran fixture to 1e−11 relative. Require exact zeros. |
| 36 MCM operational vectors | Relative tolerance of 1e−11 on all ten double-precision Fortran outputs. No absolute floor for small densities. |
| Synthetic vertical derivatives | Compare independent analytical slopes at 160, 400 and 800 km with fourth-order differences of scalar and prepared profiles to 2e−9 relative. |
| Four published research cases | Reproduce the benchmark angle of 3.1415 rad by converting to local hours. Allow 0.001 K absolute for temperatures and 2e−5 relative for total density because the published values are rounded. |
| Five targeted research cases | Check high activity, −32° and both sides of the 30° bin against unrounded double-precision dtm5 densities at 1e−11 relative. |
| Independent Fortran comparison | 12,764 cases and 132,844 scalar comparisons. Require at most 1e−11 relative error per nonzero field, exact zero for reference zeros, and identical values between C++ interfaces. |

The two external-table tests explicitly skip when the default files are absent. Use `DTM2020_REQUIRE_REFERENCE_DATA=ON` when skips are unacceptable. The [validation guide](validation.md) explains the temporary reference adaptations, seed, coverage, reports and the separate Fortran gate.

## Vertical derivative check

The [synthetic profile test](../tests/modern_api_test.cpp) uses both bundled tables above the nitrogen transition. Their exospheric temperature is 1,000 K, their 120 km temperature is 500 K and the boundary temperature gradient is 100 K/km. For each species the logarithmic slope per km follows from differentiating the profile equation.

```text
q = (R + 120) / (R + z)
d log(ρᵢ) / dz = −σ q² [γᵢ + (1 + αᵢ + γᵢ)(T∞ − T)/T]
```

The test multiplies each logarithmic slope by its species density and sums the contributions. It compares that derivative with centered estimates at 64 and 32 m and at 16 and 8 m, canceling the leading quadratic error in each pair. The test checks equality between scalar and prepared profiles at every displaced height. The empirical model still requires observations to establish physical accuracy.
