# Reproducing the Fortran comparison

The comparison measures implementation agreement with SWAMI MCM's single-precision calculations. Assessing the physical accuracy of predicted density requires observations.

## Run the full check

Use an authorized local SWAMI MCM checkout. The [reference manifest](../validation/reference.json) records the upstream revision and SHA-256 digests for four Fortran files and two coefficient tables. Review the [licensing notes](licensing.md) before using the reference or sharing generated results. External source files and tables stay out of the C++ package.

Run from this repository with Python 3.9+, CMake 3.25+, Ninja, a C++23 toolchain supporting `std::expected`, and GNU Fortran. The Python script uses the standard library. Set `CXX` and `FC` to override the compiler executables.

```sh
python3 -B validation/parity.py --mcm /path/to/mcm --output build/validation/parity
```

The script checks the source and table hashes before compiling. For a new reference release, review the changed data, loader and interfaces before updating the manifest. A missing file, changed digest, compiler or program failure, missing or extra output, malformed record, nonfinite value, inconsistent C++ interfaces or failed tolerance returns a nonzero exit status. A fresh CMake Release build links the same `dtm2020::dtm2020` target as a downstream consumer. Each driver loads the external coefficient table independently.

For a full local CMake, sanitizer, fixture and parity run, use `REF_FORTRAN_ROOT=/path/to/mcm tools/validate_all.sh`. To test just the reporting and comparison code offline, run `python3 -B -m unittest discover -s validation` with no Fortran compiler or external files.

## Coverage

| Mode | Cases | Inputs |
|---|---:|---|
| MCM operational | 3,870 | 36 tracked inputs, 2,500 randomized points, 1,000 transition-layer points, 78 boundary cases and 256 upper-atmosphere points |
| Standalone operational | 1,334 | 1,000 transition-layer points with MCM attenuation disabled, 78 boundary cases and 256 upper-atmosphere points |
| Research | 7,560 | Four noon benchmark inputs, 2,500 varied and 2,500 high-activity cases, 1,086 integer-latitude cases, 1,000 hourly profiles, 16 lookup and diagnostic cases, 120 branch edges, 78 boundary cases and 256 upper-atmosphere points |

The 12,764 cases use a fixed seed of 20201225. The 78 boundary cases combine 13 altitudes from 120.001 through 1,500 km, latitudes −90°, 0° and 90°, longitude 291° and days 1 and 366. The grid includes both sides of 150, 200 and 500 km. Each upper-atmosphere group varies the altitude from 1,000 to 1,500 km.

The two sets of 2,500 research cases vary ap60 entries independently over 0–150 and 170–656 respectively. They stress the model's activity response. Additional cases probe both hemispheres near 30° and 70° and flux bins starting at 140, 160, 180, 190 and 200. These case frequencies do not estimate the occurrence of extreme weather.

For the 1,000 hourly profiles, Python and `Ap60History::from_hourly` independently pack the same 24 measurements. The five individual entries must match exactly. The five averages allow a relative difference of 24 times double-precision machine epsilon for rounding during summation. Fortran and the legacy C++ API consume the Python values recorded in `research.csv`. The typed C++ API uses the builder's result.

For every row, the C++ driver checks each of the ten fields from scalar, batch and profile evaluation against the legacy API using exact numeric equality. Profiles are prepared at 400 km before sampling the requested altitude, including the MCM transition. The operational driver verifies the public uncertainty result against the raw estimate, then compares that estimate with Fortran.

## Reading results

Each invocation replaces the reports in its output directory. Use separate paths for different compilers.

- `metadata.json` records successful completion with `passed: true`, the case counts, compiler versions and options, platform, seed, tolerance and file digests. A build or execution failure leaves the run marked incomplete. Disregard any older CSVs in that directory.
- `summary.csv` reports the median, nearest-rank 95th percentile and maximum relative differences, maximum absolute difference, failure count and worst relative case ID per field and group.
- `mcm.csv`, `plain.csv` and `research.csv` record model inputs and the Fortran and C++ output columns. Look up the zero-based case ID within the corresponding file. The research CSV records the ten packed ap60 entries. The deterministic case generator recreates the underlying hourly series. Densities are in g/cm³. The legacy `mean_mol_mass_g` name denotes the mean mass relative to the model hydrogen mass.

The gate requires `abs(cpp - fortran) / abs(fortran) <= 1e-5` for every nonzero reference. A zero reference requires an exact zero. There is no absolute floor for trace species. This covers ten fields plus operational sigma, totaling 132,844 scalar comparisons. Across the local runs below, the maximum observed relative difference in total density was 1.75e−6 or less. The largest across all fields was 4.29e−6 for molecular oxygen. Validate the tolerance on each additional toolchain.

## Reference preparation

The harness compiles the MCM operational and sigma routines directly. In both standalone files the coefficient reader uses an undefined unit and opens a hardcoded filename. For temporary builds the harness substitutes MCM's equivalent fixed-width reader, which takes the unit opened by the driver. The research procedure declares seven ap60 entries and reads ten. Its longitude routine writes an input-only argument. Temporary declarations permit ten entries and the longitude assignment. The [build script](../validation/parity.py) performs those operations inside a temporary directory and leaves the supplied files untouched.

The [Fortran driver](../validation/driver.F90) initializes the angular constants and converts inputs to radians using the vector generator's single-precision operation order. This affects truncation near integer latitude bins. The call order and shared activity array in dtm5 are preserved. Bounds checking is enabled for GNU Fortran.

## Regenerate the operational fixture separately

```sh
REF_FORTRAN_ROOT=/path/to/mcm tools/generate_operational_vectors_fortran.sh
cmp testdata/operational_vectors.csv build/validation/operational_vectors.csv
```

The generator defaults to a build-directory CSV. Pass one output filename to choose another destination. It checks the declared coefficient records and stages the output until a header and 36 finite records are available. To supply only the two operational reference files, set `REF_OPERATIONAL_F90` and `REF_COEFF_FILE` instead.

The `cmp` command also detects decimal formatting changes. For cross-platform validation, `tools/validate_all.sh` requires matching headers and inputs and allows up to `1e-5` relative difference in generated outputs. Inspect differences before deliberately updating a tracked fixture.

## Local verification on 2026-12-25

The following runs used the same 12,764 inputs and the tables pinned in the manifest. Each C++ build passed all 132,844 field comparisons and the interface consistency checks. GNU Fortran 16.2 ran on macOS arm64. The Ubuntu containers had networking disabled and used saved Fortran outputs after checking every input and case ID.

| C++ toolchain | Architecture | Max relative total density difference | Max relative difference, any field |
|---|---|---:|---:|
| macOS AppleClang 17 | arm64 | 0 | 0 |
| macOS GCC 16.2 | arm64 | 1.56646e−6 | 4.28921e−6 |
| macOS AppleClang 17 | x86-64 | 1.70861e−6 | 4.28921e−6 |
| Ubuntu 24.04 Clang 18.1 and libc++ | x86-64 | 1.74393e−6 | 4.23247e−6 |
| Ubuntu 26.04 GCC 15.2 | arm64 | 1.36343e−6 | 3.71544e−6 |
| Ubuntu 26.04 Clang 21.1 | arm64 | 1.36343e−6 | 3.71544e−6 |

The x86-64 binaries ran under translation on Apple silicon. An initial x86-64 Release run raised `FE_INVALID` when Clang vectorized a research calculation. The default [floating-point flags](numerical_fidelity.md) now preserve exceptions. Both x86-64 builds and the macOS arm64 comparisons above were repeated with those flags. The Ubuntu arm64 rows record the earlier runs before the flag change. Exact agreement in one compiler configuration does not guarantee portable bitwise identity.

On macOS arm64, all 17 coefficient-backed CTests passed in AppleClang Debug, Release, AddressSanitizer, UndefinedBehaviorSanitizer and ThreadSanitizer builds. GCC on macOS and both Linux arm64 compilers passed the Release suite. The macOS and Ubuntu x86-64 shared Release builds each passed 17 tests with both tables. The macOS universal build produced installed and embedded consumers for both architectures.

A clean macOS build without tables passed 15 tests with two explicit skips. A shared macOS package with research disabled passed all 14 applicable tests with the operational table. [GitHub Actions](../.github/workflows/ci.yml) runs the offline jobs, including separate Windows static Debug and shared Release builds. No external coefficients are uploaded for those jobs.
