# Contributing

Start with the [offline build](README.md#build-and-test-offline). All library code uses C++23 and the standard library. Keep tests, the CLI, benchmarks and optional Fortran validation separate from installed library dependencies. Use the repository's `.clang-format` for changed C++ code.

## Local checks

```sh
tools/validate_all.sh
python3 -B -m unittest discover -s validation
tools/validate_package_install.sh
```

The first script runs Debug, Release, AddressSanitizer and, on Unix, UndefinedBehaviorSanitizer builds in `build/validation`. The second tests the validation harness offline. The last checks a relocated consumer and installs a local package in `build/package-install`. Set `DTM2020_INSTALL_PREFIX` to choose a different destination. Presets require Ninja and an initialized compiler environment. Use `cmake --list-presets` to find host configurations.

For concurrent code run the host's ThreadSanitizer preset where supported, for example on macOS.

```sh
cmake --preset macos-tsan
cmake --build --preset macos-tsan --parallel
ctest --preset macos-tsan --output-on-failure
```

## Documentation

Follow the header convention in `include/dtm2020/model.hpp`. Begin each source with
`@file` and the basename, a one-sentence `@brief` and an `@author` line identifying
the author. Retain existing Watson attribution. Place script headers after the shebang.
Use `@param`, `@tparam` and `@return` where applicable. Describe units, valid ranges,
error conditions and lifetimes at the declaration. Explain numerical choices near the
implementation without duplicating the public contract.

Run `cmake -P cmake/check_documentation.cmake` from the repository root to reproduce the
CI check. This verifies file headers, runs Doxygen with warnings treated as errors and
writes `build/doxygen/html/index.html`. The CMake `docs` target runs both steps and
places the reference in the selected build tree. For a standalone Doxygen run, create
the `build` directory first, then run `doxygen Doxyfile`.

## Changes to numerical behavior

1. Add a reproducer, ideally a small synthetic case that runs without licensed data.
2. Preserve operation order and the model's single-precision conventions unless the change deliberately corrects a discrepancy. Explain the reference version and affected inputs.
3. With an authorized MCM checkout, run `REF_FORTRAN_ROOT=/path/to/mcm tools/validate_all.sh`. Inspect per-field errors and the worst cases as described in [validation](docs/validation.md). Review each fixture or tolerance change independently.
4. For performance work, record compiler, build flags, hardware, inputs and timing variation. Check [scalar, batch and profile workloads](docs/perf_baseline.md) for equal results.

## Before release

- Check clean builds with research enabled and disabled, both static and shared where supported. Validate the installed consumer and CLI. Confirm the platform CI matrix actually ran.
- Require matching coefficient files and zero skips in the reference run. Retain the manifest, compiler versions, reports and worst-case inputs with the internal review evidence.
- Document input, unit, return-type and numerical changes in the change log. Test downstream weather and unit conventions separately.
- Resolve [upstream permissions](docs/licensing.md) before distributing source, binaries, fixtures or tables. Keep external data and the reference source tree out of version control.
