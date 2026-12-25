#!/usr/bin/env bash
## @file validate_all.sh
# @brief Run host tests and sanitizers, optionally including the full Fortran comparison.
# @author Watson

set -euo pipefail

# A normal run requires only the C++ toolchain. Supplying the external reference
# root requests the full coefficient-backed checks and Fortran comparison.
root="$(cd "$(dirname "$0")/.." && pwd)"
case "$(uname -s)" in
  Darwin) platform=macos ;;
  Linux) platform=linux ;;
  MINGW*|MSYS*|CYGWIN*) platform=windows ;;
  *) echo "Unsupported host, use CMake and CTest directly" >&2; exit 1 ;;
esac

if [[ -n "${REF_FORTRAN_ROOT:-}" ]]; then
  REF_FORTRAN_ROOT="$(cd "$REF_FORTRAN_ROOT" && pwd)"
  export REF_FORTRAN_ROOT
fi
cd "$root"
configs=(debug release asan)
if [[ "$platform" != windows ]]; then configs+=(ubsan); fi
for config in "${configs[@]}"; do
  preset="$platform-$config"
  build="$root/build/validation/$preset"
  args=(-DBUILD_TESTING=ON -DDTM2020_BUILD_CLI=ON -DDTM2020_INSTALL=ON)
  if [[ -n "${REF_FORTRAN_ROOT:-}" ]]; then
    args+=(-DDTM2020_REQUIRE_REFERENCE_DATA=ON
           "-DDTM2020_OPERATIONAL_COEFF_FILE=$REF_FORTRAN_ROOT/data/DTM_2020_F107_Kp.dat"
           "-DDTM2020_RESEARCH_COEFF_FILE=$REF_FORTRAN_ROOT/data/DTM_2020_F30_ap60.dat")
  else
    args+=(-DDTM2020_REQUIRE_REFERENCE_DATA=OFF
           -DDTM2020_OPERATIONAL_COEFF_FILE= -DDTM2020_RESEARCH_COEFF_FILE=)
  fi
  cmake --preset "$preset" -B "$build" "${args[@]}"
  cmake --build "$build" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
  ctest --test-dir "$build" --output-on-failure --no-tests=error
done

if [[ -n "${REF_FORTRAN_ROOT:-}" ]]; then
  python3 -B -m unittest discover -s validation
  python3 -B validation/parity.py --mcm "$REF_FORTRAN_ROOT" --output build/validation/parity
  tools/generate_operational_vectors_fortran.sh build/validation/operational_vectors.csv
  python3 -B validation/check_vectors.py testdata/operational_vectors.csv build/validation/operational_vectors.csv
else
  echo "External Fortran validation omitted. Set REF_FORTRAN_ROOT to require it."
fi
