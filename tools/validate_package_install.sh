#!/usr/bin/env bash
## @file validate_package_install.sh
# @brief Check the relocated package and install a local copy for downstream consumers.
# @author Watson

set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
if [[ -n "${DTM2020_RELEASE_PRESET:-}" ]]; then
  preset="$DTM2020_RELEASE_PRESET"
else
  case "$(uname -s)" in
    Darwin) preset=macos-release ;;
    Linux) preset=linux-release ;;
    MINGW*|MSYS*|CYGWIN*) preset=windows-release ;;
    *) echo "Set DTM2020_RELEASE_PRESET for this host" >&2; exit 1 ;;
  esac
fi
prefix="${DTM2020_INSTALL_PREFIX:-$root/build/package-install}"
if [[ "$prefix" != /* ]]; then prefix="$PWD/$prefix"; fi
cd "$root"
build="$root/build/validation/package-$preset"
cmake --preset "$preset" -B "$build" -DDTM2020_INSTALL=ON -DDTM2020_BUILD_TESTS=ON -DBUILD_TESTING=ON
cmake --build "$build" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
ctest --test-dir "$build" -R '^dtm2020_package_install_smoke$' --output-on-failure --no-tests=error
cmake --install "$build" --prefix "$prefix"
echo "Installed the tested package in $prefix"
