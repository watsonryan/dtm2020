#!/usr/bin/env bash
## @file profile.sh
# @brief Build and run one synthetic throughput benchmark with the host profile preset.
# @author Watson

set -euo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in
  operational|research) model="$1" ;;
  *) echo "Usage: tools/profile.sh operational|research" >&2; exit 2 ;;
esac
case "$(uname -s)" in
  Darwin) preset=macos-profile ;;
  Linux) preset=linux-profile ;;
  MINGW*|MSYS*|CYGWIN*) preset=windows-profile ;;
  *) echo "Unsupported host, use the benchmark target directly" >&2; exit 1 ;;
esac
target="dtm2020_${model}_perf_benchmark"
cmake --preset "$preset"
cmake --build --preset "$preset" --target "$target" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
exec "./build/$preset/tests/$target"
