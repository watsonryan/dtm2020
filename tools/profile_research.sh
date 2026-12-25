#!/usr/bin/env bash
## @file profile_research.sh
# @brief Measure research throughput on the deterministic synthetic queries.
# @author Watson

set -euo pipefail
exec "$(dirname "$0")/profile.sh" research
