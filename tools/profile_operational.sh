#!/usr/bin/env bash
## @file profile_operational.sh
# @brief Measure operational throughput on the deterministic synthetic queries.
# @author Watson

set -euo pipefail
exec "$(dirname "$0")/profile.sh" operational
