#!/bin/bash
set -euo pipefail

# Cargo uses separate output directories for replays, the consumer and ARM64.
# Fetch once before compiling. Each build checks the pinned SHA-256 in src/build/main.rs.
wasm="$RUNNER_TEMP/polytrack_physics.wasm"
curl --fail --silent --show-error --proto '=https' \
  --retry 4 --retry-all-errors --retry-max-time 90 \
  --connect-timeout 10 --max-time 30 --max-filesize 524288 \
  --output "$wasm" https://app-polytrack.kodub.com/0.6.3/polytrack_physics.wasm
echo "POLYSIM_WASM=$wasm" >> "$GITHUB_ENV"
