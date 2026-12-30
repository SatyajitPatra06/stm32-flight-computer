#!/usr/bin/env bash
# Regenerate the C pack/unpack code from fc_bus.dbc. The output is committed;
# tests/board/test_offline.py fails if it drifts from the DBC.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
PY="${PYTHON:-$HERE/../.venv/bin/python}"
"$PY" -m cantools generate_c_source --use-float --use-round \
  -o "$HERE/../firmware/common/generated" "$HERE/fc_bus.dbc"
