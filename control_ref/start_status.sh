#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

sudo python3 "$SCRIPT_DIR/headless_control.py" setup-can
exec python3 "$SCRIPT_DIR/headless_control.py" status
