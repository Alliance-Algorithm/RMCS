#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PORT="${1:-8765}"
exec python3 "${SCRIPT_DIR}/server.py" --host 127.0.0.1 --port "${PORT}"
