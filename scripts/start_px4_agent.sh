#!/usr/bin/env bash
set -euo pipefail

PX4_DEVICE="${1:-/dev/ttyPX4}"
PX4_BAUDRATE="${2:-921600}"

if ! command -v MicroXRCEAgent >/dev/null 2>&1; then
  echo "MicroXRCEAgent is not installed or not in PATH." >&2
  exit 1
fi

if [[ ! -e "${PX4_DEVICE}" ]]; then
  echo "PX4 serial device does not exist: ${PX4_DEVICE}" >&2
  echo "Examples: /dev/ttyPX4, /dev/serial0, /dev/ttyAMA0" >&2
  exit 1
fi

exec MicroXRCEAgent serial --dev "${PX4_DEVICE}" -b "${PX4_BAUDRATE}"
