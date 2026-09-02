#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
RULE_SOURCE="${WORKSPACE_ROOT}/config/udev/99-dynamixel.rules"
RULE_DEST="/etc/udev/rules.d/99-dynamixel.rules"

if [[ ! -f "${RULE_SOURCE}" ]]; then
  echo "Rule file not found: ${RULE_SOURCE}" >&2
  exit 1
fi

sudo install -m 0644 "${RULE_SOURCE}" "${RULE_DEST}"
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "Installed ${RULE_DEST}"
echo "Unplug and reconnect U2D2, then check: ls -l /dev/ttyU2D2"
