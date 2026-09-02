#!/usr/bin/env bash
set -u

status=0
check_path() {
  local label="$1"
  local path="$2"
  if [[ -e "$path" ]]; then
    echo "[OK]   ${label}: ${path}"
  else
    echo "[MISS] ${label}: ${path}"
    status=1
  fi
}

echo "Architecture: $(uname -m)"
echo "User groups : $(id -nG)"
command -v ros2 >/dev/null 2>&1 && echo "[OK]   ros2: $(command -v ros2)" || { echo "[MISS] ros2"; status=1; }
command -v MicroXRCEAgent >/dev/null 2>&1 && echo "[OK]   MicroXRCEAgent: $(command -v MicroXRCEAgent)" || { echo "[MISS] MicroXRCEAgent"; status=1; }
check_path "U2D2" "/dev/ttyU2D2"

if [[ -e /dev/ttyPX4 ]]; then
  check_path "PX4 serial" "/dev/ttyPX4"
elif [[ -e /dev/serial0 ]]; then
  check_path "PX4 serial" "/dev/serial0"
elif [[ -e /dev/ttyAMA0 ]]; then
  check_path "PX4 serial" "/dev/ttyAMA0"
else
  echo "[MISS] PX4 serial: /dev/ttyPX4, /dev/serial0, or /dev/ttyAMA0"
  status=1
fi

if id -nG | grep -qw dialout; then
  echo "[OK]   dialout group"
else
  echo "[MISS] dialout group (run: sudo usermod -aG dialout \"$USER\")"
  status=1
fi

exit "$status"
