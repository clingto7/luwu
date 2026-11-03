#!/bin/sh
set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
ROOT=$(dirname "$SCRIPT_DIR")
DEST=/home/pi/robotdog-breezyslam

test -f "$ROOT/third_party/BreezySLAM/python/setup.py"
tar -C "$ROOT/third_party/BreezySLAM" -cf - . |
  ssh -T -F "$ROOT/robotdog.ssh.conf" robotdog \
    "mkdir -p '$DEST' && tar -C '$DEST' -xf - && cd '$DEST/python' && python3 setup.py build_ext --inplace"

ssh -T -F "$ROOT/robotdog.ssh.conf" robotdog \
  "PYTHONPATH='$DEST/python' python3 -c 'import breezyslam; print(breezyslam.__file__)'"
