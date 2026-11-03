#!/bin/sh
set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
WORKSPACE_DIR=$(dirname "$SCRIPT_DIR")

exec ssh -F "$WORKSPACE_DIR/robotdog.ssh.conf" robotdog "$@"
