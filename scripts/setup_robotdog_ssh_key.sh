#!/bin/sh
set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
WORKSPACE_DIR=$(dirname "$SCRIPT_DIR")
KEY_FILE=${HOME}/.ssh/id_ed25519
PUBLIC_KEY=${KEY_FILE}.pub
SSH_CONFIG=$WORKSPACE_DIR/robotdog.ssh.conf

mkdir -p "$(dirname "$KEY_FILE")"
chmod 700 "$(dirname "$KEY_FILE")"

if [ ! -f "$KEY_FILE" ]; then
    ssh-keygen -t ed25519 -f "$KEY_FILE" -C "robotdog-${USER:-user}"
fi

if [ ! -f "$PUBLIC_KEY" ]; then
    echo "Public key not found: $PUBLIC_KEY" >&2
    exit 1
fi

echo "Installing the public key on robotdog. SSH may ask for the current luwu password."
cat "$PUBLIC_KEY" | ssh -F "$SSH_CONFIG" robotdog \
    'umask 077; mkdir -p "$HOME/.ssh"; touch "$HOME/.ssh/authorized_keys"; key=$(cat); grep -qxF "$key" "$HOME/.ssh/authorized_keys" || printf "%s\n" "$key" >> "$HOME/.ssh/authorized_keys"; chmod 700 "$HOME/.ssh"; chmod 600 "$HOME/.ssh/authorized_keys"'

echo "Public key installed. Try: ./scripts/connect_robotdog.sh"
