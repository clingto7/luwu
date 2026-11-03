#!/bin/sh
set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
WORKSPACE_DIR=$(dirname "$SCRIPT_DIR")

exec ssh -F "$WORKSPACE_DIR/robotdog.ssh.conf" robotdog 'sh -s' <<'REMOTE'
set -u

section() { printf '\n===== %s =====\n' "$1"; }

section 'Identity and OS'
hostname
id
uname -a
if [ -r /etc/os-release ]; then cat /etc/os-release; fi
uptime

section 'CPU, memory, and disk'
if command -v lscpu >/dev/null 2>&1; then lscpu | sed -n '1,18p'; fi
if command -v free >/dev/null 2>&1; then free -h; fi
df -h /

section 'Network addresses'
ip -brief address 2>/dev/null || hostname -I

section 'Python interpreters and course libraries'
for py in python3 python /home/luwu/RaspberryPi-CM5/xgovenv/bin/python /home/pi/RaspberryPi-CM5/xgovenv/bin/python; do
    if command -v "$py" >/dev/null 2>&1 || [ -x "$py" ]; then
        printf '\n-- %s --\n' "$py"
        "$py" --version 2>&1 || true
        "$py" -c 'import importlib.util as u; print(" ".join(f"{m}={bool(u.find_spec(m))}" for m in ("xgolib", "serial", "cv2", "rplidar", "ydlidar", "rclpy")))' 2>&1 || true
    fi
done

section 'Serial and USB devices'
for path in /dev/ttyAMA* /dev/ttyUSB* /dev/ttyACM* /dev/serial*; do
    [ -e "$path" ] && ls -l "$path"
done
if command -v lsusb >/dev/null 2>&1; then lsusb; fi

section 'Likely course and lidar files under home directories'
for home in /home/luwu /home/pi; do
    [ -d "$home" ] || continue
    printf '\n-- %s --\n' "$home"
    find "$home" -maxdepth 4 -type f \( -iname '*lidar*' -o -iname '*slam*' -o -iname '*xgo*' \) -print 2>/dev/null | head -100
done
REMOTE
