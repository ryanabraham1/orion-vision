#!/usr/bin/env bash
# Installs Hyperion Vision on an Orange Pi 5 (run on the Pi, from the unpacked release directory):
#   sudo ./install.sh
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
HERE="$(cd "$(dirname "$0")" && pwd)"

systemctl stop hyperion 2>/dev/null || true
install -d /opt/hyperion/bin /var/lib/hyperion
install -m 755 "$HERE"/bin/* /opt/hyperion/bin/
[ -d "$HERE/share" ] && { install -d /opt/hyperion/share; cp -r "$HERE/share/." /opt/hyperion/share/; }
install -m 644 "$HERE/hyperion.service" /etc/systemd/system/hyperion.service

# CPU governor: hold all cores at max frequency (latency matters more than power on a robot).
cat > /etc/systemd/system/hyperion-performance.service <<'U'
[Unit]
Description=Hyperion: performance CPU governor
[Service]
Type=oneshot
ExecStart=/bin/sh -c 'for g in /sys/devices/system/cpu/cpufreq/policy*/scaling_governor; do echo performance > "$g" || true; done'
RemainAfterExit=yes
[Install]
WantedBy=multi-user.target
U

# USB: no autosuspend for cameras; UVC cameras readable without root.
cat > /etc/udev/rules.d/99-hyperion.rules <<'U'
SUBSYSTEM=="video4linux", MODE="0666"
ACTION=="add", SUBSYSTEM=="usb", ATTR{bInterfaceClass}=="0e", TEST=="../power/control", ATTR{../power/control}="on"
U
udevadm control --reload-rules || true

systemctl daemon-reload
systemctl enable --now hyperion-performance.service hyperion.service
sleep 1
systemctl --no-pager --lines=5 status hyperion || true
IP=$(hostname -I 2>/dev/null | awk '{print $1}')
echo
echo "Hyperion Vision installed. Dashboard: http://${IP:-<pi-address>}:5800"
