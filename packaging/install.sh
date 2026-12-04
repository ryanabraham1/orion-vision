#!/usr/bin/env bash
# Installs Orion Vision on an Orange Pi 5 (run on the Pi, from the unpacked release directory):
#   sudo ./install.sh
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
HERE="$(cd "$(dirname "$0")" && pwd)"

systemctl stop orion 2>/dev/null || true
install -d /opt/orion/bin /var/lib/orion
install -m 755 "$HERE"/bin/* /opt/orion/bin/
[ -d "$HERE/share" ] && { install -d /opt/orion/share; cp -r "$HERE/share/." /opt/orion/share/; }
install -m 644 "$HERE/orion.service" /etc/systemd/system/orion.service

# CPU governor: hold all cores at max frequency (latency matters more than power on a robot).
cat > /etc/systemd/system/orion-performance.service <<'U'
[Unit]
Description=Orion: performance CPU governor
[Service]
Type=oneshot
ExecStart=/bin/sh -c 'for g in /sys/devices/system/cpu/cpufreq/policy*/scaling_governor; do echo performance > "$g" || true; done'
RemainAfterExit=yes
[Install]
WantedBy=multi-user.target
U

# USB: no autosuspend for cameras; UVC cameras readable without root.
cat > /etc/udev/rules.d/99-orion.rules <<'U'
SUBSYSTEM=="video4linux", MODE="0666"
ACTION=="add", SUBSYSTEM=="usb", ATTR{bInterfaceClass}=="0e", TEST=="../power/control", ATTR{../power/control}="on"
U
udevadm control --reload-rules || true

systemctl daemon-reload
systemctl enable --now orion-performance.service orion.service
sleep 1
systemctl --no-pager --lines=5 status orion || true
IP=$(hostname -I 2>/dev/null | awk '{print $1}')
echo
echo "Orion Vision installed. Dashboard: http://${IP:-<pi-address>}:5800"
