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
[ -f "$HERE/fetch-rknn-runtime.sh" ] && { install -d /opt/orion/share; install -m 755 "$HERE/fetch-rknn-runtime.sh" /opt/orion/share/; }
install -m 644 "$HERE/orion.service" /etc/systemd/system/orion.service

# CPU governor: hold all cores at max frequency (latency matters more than power on a robot).
cat > /etc/systemd/system/orion-performance.service <<'U'
[Unit]
Description=Orion: performance CPU governor
[Service]
Type=oneshot
ExecStart=/bin/sh -c 'for g in /sys/devices/system/cpu/cpufreq/policy*/scaling_governor /sys/class/devfreq/*npu*/governor; do [ -e "$g" ] && echo performance > "$g" || true; done'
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

# Object detection: Rockchip's NPU runtime library. The release carries it (lib/, with Rockchip's
# licence text). A release built with ORION_BUNDLE_RKNN_RUNTIME=0 does not: then it is downloaded
# from Rockchip's repository unless the system already has one (the vendor images often do). That
# is not fatal without a network: everything else works, and the dashboard says what is missing
# (ORION_FETCH_RKNN_RUNTIME=0 skips the download).
install -d /opt/orion/lib
if [ -f "$HERE/lib/librknnrt.so" ]; then
  install -m 644 "$HERE/lib/librknnrt.so" /opt/orion/lib/librknnrt.so
  [ -f "$HERE/lib/librknnrt.LICENSE.txt" ] && install -m 644 "$HERE/lib/librknnrt.LICENSE.txt" /opt/orion/lib/
elif [ "${ORION_FETCH_RKNN_RUNTIME:-1}" != 0 ] && [ -x /opt/orion/share/fetch-rknn-runtime.sh ]; then
  have=""
  for d in /opt/orion/lib /usr/lib /usr/lib/aarch64-linux-gnu /usr/local/lib /lib; do
    [ -f "$d/librknnrt.so" ] && { have="$d/librknnrt.so"; break; }
  done
  if [ -n "$have" ]; then
    echo "NPU runtime: using $have"
  else
    echo "downloading the NPU runtime library (object detection)..."
    /opt/orion/share/fetch-rknn-runtime.sh /opt/orion/lib ||
      echo "note: could not download librknnrt.so (no network?). Object detection stays off until: sudo /opt/orion/share/fetch-rknn-runtime.sh"
  fi
fi

# ffmpeg: optional, for "Convert to MP4" on the Recordings page. Not fatal without a network.
if ! command -v ffmpeg >/dev/null 2>&1 && command -v apt-get >/dev/null 2>&1; then
  echo "installing ffmpeg (MP4 export of recordings)..."
  apt-get install -y -q --no-install-recommends ffmpeg >/dev/null 2>&1 ||
    echo "note: could not install ffmpeg (no network?). MP4 export stays off until: sudo apt install ffmpeg"
fi

systemctl daemon-reload
systemctl enable --now orion-performance.service orion.service
sleep 1
systemctl --no-pager --lines=5 status orion || true
IP=$(hostname -I 2>/dev/null | awk '{print $1}')
echo
echo "Orion Vision installed. Dashboard: http://${IP:-<pi-address>}:5800"
