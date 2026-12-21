#!/usr/bin/env bash
# Installs Orion Vision on an Orange Pi 5 (run on the Pi, from the unpacked release directory):
#   sudo ./install.sh
# Also run by orion-update (dashboard updates) with ORION_UPDATE=1: then nothing is downloaded.
set -euo pipefail
R="${ORION_ROOT:-}"   # tests: another root directory
[ "$(id -u)" = 0 ] || [ -n "$R" ] || { echo "run with sudo"; exit 1; }
HERE="$(cd "$(dirname "$0")" && pwd)"

# Before anything is stopped or replaced: does this release run here at all?
"$HERE/bin/oriond" --version || { echo "this release does not run on this system (wrong processor type?)"; exit 1; }

# Copies next to the target, then renames: a power cut leaves the old file or the new one, never
# half of one.
put() {   # mode source target-directory
  local t="$3/$(basename "$2")"
  install -m "$1" "$2" "$t.new"
  sync "$t.new"
  mv -f "$t.new" "$t"
}

systemctl stop orion 2>/dev/null || true
install -d "$R/opt/orion/bin" "$R/opt/orion/share" "$R/var/lib/orion" "$R/etc/systemd/system" "$R/etc/udev/rules.d"
for f in "$HERE"/bin/*; do put 755 "$f" "$R/opt/orion/bin"; done
if [ -d "$HERE/share" ]; then cp -r "$HERE/share/." "$R/opt/orion/share/"; fi
for f in fetch-rknn-runtime.sh orion-update orion-set-ip; do
  if [ -f "$HERE/$f" ]; then put 755 "$HERE/$f" "$R/opt/orion/share"; fi
done
# orion-set-ip belongs to the SD-card image, where networkd and netplan are set up for it.
if [ -f "$HERE/orion-set-ip" ] && [ -f "$R/usr/local/sbin/orion-set-ip" ]; then put 755 "$HERE/orion-set-ip" "$R/usr/local/sbin"; fi
put 644 "$HERE/orion.service" "$R/etc/systemd/system"

# CPU governor: hold all cores at max frequency (latency matters more than power on a robot).
cat > "$R/etc/systemd/system/orion-performance.service" <<'U'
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
cat > "$R/etc/udev/rules.d/99-orion.rules" <<'U'
SUBSYSTEM=="video4linux", MODE="0666"
ACTION=="add", SUBSYSTEM=="usb", ATTR{bInterfaceClass}=="0e", TEST=="../power/control", ATTR{../power/control}="on"
U
[ -n "$R" ] || udevadm control --reload-rules || true

# Object detection: Rockchip's NPU runtime library. The release carries it (lib/, with Rockchip's
# licence text). A release built with ORION_BUNDLE_RKNN_RUNTIME=0 does not: then it is downloaded
# from Rockchip's repository unless the system already has one (the vendor images often do). That
# is not fatal without a network: everything else works, and the dashboard says what is missing
# (ORION_FETCH_RKNN_RUNTIME=0 skips the download).
install -d "$R/opt/orion/lib"
if [ -f "$HERE/lib/librknnrt.so" ]; then
  put 644 "$HERE/lib/librknnrt.so" "$R/opt/orion/lib"
  if [ -f "$HERE/lib/librknnrt.LICENSE.txt" ]; then put 644 "$HERE/lib/librknnrt.LICENSE.txt" "$R/opt/orion/lib"; fi
elif [ -z "${ORION_UPDATE:-}" ] && [ "${ORION_FETCH_RKNN_RUNTIME:-1}" != 0 ] && [ -x /opt/orion/share/fetch-rknn-runtime.sh ]; then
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
if [ -z "${ORION_UPDATE:-}" ] && ! command -v ffmpeg >/dev/null 2>&1 && command -v apt-get >/dev/null 2>&1; then
  echo "installing ffmpeg (MP4 export of recordings)..."
  apt-get install -y -q --no-install-recommends ffmpeg >/dev/null 2>&1 ||
    echo "note: could not install ffmpeg (no network?). MP4 export stays off until: sudo apt install ffmpeg"
fi

systemctl daemon-reload
systemctl enable --now orion-performance.service orion.service
[ -z "${ORION_UPDATE:-}" ] || exit 0
sleep 1
systemctl --no-pager --lines=5 status orion || true
IP=$(hostname -I 2>/dev/null | awk '{print $1}')
echo
echo "Orion Vision installed. Dashboard: http://${IP:-<pi-address>}:5800"
