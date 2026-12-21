#!/usr/bin/env bash
# Orion Vision image customization.
#
# Turns a stock Armbian/Debian arm64 install (Orange Pi 5 family) into an Orion Vision coprocessor:
# installs the release tarball (via the release's own install.sh), the few packages we need, FRC-friendly
# networking, a default user, SD-card friendly storage settings and a quiet service set.
#
# Runs as root. Two ways to use it:
#   * inside the image chroot (CI):  customize.sh --tarball T.tar.gz --generalize ...
#   * by hand on an existing install: sudo ./customize.sh --tarball orion-vision-vX-linux-arm64.tar.gz
#     (idempotent; without --generalize it never touches SSH host keys or the machine-id)
#
# Options:
#   --tarball FILE | --release-dir DIR   the Orion release to install (one is required)
#   --image-version V   recorded in /etc/orion-image-release (default: release VERSION)
#   --board ID --base-image NAME --base-sha256 H --git-sha SHA --build-date ISO8601   (release metadata)
#   --hostname NAME     default: orion
#   --user NAME --password PW   default login: orion / orion
#   --generalize        image build mode: remove SSH host keys, machine-id, logs, caches, apt lists
#   --with-rknn-runtime image build mode, only for a release tarball built without Rockchip's NPU
#                       runtime library (ORION_BUNDLE_RKNN_RUNTIME=0): download it into the image.
#                       A normal release carries the library, and so does every image made from it.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARBALL=""; RELDIR=""; IMAGE_VERSION=""; BOARD="unknown"; BASE_IMAGE="unknown"; BASE_SHA="unknown"
GIT_SHA="unknown"; BUILD_DATE=""; HOSTNAME_NEW="orion"; USER_NEW="orion"; PASS_NEW="orion"; GENERALIZE=0
WITH_RKNN=0

while [ $# -gt 0 ]; do
  case "$1" in
    --tarball) TARBALL="$2"; shift ;;
    --release-dir) RELDIR="$2"; shift ;;
    --image-version) IMAGE_VERSION="$2"; shift ;;
    --board) BOARD="$2"; shift ;;
    --base-image) BASE_IMAGE="$2"; shift ;;
    --base-sha256) BASE_SHA="$2"; shift ;;
    --git-sha) GIT_SHA="$2"; shift ;;
    --build-date) BUILD_DATE="$2"; shift ;;
    --hostname) HOSTNAME_NEW="$2"; shift ;;
    --user) USER_NEW="$2"; shift ;;
    --password) PASS_NEW="$2"; shift ;;
    --generalize) GENERALIZE=1 ;;
    --with-rknn-runtime) WITH_RKNN=1 ;;
    -h|--help) sed -n '2,25p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "customize.sh: unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
[ "$(id -u)" = 0 ] || { echo "customize.sh: run as root" >&2; exit 1; }
[ -n "$TARBALL$RELDIR" ] || { echo "customize.sh: --tarball or --release-dir is required" >&2; exit 2; }
[ -n "$BUILD_DATE" ] || BUILD_DATE="$(date -u +%Y-%m-%dT%H:%M:%SZ)"

log() { printf '\n==> %s\n' "$*"; }

# Offline = no running systemd (image chroot). Then units are enabled via symlinks only.
OFFLINE=0; [ -d /run/systemd/system ] || OFFLINE=1
[ "$OFFLINE" = 1 ] && log "no running systemd: configuring offline (chroot mode)"

SCRATCH="$(mktemp -d /tmp/orion-customize.XXXXXX)"
SHIM=""; POLICY_CREATED=0
cleanup() {
  [ -n "$SHIM" ] && rm -rf "$SHIM"
  [ "$POLICY_CREATED" = 1 ] && rm -f /usr/sbin/policy-rc.d
  rm -rf "$SCRATCH"
}
trap cleanup EXIT

export DEBIAN_FRONTEND=noninteractive
APT=(apt-get -y -q -o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold --no-install-recommends)

# ---------------------------------------------------------------------------------------------
log "1/9 locate the Orion release"
if [ -n "$TARBALL" ]; then
  [ -f "$TARBALL" ] || { echo "no such file: $TARBALL" >&2; exit 1; }
  tar -xzf "$TARBALL" -C "$SCRATCH"
  RELDIR="$(dirname "$(find "$SCRATCH" -maxdepth 2 -name install.sh | head -1)")"
fi
[ -f "$RELDIR/install.sh" ] && [ -d "$RELDIR/bin" ] || { echo "not an Orion release dir: $RELDIR" >&2; exit 1; }
ORION_VERSION="$(tr -d '[:space:]' < "$RELDIR/VERSION" 2>/dev/null || echo unknown)"
[ -n "$IMAGE_VERSION" ] || IMAGE_VERSION="$ORION_VERSION"
echo "Orion release: $ORION_VERSION (from $RELDIR)"

# ---------------------------------------------------------------------------------------------
log "2/9 packages"
if [ "$OFFLINE" = 1 ]; then
  # Packages must not try to start services inside the chroot.
  if [ ! -e /usr/sbin/policy-rc.d ]; then
    printf '#!/bin/sh\nexit 101\n' > /usr/sbin/policy-rc.d; chmod 755 /usr/sbin/policy-rc.d; POLICY_CREATED=1
  fi
fi
for i in 1 2 3; do apt-get -q update && break || { echo "apt update failed (try $i)"; sleep 5; }; done
# v4l-utils: camera diagnostics (v4l2-ctl). avahi-daemon/libnss-mdns: orion.local. ffmpeg: MP4 export of
# recordings (dashboard "Convert to MP4"; oriond runs it as a separate process). Everything else is in the base.
"${APT[@]}" install v4l-utils avahi-daemon libnss-mdns openssh-server sudo rfkill iproute2 netplan.io ffmpeg

# Packages we do not want on a robot coprocessor, if the base image has them.
for p in unattended-upgrades snapd cloud-init lxd-installer lxd-agent-loader modemmanager; do
  if dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q 'install ok installed'; then
    log "removing $p"; "${APT[@]}" purge "$p"
  fi
done
"${APT[@]}" autoremove --purge || true

# ---------------------------------------------------------------------------------------------
log "3/9 install Orion (release install.sh)"
# Rockchip's runtime library comes with the release tarball. For a tarball built without it, an
# image that is handed out only gets it when asked to (--with-rknn-runtime).
RKNN_FETCH=1
[ "$GENERALIZE" = 1 ] && [ "$WITH_RKNN" = 0 ] && RKNN_FETCH=0
if [ "$OFFLINE" = 1 ]; then
  # install.sh was written for a live system: it stops/enables/starts units and reloads udev.
  # In a chroot there is no systemd to talk to, so run it with shims that turn those into
  # "enable only" / no-ops. install.sh itself stays unmodified.
  SHIM="$(mktemp -d /run/orion-shim.XXXXXX)"
  cat > "$SHIM/systemctl" <<'SH'
#!/bin/sh
verb=""; args=""
for a in "$@"; do
  case "$a" in
    --now) continue ;;
    -*) ;;
    *) [ -z "$verb" ] && verb="$a" ;;
  esac
  args="$args $a"
done
case "$verb" in
  daemon-reload|stop|start|restart|status|reset-failed|is-active|try-restart|reload) exit 0 ;;
esac
# shellcheck disable=SC2086
exec /usr/bin/systemctl $args
SH
  printf '#!/bin/sh\nexit 0\n' > "$SHIM/udevadm"
  chmod +x "$SHIM/systemctl" "$SHIM/udevadm"
  PATH="$SHIM:$PATH" ORION_FETCH_RKNN_RUNTIME="$RKNN_FETCH" bash "$RELDIR/install.sh"
else
  ORION_FETCH_RKNN_RUNTIME="$RKNN_FETCH" bash "$RELDIR/install.sh"
fi
[ -x /opt/orion/bin/oriond ] || { echo "install.sh did not produce /opt/orion/bin/oriond" >&2; exit 1; }
install -d /var/lib/orion

# Make sure the governor is applied after Armbian's own hardware tuning and cpufrequtils.
install -d /etc/systemd/system/orion-performance.service.d
cat > /etc/systemd/system/orion-performance.service.d/10-orion-image.conf <<'U'
[Unit]
After=cpufrequtils.service armbian-hardware-optimize.service
U
if [ -f /etc/default/cpufrequtils ]; then
  sed -i 's/^GOVERNOR=.*/GOVERNOR=performance/' /etc/default/cpufrequtils
fi
systemctl enable orion.service orion-performance.service

# ---------------------------------------------------------------------------------------------
log "4/9 users, SSH, hostname"
if ! id "$USER_NEW" >/dev/null 2>&1; then
  useradd -m -s /bin/bash -c "Orion Vision" "$USER_NEW"
fi
for g in sudo video plugdev dialout; do
  getent group "$g" >/dev/null && usermod -aG "$g" "$USER_NEW"
done
echo "$USER_NEW:$PASS_NEW" | chpasswd
passwd -l root >/dev/null            # root has no password; use sudo from $USER_NEW
rm -f /root/.not_logged_in_yet       # Armbian's interactive first-login wizard would block/override users
# passwordless sudo must be off
if grep -rqs 'NOPASSWD' /etc/sudoers /etc/sudoers.d 2>/dev/null; then
  sed -i 's/NOPASSWD: *//' /etc/sudoers.d/* 2>/dev/null || true
  sed -i '/^[^#].*NOPASSWD/s/NOPASSWD: *//' /etc/sudoers
fi
install -d /etc/ssh/sshd_config.d
cat > /etc/ssh/sshd_config.d/10-orion.conf <<'C'
# Orion Vision image
PermitRootLogin no
PasswordAuthentication yes
PubkeyAuthentication yes
X11Forwarding no
UseDNS no
C
# Host keys are removed when the image is generalized (step 9). Do not rely on a separate
# first-boot unit to recreate them before sshd starts: on the first real Orange Pi 5 boot SSH
# never came up (port 22 refused) while everything else ran. Generate any missing keys right
# before sshd's own config test, every start (ssh-keygen -A only creates what is missing), and
# never let systemd give up on sshd: it is the only way into a headless coprocessor.
install -d /etc/systemd/system/ssh.service.d
cat > /etc/systemd/system/ssh.service.d/10-orion-hostkeys.conf <<'C'
# Orion Vision image: SSH must always come up on a headless device.
[Unit]
StartLimitIntervalSec=0

[Service]
ExecStartPre=
ExecStartPre=/usr/bin/ssh-keygen -A
ExecStartPre=/usr/sbin/sshd -t
Restart=always
RestartSec=5
C
systemctl enable ssh.service
systemctl set-default multi-user.target    # headless: never start a graphical target
echo "$HOSTNAME_NEW" > /etc/hostname
cat > /etc/hosts <<H
127.0.0.1   localhost
127.0.1.1   $HOSTNAME_NEW
::1         localhost $HOSTNAME_NEW ip6-localhost ip6-loopback
ff02::1     ip6-allnodes
ff02::2     ip6-allrouters
H

# ---------------------------------------------------------------------------------------------
log "5/9 networking: DHCP + link-local fallback, orion.local, short boot waits"
install -d /etc/netplan
if [ -f /etc/netplan/50-orion.yaml ]; then
  echo "keeping existing /etc/netplan/50-orion.yaml (set by orion-set-ip)"
else
  rm -f /etc/netplan/10-dhcp-all-interfaces.yaml   # replaced by 50-orion.yaml (same DHCP, plus link-local)
fi
tar -C "$HERE/files" --owner=0 --group=0 --numeric-owner -cf - . | tar -C / -xf - --no-same-owner --no-overwrite-dir
chmod 755 /usr/local/sbin/orion-set-ip /etc/update-motd.d/05-orion
[ -f /etc/netplan/50-orion.yaml ] || /usr/local/sbin/orion-set-ip dhcp --no-apply
chmod 600 /etc/netplan/*.yaml

# One mDNS responder only: avahi (systemd-resolved would otherwise also answer on 5353).
install -d /etc/systemd/resolved.conf.d
printf '[Resolve]\nMulticastDNS=no\nLLMNR=no\n' > /etc/systemd/resolved.conf.d/10-orion.conf
install -d /etc/avahi/services
cat > /etc/avahi/services/orion.service <<'A'
<?xml version="1.0" standalone='no'?>
<!DOCTYPE service-group SYSTEM "avahi-service.dtd">
<service-group>
  <name replace-wildcards="yes">Orion Vision on %h</name>
  <service>
    <type>_http._tcp</type>
    <port>5800</port>
  </service>
</service-group>
A
systemctl enable avahi-daemon.service

# A robot may boot with no DHCP server: never hold boot for the network for more than a few seconds.
install -d /etc/systemd/system/systemd-networkd-wait-online.service.d
cat > /etc/systemd/system/systemd-networkd-wait-online.service.d/zz-orion.conf <<'U'
[Service]
ExecStart=
ExecStart=/usr/lib/systemd/systemd-networkd-wait-online --any --timeout=5
U

# ---------------------------------------------------------------------------------------------
log "6/9 radios off (Wi-Fi, Bluetooth), quiet services"
cat > /etc/modprobe.d/orion-no-radio.conf <<'M'
# FRC: no Wi-Fi / Bluetooth on the robot. Remove these lines (and unmask the services) to re-enable.
blacklist brcmfmac
blacklist brcmutil
blacklist bcmdhd
blacklist dhd
blacklist btusb
blacklist btbcm
blacklist hci_uart
blacklist rtw88_core
blacklist rtw89_core
M
cat > /etc/systemd/system/orion-radio-off.service <<'U'
[Unit]
Description=Orion: block Wi-Fi and Bluetooth radios
After=systemd-rfkill.service

[Service]
Type=oneshot
ExecStart=-/usr/sbin/rfkill block wifi
ExecStart=-/usr/sbin/rfkill block bluetooth
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
U
systemctl enable orion-radio-off.service
BT_UNITS="bluetooth.service bluetooth-hciattach.service wpa_supplicant.service"
for u in /lib/systemd/system/*bluetooth*.service /etc/systemd/system/*bluetooth*.service; do
  [ -e "$u" ] && BT_UNITS="$BT_UNITS $(basename "$u")"
done
for u in $(printf '%s\n' $BT_UNITS | sort -u); do systemctl mask "$u" || true; done

# Services/timers that add boot time or jitter and have no job on a headless coprocessor.
for u in apt-daily.timer apt-daily-upgrade.timer apt-daily.service apt-daily-upgrade.service \
         man-db.timer e2scrub_all.timer fstrim.timer unattended-upgrades.service snapd.service \
         ModemManager.service; do
  systemctl mask "$u" 2>/dev/null || true
done
for u in console-setup.service keyboard-setup.service; do systemctl disable "$u" 2>/dev/null || true; done
# Armbian's periodic apt-update cron jobs: no network traffic or CPU bursts while the robot runs.
rm -f /etc/cron.d/armbian-updates

# ---------------------------------------------------------------------------------------------
log "7/9 storage: SD-wear friendly, brown-out tolerant"
# root: noatime, 60 s journal commit; keep errors=remount-ro. fsck pass stays 1 (checked at every boot).
if [ -f /etc/fstab ]; then
  awk 'BEGIN{OFS="\t"} /^[^#]/ && $2=="/" && $3=="ext4" {
         n=split($4,o,","); out=""
         for(i=1;i<=n;i++) if (o[i]!="noatime" && o[i]!~/^commit=/ && o[i]!="relatime") out=out (out==""?"":",") o[i]
         $4=out",noatime,commit=60"; if ($6=="") $6=1 }
       {print}' /etc/fstab > /etc/fstab.orion && mv /etc/fstab.orion /etc/fstab
  sed -i 's/\t/ /g' /etc/fstab
  if grep -Eq '^[^#].*[[:space:]]swap[[:space:]]' /etc/fstab; then echo "NOTE: fstab has a swap entry; left as the base image had it"; fi
fi
# journald: RAM only, small. (Armbian also keeps /var/log in RAM and syncs it on shutdown.)
install -d /etc/systemd/journald.conf.d
cat > /etc/systemd/journald.conf.d/10-orion.conf <<'J'
[Journal]
Storage=volatile
RuntimeMaxUse=40M
RuntimeMaxFileSize=8M
J
# Boot loader arguments (Armbian reads /boot/armbianEnv.txt):
#   fsck.repair=yes       unattended filesystem repair after a power cut
#   usbcore.autosuspend=-1  never suspend USB cameras
if [ -f /boot/armbianEnv.txt ]; then
  for arg in fsck.repair=yes usbcore.autosuspend=-1; do
    grep -q "^extraargs=.*$arg" /boot/armbianEnv.txt && continue
    if grep -q '^extraargs=' /boot/armbianEnv.txt; then sed -i "s|^extraargs=\(.*\)|extraargs=\1 $arg|" /boot/armbianEnv.txt
    else echo "extraargs=$arg" >> /boot/armbianEnv.txt; fi
  done
  sed -i 's/^extraargs=  */extraargs=/' /boot/armbianEnv.txt
fi

# ---------------------------------------------------------------------------------------------
log "8/9 release record"
cat > /etc/orion-image-release <<R
ORION_IMAGE_VERSION=$IMAGE_VERSION
ORION_VERSION=$ORION_VERSION
ORION_IMAGE_BOARD=$BOARD
ORION_BASE_IMAGE=$BASE_IMAGE
ORION_BASE_IMAGE_SHA256=$BASE_SHA
ORION_BUILD_DATE=$BUILD_DATE
ORION_GIT_SHA=$GIT_SHA
R
chmod 644 /etc/orion-image-release

# ---------------------------------------------------------------------------------------------
log "9/9 cleanup"
systemctl daemon-reload 2>/dev/null || true
if [ "$GENERALIZE" = 1 ]; then
  echo "generalizing: no SSH host keys / machine-id / seeds baked into the image"
  rm -f /etc/ssh/ssh_host_*
  : > /etc/machine-id
  rm -f /var/lib/dbus/machine-id
  rm -f /var/lib/systemd/random-seed /var/lib/systemd/credential.secret
  rm -rf /var/lib/systemd/network/* /var/lib/dhcp/* 2>/dev/null || true
  rm -f /root/.bash_history /home/*/.bash_history /root/.viminfo
  rm -rf /var/lib/apt/lists/* /var/cache/apt/*.bin /var/cache/apt/archives/*.deb
  apt-get -q clean
  rm -rf /var/log/journal
  find /var/log -type f \( -name '*.gz' -o -name '*.[0-9]' -o -name '*.old' \) -delete 2>/dev/null || true
  find /var/log -type f -exec truncate -s 0 {} + 2>/dev/null || true
  rm -rf /tmp/* /var/tmp/* 2>/dev/null || true
fi
echo
echo "Orion customization done: version $ORION_VERSION, host $HOSTNAME_NEW, login $USER_NEW"
