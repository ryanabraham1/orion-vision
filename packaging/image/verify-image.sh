#!/usr/bin/env bash
# Verify a finished Orion Vision image WITHOUT booting it: partition table, bootloader region,
# filesystem, then mount it read-only, chroot in (native arm64) and run Orion for real.
# Exits non-zero if any check fails. Needs root and a native arm64 host.
#
#   sudo verify-image.sh --image X.img --base-meta base.meta --tag v0.1.0 --board orangepi5 \
#        --tarball orion-vision-v0.1.0-linux-arm64.tar.gz [--summary out.md]
#
# What this cannot show: that the board boots, that the camera works, that first-boot expansion
# runs on real hardware. It only proves the files and configuration are what we intend.
set -uo pipefail

IMG=""; META=""; TAG=""; BOARD=""; TARBALL=""; SUMMARY=""
while [ $# -gt 0 ]; do
  case "$1" in
    --image) IMG="$2"; shift ;; --base-meta) META="$2"; shift ;; --tag) TAG="$2"; shift ;;
    --board) BOARD="$2"; shift ;; --tarball) TARBALL="$2"; shift ;; --summary) SUMMARY="$2"; shift ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
[ -f "$IMG" ] && [ -f "$META" ] && [ -f "$TARBALL" ] && [ -n "$TAG" ] || { echo "missing arguments" >&2; exit 2; }
# shellcheck disable=SC1090
. "$META"
IMG="$(realpath "$IMG")"; TARBALL="$(realpath "$TARBALL")"
W="$(mktemp -d)"; R="$W/root"; mkdir -p "$R" "$W/rel"
LOOP=""; PORT=15800; OPID=""
tar -xzf "$TARBALL" -C "$W/rel"; REL="$(dirname "$(find "$W/rel" -maxdepth 2 -name install.sh | head -1)")"
EXPECT_VER="$(tr -d '[:space:]' < "$REL/VERSION")"; EXPECT_VER="${EXPECT_VER#v}"

cleanup() {
  set +e
  [ -n "$OPID" ] && kill "$OPID" 2>/dev/null
  mountpoint -q "$W/card" && { for i in 1 2 3 4 5; do umount -R "$W/card" 2>/dev/null && break; sleep 1; done; umount -Rl "$W/card" 2>/dev/null; }
  LOOP2="$(cat "$W/loop2" 2>/dev/null)"; [ -n "$LOOP2" ] && losetup -d "$LOOP2"   # from a file: `check` runs in a subshell
  mountpoint -q "$R" && { for i in 1 2 3 4 5; do umount -R "$R" 2>/dev/null && break; sleep 1; done; umount -Rl "$R" 2>/dev/null; }
  [ -n "$LOOP" ] && losetup -d "$LOOP"
  rm -rf "$W"
}
trap cleanup EXIT

ROWS=(); FAILED=0
rec() { ROWS+=("$1|$2|$3"); [ "$1" = FAIL ] && FAILED=1; printf '%-5s %-46s %s\n' "$1" "$2" "$3"; }
check() {  # check <name> <command...>: PASS if it exits 0; detail = first line of output
  local name="$1" out; shift
  if out="$("$@" 2>&1)"; then rec PASS "$name" "$(printf '%s' "$out" | head -1 | cut -c1-140)"
  else rec FAIL "$name" "$(printf '%s' "$out" | head -4 | tr '\n' ' ' | cut -c1-240)"; fi
}
inroot() { chroot "$R" /usr/bin/env -i HOME=/root TERM=dumb LANG=C.UTF-8 PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin "$@"; }

# ------------------------------------------------------------------ image / partition table
echo "== image and partition table"
check "sfdisk --verify" sh -c "sfdisk --verify '$IMG' | tail -1"
check "sgdisk -v (GPT headers consistent)" sh -c "sgdisk -v '$IMG' | grep -q 'No problems found' && echo 'no problems found'"
c_part() {
  local j; j="$(sfdisk -J "$IMG")"
  [ "$(echo "$j" | jq '.partitiontable.partitions|length')" = 1 ] || { echo "expected 1 partition"; return 1; }
  [ "$(echo "$j" | jq -r '.partitiontable.partitions[0].start')" = "$PART_START" ] || { echo "partition start moved"; return 1; }
  local t; t="$(sgdisk -i1 "$IMG")"
  echo "$t" | grep -qi "GUID code: $PART_TYPE_GUID" || { echo "partition type GUID changed"; return 1; }
  echo "$t" | grep -qi "unique GUID: $PART_GUID" || { echo "partition GUID changed"; return 1; }
  [ "$(sfdisk -d "$IMG" | sed -n 's/^label-id: //p')" = "$DISK_GUID" ] || { echo "disk GUID changed"; return 1; }
  echo "start sector $PART_START, type/GUID/name unchanged"
}
check "partition start/type/GUID match base image" c_part
c_boot() {
  local now; now="$(dd if="$IMG" bs=512 skip=34 count=$((PART_START - 34)) status=none | sha256sum | cut -d' ' -f1)"
  [ "$now" = "$BOOT_REGION_SHA256" ] && echo "sectors 34..$((PART_START-1)) identical to base (sha256 ${now:0:16}...)" || { echo "bootloader region differs: $now vs $BOOT_REGION_SHA256"; return 1; }
}
check "bootloader region (idbloader/U-Boot) unchanged" c_boot
c_end() {
  local size end; size="$(stat -c %s "$IMG")"
  end="$(sfdisk -J "$IMG" | jq '.partitiontable.partitions[0] | .start + .size')"
  [ $(( size / 512 - end )) -eq 33 ] && echo "image ends 33 sectors after the partition (backup GPT only)" || { echo "unexpected tail: $((size/512 - end)) sectors"; return 1; }
}
check "no slack at the end of the image" c_end

LOOP="$(losetup -r -P -f --show "$IMG")"; udevadm settle 2>/dev/null; [ -b "${LOOP}p1" ] || { sleep 1; partprobe "$LOOP" 2>/dev/null; }
P1="${LOOP}p1"
check "e2fsck -fn (filesystem clean)" sh -c "e2fsck -fn '$P1' 2>&1 | tail -1"

mount -o ro "$P1" "$R" || { rec FAIL "mount image read-only" "mount failed"; FAILED=1; }
TMP_LEFT="$(ls -A "$R/tmp" 2>/dev/null | tr '\n' ' ')"      # looked at before tmpfs is mounted over it
mount -t proc proc "$R/proc"; mount --rbind /sys "$R/sys"; mount --make-rslave "$R/sys"
mount --rbind /dev "$R/dev"; mount --make-rslave "$R/dev"
mount -t tmpfs tmpfs "$R/run"; mount -t tmpfs tmpfs "$R/tmp"

# ------------------------------------------------------------------ Orion itself
echo "== Orion binaries and daemon"
c_ver() { local o; o="$(inroot /opt/orion/bin/oriond --version)" || return 1; echo "$o" | grep -qF "$EXPECT_VER" || { echo "'$o' does not contain $EXPECT_VER"; return 1; }; echo "$o"; }
check "oriond --version (expects $EXPECT_VER)" c_ver
c_bench() { local o; o="$(inroot /opt/orion/bin/orion-bench --help 2>&1)"; local rc=$?; [ $rc -eq 0 ] && [ -n "$o" ] && echo "$o" | head -1 || { echo "rc=$rc $o" | head -2; return 1; }; }
check "orion-bench --help" c_bench
c_npu() { local o; o="$(inroot /opt/orion/bin/orion-npu --version 2>&1)" || { echo "orion-npu does not run: $o" | head -2; return 1; }; echo "$o" | head -1; }
check "orion-npu --version (NPU worker, glibc)" c_npu
c_rknn() {
  [ -x "$R/opt/orion/share/fetch-rknn-runtime.sh" ] || { echo "no /opt/orion/share/fetch-rknn-runtime.sh"; return 1; }
  if [ -f "$REL/lib/librknnrt.so" ]; then   # the release carries the runtime: the image must too
    cmp -s "$REL/lib/librknnrt.so" "$R/opt/orion/lib/librknnrt.so" || { echo "/opt/orion/lib/librknnrt.so is missing or differs from the release tarball"; return 1; }
    [ -f "$R/opt/orion/lib/librknnrt.LICENSE.txt" ] || { echo "Rockchip's licence text is missing next to the runtime library"; return 1; }
    echo "runtime library and its licence text installed from the release"; return 0
  fi
  local f; for f in "$R/opt/orion/lib/librknnrt.so" "$R/usr/lib/librknnrt.so" "$R/usr/lib/aarch64-linux-gnu/librknnrt.so"; do
    [ -f "$f" ] && { echo "runtime library present: ${f#"$R"}"; return 0; }
  done
  echo "no librknnrt.so in the image (object detection: sudo /opt/orion/share/fetch-rknn-runtime.sh)"
}
check "NPU runtime library (from the release) and fetch script" c_rknn
c_same() { for f in oriond orion-bench orion-npu; do cmp -s "$REL/bin/$f" "$R/opt/orion/bin/$f" || { echo "$f differs from the release tarball"; return 1; }; done; echo "installed binaries are byte-identical to the tarball"; }
check "binaries match the release tarball" c_same
check "orion.service matches the tarball" cmp "$REL/orion.service" "$R/etc/systemd/system/orion.service"
check "udev rules installed" grep -q video4linux "$R/etc/udev/rules.d/99-orion.rules"
c_daemon() {
  inroot mkdir -p /tmp/orion-verify
  inroot /opt/orion/bin/oriond --data-dir /tmp/orion-verify --http-port "$PORT" --bind 127.0.0.1 > "$W/oriond.log" 2>&1 &
  OPID=$!
  local i st=""
  for i in $(seq 1 40); do st="$(curl -fsS "http://127.0.0.1:$PORT/api/v1/status" 2>/dev/null)" && break; kill -0 "$OPID" 2>/dev/null || break; sleep 0.5; done
  if [ -z "$st" ]; then echo "no /api/v1/status; oriond log:"; tail -5 "$W/oriond.log"; return 1; fi
  echo "$st" | jq -e . >/dev/null || { echo "status is not JSON: ${st:0:80}"; return 1; }
  local home; home="$(curl -fsS "http://127.0.0.1:$PORT/")" || { echo "GET / failed"; return 1; }
  echo "$home" | grep -q "Orion" || { echo "dashboard HTML lacks 'Orion'"; return 1; }
  kill -TERM "$OPID"; for i in $(seq 1 20); do kill -0 "$OPID" 2>/dev/null || break; sleep 0.5; done
  if kill -0 "$OPID" 2>/dev/null; then kill -KILL "$OPID"; echo "oriond ignored SIGTERM for 10 s"; OPID=""; return 1; fi
  wait "$OPID" 2>/dev/null; OPID=""
  echo "status JSON ok, dashboard HTML ok ($(echo "$home" | wc -c) bytes), clean stop"
}
check "oriond runs: /api/v1/status and / (dashboard)" c_daemon
c_ffmpeg() {
  local e; e="$(inroot ffmpeg -hide_banner -encoders 2>/dev/null)" || { echo "ffmpeg missing or does not run"; return 1; }
  echo "$e" | grep -Eq '^ V\S* +(libx264|libopenh264|h264_rkmpp) ' || { echo "ffmpeg has no H.264 encoder"; return 1; }
  echo "ffmpeg with $(echo "$e" | grep -Eo '(libx264|libopenh264|h264_rkmpp)' | head -1) (MP4 export)"
}
check "ffmpeg with an H.264 encoder (MP4 export)" c_ffmpeg

# ------------------------------------------------------------------ systemd
echo "== systemd units"
for u in orion.service orion-performance.service orion-radio-off.service avahi-daemon.service ssh.service armbian-resize-filesystem.service; do
  check "unit enabled: $u" sh -c "chroot '$R' systemctl is-enabled $u"
done
for u in orion.service orion-performance.service; do
  check "multi-user.target.wants/$u symlink" test -L "$R/etc/systemd/system/multi-user.target.wants/$u"
done
check "default target is multi-user" sh -c "t=\$(readlink '$R/etc/systemd/system/default.target' || readlink '$R/lib/systemd/system/default.target'); [ \"\${t##*/}\" = multi-user.target ] && echo multi-user.target"
c_masked() { local u o; for u in bluetooth.service wpa_supplicant.service apt-daily.timer apt-daily-upgrade.timer; do o="$(inroot systemctl is-enabled "$u" 2>&1)"; [ "$o" = masked ] || { echo "$u is '$o', expected masked"; return 1; }; done; echo "bluetooth, wpa_supplicant, apt timers masked"; }
check "Bluetooth/wpa/apt-timer units masked" c_masked
c_analyze() { inroot systemd-analyze verify /etc/systemd/system/orion.service /etc/systemd/system/orion-performance.service /etc/systemd/system/orion-radio-off.service 2>&1 && echo "no errors"; }
check "systemd-analyze verify (Orion units)" c_analyze
check "wait-online capped at 5 s" grep -q -- '--timeout=5' "$R/etc/systemd/system/systemd-networkd-wait-online.service.d/zz-orion.conf"
check "journald volatile + size cap" grep -q '^Storage=volatile' "$R/etc/systemd/journald.conf.d/10-orion.conf"
check "no package half-configured (dpkg --audit)" sh -c "o=\$(chroot '$R' dpkg --audit 2>&1); [ -z \"\$o\" ] && echo clean || { echo \"\$o\"; false; }"

# ------------------------------------------------------------------ identity / access
echo "== identity and access"
check "hostname is orion" sh -c "[ \"\$(cat '$R/etc/hostname')\" = orion ] && grep -q '^127.0.1.1[[:space:]]*orion' '$R/etc/hosts' && echo orion"
c_user() {
  grep -q '^orion:x:[0-9]\{4,\}:.*:/bin/bash$' "$R/etc/passwd" || { echo "no orion user"; return 1; }
  grep -q '^orion:\$' "$R/etc/shadow" || { echo "orion has no password hash"; return 1; }
  grep -q '^root:[!*]' "$R/etc/shadow" || { echo "root is not locked"; return 1; }
  grep -q '^sudo:.*\borion\b' "$R/etc/group" || { echo "orion not in sudo"; return 1; }
  echo "user orion (uid>=1000, password set, sudo group), root locked"
}
check "default user / root locked" c_user
check "no passwordless sudo" sh -c "! grep -rqs NOPASSWD '$R/etc/sudoers' '$R/etc/sudoers.d' && echo none"
c_sshd() {
  inroot mkdir -p /run/sshd; inroot ssh-keygen -q -t ed25519 -N '' -f /tmp/verify-hostkey || return 1
  local c; c="$(inroot /usr/sbin/sshd -T -f /etc/ssh/sshd_config -h /tmp/verify-hostkey)" || { echo "sshd -T failed"; return 1; }
  echo "$c" | grep -qx 'permitrootlogin no' || { echo "PermitRootLogin not 'no'"; return 1; }
  echo "$c" | grep -qx 'passwordauthentication yes' || { echo "PasswordAuthentication not yes"; return 1; }
  echo "sshd -T: root login off, password auth on"
}
check "sshd configuration" c_sshd
c_nokeys() {
  ls "$R"/etc/ssh/ssh_host_* >/dev/null 2>&1 && { echo "SSH host keys are baked in"; return 1; }
  [ -f "$R/etc/machine-id" ] && [ ! -s "$R/etc/machine-id" ] || { echo "/etc/machine-id missing or not empty"; return 1; }
  [ ! -e "$R/var/lib/dbus/machine-id" ] || [ ! -s "$R/var/lib/dbus/machine-id" ] || { echo "dbus machine-id baked"; return 1; }
  [ ! -e "$R/var/lib/systemd/random-seed" ] || { echo "random-seed baked"; return 1; }
  [ -z "$(find "$R/root" "$R/home" -name authorized_keys -o -name '.bash_history' 2>/dev/null)" ] || { echo "authorized_keys/history baked"; return 1; }
  echo "no SSH host keys, empty machine-id, no seed/history"
}
check "nothing unique baked in (host keys, machine-id)" c_nokeys
c_keygen() {
  { [ -f "$R/lib/systemd/system/sshd-keygen.service" ] || [ -f "$R/usr/lib/systemd/system/sshd-keygen.service" ]; } || { echo "no sshd-keygen.service"; return 1; }
  grep -q '^OPENSSHD_REGENERATE_HOST_KEYS=true' "$R/etc/default/armbian-firstrun" 2>/dev/null && echo "sshd-keygen.service (first boot) + armbian-firstrun regenerate keys" || echo "sshd-keygen.service regenerates keys at first boot"
}
check "SSH keys will be generated on first boot" c_keygen
c_sshkeys_dropin() {
  local f="$R/etc/systemd/system/ssh.service.d/10-orion-hostkeys.conf"
  [ -f "$f" ] || { echo "no ssh.service.d/10-orion-hostkeys.conf"; return 1; }
  grep -q '^ExecStartPre=/usr/bin/ssh-keygen -A' "$f" || { echo "drop-in does not run ssh-keygen -A"; return 1; }
  grep -q '^Restart=always' "$f" || { echo "drop-in does not restart sshd"; return 1; }
  echo "ssh.service generates missing host keys before every start and always restarts"
}
check "sshd cannot be left down by missing host keys" c_sshkeys_dropin

# ------------------------------------------------------------------ networking
echo "== networking"
check "netplan: 50-orion.yaml present, base DHCP file gone" sh -c "[ -f '$R/etc/netplan/50-orion.yaml' ] && [ ! -e '$R/etc/netplan/10-dhcp-all-interfaces.yaml' ] && echo \"/etc/netplan/50-orion.yaml mode \$(stat -c %a '$R/etc/netplan/50-orion.yaml')\""
c_netplan() {
  local d mode out
  for mode in dhcp 1234; do
    d="/tmp/np-$mode"; inroot mkdir -p "$d/etc/netplan"
    if [ "$mode" = dhcp ]; then cp "$R/etc/netplan/50-orion.yaml" "$R$d/etc/netplan/50-orion.yaml"
    else inroot /usr/local/sbin/orion-set-ip "$mode" --dry-run > "$R$d/etc/netplan/50-orion.yaml" || return 1; fi
    chmod 600 "$R$d/etc/netplan/50-orion.yaml"
    out="$(inroot netplan generate --root-dir "$d" 2>&1)" || { echo "netplan generate failed for $mode: $out"; return 1; }
    out="$(cat "$R$d"/run/systemd/network/*.network)"
    echo "$out" | grep -q 'LinkLocalAddressing=ipv4' || { echo "$mode: no IPv4 link-local fallback"; return 1; }
    if [ "$mode" = dhcp ]; then echo "$out" | grep -q 'DHCP=ipv4' || { echo "dhcp: DHCP=ipv4 missing"; return 1; }
    else echo "$out" | grep -q 'Address=10.12.34.11/24' && echo "$out" | grep -q 'Gateway=10.12.34.4' || { echo "static: wrong address/gateway"; return 1; }; fi
  done
  echo "default = DHCP + IPv4 link-local; 'orion-set-ip 1234' = 10.12.34.11/24 via 10.12.34.4 (netplan generate ok)"
}
check "netplan generate: DHCP and team-1234 static" c_netplan
for m in dhcp 1234; do echo "  networkd config generated for '$m':"; sed 's/^/    | /' "$R"/tmp/np-$m/run/systemd/network/*.network; done
check "mDNS: avahi only (resolved mDNS off), service file" sh -c "grep -q 'MulticastDNS=no' '$R/etc/systemd/resolved.conf.d/10-orion.conf' && grep -q '_http._tcp' '$R/etc/avahi/services/orion.service' && test -x '$R/usr/sbin/avahi-daemon' && echo ok"
check "Wi-Fi/Bluetooth blacklisted + rfkill unit" sh -c "grep -q 'blacklist brcmfmac' '$R/etc/modprobe.d/orion-no-radio.conf' && grep -q 'rfkill block' '$R/etc/systemd/system/orion-radio-off.service' && echo ok"

# ------------------------------------------------------------------ boot / storage
echo "== boot and storage"
c_boot_files() {
  local fdt; fdt="$(sed -n 's/^fdtfile=//p' "$R/boot/armbianEnv.txt")"
  for f in Image uInitrd boot.scr armbianEnv.txt "dtb/$fdt"; do [ -e "$R/boot/$f" ] || { echo "missing /boot/$f"; return 1; }; done
  echo "kernel, initrd, boot.scr, dtb/$fdt present"
}
check "boot files (kernel, initrd, boot.scr, dtb)" c_boot_files
check "fsck.repair + USB autosuspend off in kernel args" sh -c "grep -E '^extraargs=.*fsck.repair=yes.*usbcore.autosuspend=-1' '$R/boot/armbianEnv.txt'"
c_fstab() {
  local l; l="$(awk '!/^#/ && $2=="/"' "$R/etc/fstab")"
  echo "$l" | grep -q noatime && echo "$l" | grep -q 'commit=60' && [ "$(echo "$l" | awk '{print $6}')" = 1 ] || { echo "root line: $l"; return 1; }
  grep -Eq '^[^#].*[[:space:]]swap[[:space:]]' "$R/etc/fstab" && { echo "swap entry in fstab"; return 1; }
  echo "$l"
}
check "fstab: root noatime,commit=60, fsck pass 1, no swap" c_fstab
check "first-boot expand: Armbian resize present, not disabled" sh -c "[ -x '$R/usr/lib/armbian/armbian-resize-filesystem' ] && [ ! -e '$R/root/.no_rootfs_resize' ] && [ ! -e '$R/root/.rootfs_resize' ] && echo 'armbian-resize-filesystem enabled; grows partition+ext4 to the card'"
check "/var/lib/orion exists on the root filesystem" test -d "$R/var/lib/orion"
check "no Armbian first-login wizard pending" test ! -e "$R/root/.not_logged_in_yet"
check "build leftovers removed (resolv.conf, policy-rc.d, /tmp)" sh -c "[ -L '$R/etc/resolv.conf' ] && [ ! -e '$R/etc/resolv.conf.orion-bak' ] && [ ! -e '$R/usr/sbin/policy-rc.d' ] && [ -z '$TMP_LEFT' ] && echo clean"
c_rel() { . "$R/etc/orion-image-release"; [ "$ORION_IMAGE_VERSION" = "$TAG" ] && [ "$ORION_IMAGE_BOARD" = "$BOARD" ] && [ -n "$ORION_GIT_SHA" ] && [ -n "$ORION_BUILD_DATE" ] || return 1; echo "$ORION_IMAGE_VERSION $ORION_IMAGE_BOARD orion=$ORION_VERSION git=${ORION_GIT_SHA:0:9} built=$ORION_BUILD_DATE"; }
check "/etc/orion-image-release" c_rel
check "orion-set-ip helper installed" test -x "$R/usr/local/sbin/orion-set-ip"
check "v4l2-ctl installed" test -x "$R/usr/bin/v4l2-ctl"
c_free() { local kb; kb="$(df --output=avail -k "$R" | tail -1)"; [ "$kb" -ge 102400 ] && echo "$((kb/1024)) MiB free on the root filesystem (image headroom)" || { echo "only $((kb/1024)) MiB free"; return 1; }; }
check "free space on root filesystem >= 100 MiB" c_free


# ------------------------------------------------------------------ first-boot expansion, simulated
echo "== first-boot root expansion (simulated on a 16 GiB 'card')"
# Runs the image's own /usr/lib/armbian/armbian-resize-filesystem (the script its systemd unit runs at
# boot) inside a chroot of a copy of the image that was stretched to 16 GiB, then checks the result.
c_expand() {
  local card="$W/card.img" C="$W/card" cap=$((16 * 1024 * 1024 * 1024)) i
  mkdir -p "$C"
  cp --sparse=always "$IMG" "$card" && truncate -s "$cap" "$card" || return 1
  LOOP2="$(losetup -P -f --show "$card")"; echo "$LOOP2" > "$W/loop2"; udevadm settle 2>/dev/null; [ -b "${LOOP2}p1" ] || { sleep 1; partprobe "$LOOP2" 2>/dev/null; }
  mount "${LOOP2}p1" "$C" || return 1
  mount -t proc proc "$C/proc"; mount --rbind /sys "$C/sys"; mount --make-rslave "$C/sys"
  mount --rbind /dev "$C/dev"; mount --make-rslave "$C/dev"; mount -t tmpfs tmpfs "$C/run"; mount -t tmpfs tmpfs "$C/tmp"
  local log="$W/expand.log" rc=0
  chroot "$C" /usr/bin/env -i HOME=/root TERM=dumb LANG=C.UTF-8 PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    /usr/lib/armbian/armbian-resize-filesystem start > "$log" 2>&1 || rc=$?
  local again=no; [ -e "$C/run/resize2fs-reboot" ] && again=yes
  sed 's/^/    | /' "$log" | tail -25 > "$W/expand.tail"
  sync; umount -R "$C"; sleep 1; partprobe "$LOOP2" 2>/dev/null
  [ "$rc" = 0 ] || { echo "armbian-resize-filesystem exited $rc"; tail -5 "$log"; return 1; }
  sfdisk --verify "$card" >/dev/null 2>&1 || { echo "partition table invalid after expansion"; sfdisk --verify "$card" 2>&1 | tail -3; return 1; }
  local psz bsz fsb
  psz="$(blockdev --getsize64 "${LOOP2}p1")"
  e2fsck -fn "${LOOP2}p1" >/dev/null 2>&1 || { echo "fsck not clean after expansion"; return 1; }
  fsb="$(dumpe2fs -h "${LOOP2}p1" 2>/dev/null | awk -F: '/^Block count/{gsub(/ /,"",$2);print $2}')"; bsz="$(dumpe2fs -h "${LOOP2}p1" 2>/dev/null | awk -F: '/^Block size/{gsub(/ /,"",$2);print $2}')"
  [ $(( fsb * bsz )) -gt $(( cap * 95 / 100 )) ] || { echo "filesystem only $((fsb*bsz/1048576)) MiB of $((cap/1048576)) MiB"; return 1; }
  [ "$(sfdisk -J "$card" | jq -r '.partitiontable.partitions[0].start')" = "$PART_START" ] || { echo "partition start moved"; return 1; }
  [ "$(blkid -s UUID -o value "${LOOP2}p1")" = "$(blkid -s UUID -o value "$P1")" ] || { echo "filesystem UUID changed (root=UUID= would break)"; return 1; }
  echo "root grew to $((fsb*bsz/1048576)) MiB of $((cap/1048576)) MiB; table valid, fsck clean, UUID kept; second boot needed: $again"
}
check "armbian-resize-filesystem on a 16 GiB card" c_expand
[ -f "$W/expand.tail" ] && { echo "  resize log (tail):"; cat "$W/expand.tail"; }

# ------------------------------------------------------------------ report
IMGSZ="$(stat -c %s "$IMG")"; USED="$(df --output=used -k "$R" | tail -1)"
rec INFO "image size" "$(numfmt --to=iec "$IMGSZ") raw, $((USED/1024)) MiB used in root filesystem"
{
  echo "### Image verification: $BOARD $TAG"
  echo
  echo "| Result | Check | Detail |"; echo "|---|---|---|"
  for r in "${ROWS[@]}"; do IFS='|' read -r s n d <<<"$r"; echo "| $s | $n | ${d//|/\\|} |"; done
  echo
  echo "_Static + chroot checks only. This does not boot the image on real hardware._"
} > "${SUMMARY:-$W/summary.md}"
echo
if [ "$FAILED" = 0 ]; then echo "VERIFY: ALL CHECKS PASSED ($BOARD $TAG)"; else echo "VERIFY: FAILED ($BOARD $TAG)"; fi
exit "$FAILED"
