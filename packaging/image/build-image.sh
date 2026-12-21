#!/usr/bin/env bash
# Build one Orion Vision SD-card image from a pinned Armbian base image.
#
# Needs: Linux arm64 host (so the chroot runs natively), root, and these tools:
#   curl xz jq sgdisk sfdisk e2fsck resize2fs losetup  (apt: gdisk fdisk e2fsprogs util-linux jq xz-utils curl)
#
#   sudo packaging/image/build-image.sh --board orangepi5 --tag v0.1.0 --tarball orion-vision-v0.1.0-linux-arm64.tar.gz
#
# Output (in --out): orion-vision-<tag>-<board>.img.xz, .img.xz.sha256 and a .json build record.
# Steps: download+verify base -> decompress -> grow root -> chroot customize.sh -> shrink+zero-fill
#        -> verify-image.sh (re-mount read-only, run Orion inside) -> xz.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BOARD=""; TAG=""; TARBALL=""; WORK="$PWD/build/image-work"; OUT="$PWD/build/image-out"
CACHE="${ORION_IMAGE_CACHE:-$HOME/.cache/orion-image}"; GIT_SHA="$(git -C "$HERE" rev-parse HEAD 2>/dev/null || echo unknown)"
# GROW_MB must hold everything customize.sh adds, with its downloads and apt lists still on the disk:
# ffmpeg and its libraries are 400 MB installed plus 120 MB of packages.
GROW_MB=640; HEADROOM_MB=256; XZ_LEVEL=6; RKNN_FLAG=""
MAX_ASSET=$((2 * 1024 * 1024 * 1024 - 1))     # GitHub release assets must be smaller than 2 GiB

while [ $# -gt 0 ]; do
  case "$1" in
    --board) BOARD="$2"; shift ;;       --tag) TAG="$2"; shift ;;
    --tarball) TARBALL="$2"; shift ;;   --workdir) WORK="$2"; shift ;;
    --out) OUT="$2"; shift ;;           --cache) CACHE="$2"; shift ;;
    --git-sha) GIT_SHA="$2"; shift ;;   --grow-mb) GROW_MB="$2"; shift ;;
    --headroom-mb) HEADROOM_MB="$2"; shift ;;   --xz-level) XZ_LEVEL="$2"; shift ;;
    --with-rknn-runtime) RKNN_FLAG="--with-rknn-runtime" ;;   # see customize.sh
    -h|--help) sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
[ -n "$BOARD" ] && [ -n "$TAG" ] && [ -f "$TARBALL" ] || { echo "need --board, --tag and an existing --tarball" >&2; exit 2; }
[ "$(id -u)" = 0 ] || { echo "run as root" >&2; exit 1; }
[ "$(uname -m)" = aarch64 ] || { echo "this host is $(uname -m); the chroot needs a native arm64 host" >&2; exit 1; }
TARBALL="$(realpath "$TARBALL")"

CFG="$HERE/boards.json"
FILE="$(jq -r --arg b "$BOARD" '.boards[]|select(.id==$b)|.file' "$CFG")"
SHA="$(jq -r --arg b "$BOARD" '.boards[]|select(.id==$b)|.sha256' "$CFG")"
BASEURL="$(jq -r .base_release_url "$CFG")"
[ -n "$FILE" ] || { echo "unknown board '$BOARD' (see $CFG)" >&2; exit 2; }

NAME="orion-vision-${TAG}-${BOARD}"
mkdir -p "$WORK" "$OUT" "$CACHE"
WORK="$(realpath "$WORK")"; OUT="$(realpath "$OUT")"
IMG="$WORK/$NAME.img"
MNT="$WORK/mnt"
LOOP=""
START=$(date +%s)
stamp() { echo "[$(( $(date +%s) - START ))s] $*"; }

# ---- cleanup that always runs ---------------------------------------------------------------
umount_all() {
  mountpoint -q "$MNT" 2>/dev/null || findmnt -rn -S "${P1:-/nonexistent}" >/dev/null 2>&1 || return 0
  if [ -L "$MNT/etc/resolv.conf.orion-bak" ] || [ -e "$MNT/etc/resolv.conf.orion-bak" ]; then
    rm -f "$MNT/etc/resolv.conf"; mv -T "$MNT/etc/resolv.conf.orion-bak" "$MNT/etc/resolv.conf"
  fi
  sync
  for i in 1 2 3 4 5; do
    umount -R "$MNT" 2>/dev/null || true
    findmnt -rn -S "${P1:-/nonexistent}" >/dev/null 2>&1 || return 0
    sleep 2
  done
  echo "WARNING: ${P1:-?} is still mounted after umount -R; mounts and holders:" >&2
  findmnt -rn -S "${P1:-/nonexistent}" >&2 || true; fuser -vm "$MNT" >&2 || true
  umount -Rl "$MNT" || true
  findmnt -rn -S "${P1:-/nonexistent}" >/dev/null 2>&1 && return 1
  return 0
}
cleanup() { local rc=$?; set +e; umount_all; [ -n "$LOOP" ] && losetup -d "$LOOP"; exit $rc; }
trap cleanup EXIT

# ---- 1. download + verify base --------------------------------------------------------------
stamp "1/7 base image $FILE"
if ! { [ -f "$CACHE/$FILE" ] && echo "$SHA  $CACHE/$FILE" | sha256sum -c --quiet; }; then
  curl -fL --retry 5 --retry-delay 5 -o "$CACHE/$FILE.part" "$BASEURL/$FILE"
  mv "$CACHE/$FILE.part" "$CACHE/$FILE"
fi
echo "$SHA  $CACHE/$FILE" | sha256sum -c
stamp "decompress"
xz -dc "$CACHE/$FILE" > "$IMG"

# ---- 2. record what must not change ---------------------------------------------------------
sector_start() { sfdisk -J "$1" | jq -r '.partitiontable.partitions[0].start'; }
START_SECTOR="$(sector_start "$IMG")"
region_sha() {  # hash of everything between the GPT (sectors 0-33) and the first partition: SPL/idbloader, U-Boot
  dd if="$1" bs=512 skip=34 count=$((START_SECTOR - 34)) status=none | sha256sum | cut -d' ' -f1
}
BOOT_SHA="$(region_sha "$IMG")"
TYPE_GUID="$(sgdisk -i1 "$IMG" | awk '/Partition GUID code/{print $4}')"
PART_GUID="$(sgdisk -i1 "$IMG" | awk '/Partition unique GUID/{print $4}')"
DISK_GUID="$(sfdisk -d "$IMG" | sed -n 's/^label-id: //p')"
FIRST_LBA="$(sfdisk -d "$IMG" | sed -n 's/^first-lba: //p')"
PART_NAME="$(sgdisk -i1 "$IMG" | sed -n "s/^Partition name: '\(.*\)'/\1/p")"
[ "$(sfdisk -J "$IMG" | jq '.partitiontable.partitions|length')" = 1 ] || { echo "base image no longer has exactly one partition; review build-image.sh" >&2; exit 1; }
cat > "$WORK/base.meta" <<M
BOARD=$BOARD
BASE_FILE=$FILE
BASE_SHA256=$SHA
PART_START=$START_SECTOR
BOOT_REGION_SHA256=$BOOT_SHA
PART_TYPE_GUID=$TYPE_GUID
PART_GUID=$PART_GUID
PART_NAME=$PART_NAME
DISK_GUID=$DISK_GUID
M
cat "$WORK/base.meta"

fsinfo() {  # diagnostics: where does the space go?
  echo "--- fs $1: $(resize2fs -P "$P1" 2>&1 | tail -1)"
  dumpe2fs -h "$P1" 2>/dev/null | grep -E '^(Block count|Free blocks|Inode count|Free inodes|Inode size|Journal size|Reserved GDT blocks|Filesystem features|Flex block group size|Blocks per group)' || true
}
repart() {  # repart <image> <last-sector|0>: same start/type/GUID/name, new end
  sgdisk -d1 -n "1:${START_SECTOR}:$2" -t "1:$TYPE_GUID" -u "1:$PART_GUID" -c "1:$PART_NAME" "$1" >/dev/null
}
attach() { LOOP="$(losetup -P -f --show "$IMG")"; udevadm settle 2>/dev/null || true; [ -b "${LOOP}p1" ] || { sleep 1; partprobe "$LOOP" || true; }; P1="${LOOP}p1"; }
detach() { losetup -d "$LOOP"; LOOP=""; }

# ---- 3. grow the root partition and filesystem ----------------------------------------------
stamp "2/7 grow image by ${GROW_MB} MiB"
truncate -s "+${GROW_MB}M" "$IMG"
sgdisk -e "$IMG" >/dev/null
repart "$IMG" 0
attach
e2fsck -f -p "$P1" || [ $? -le 1 ]
fsinfo "base, before growing"
resize2fs "$P1"
fsinfo "after growing"

# ---- 4. mount and customize in a chroot ------------------------------------------------------
stamp "3/7 customize in chroot"
mkdir -p "$MNT"
mount "$P1" "$MNT"
mount --make-rprivate "$MNT"
df -h "$MNT"
mount -t proc proc "$MNT/proc"; mount --rbind /sys "$MNT/sys"; mount --make-rslave "$MNT/sys"
mount --rbind /dev "$MNT/dev"; mount --make-rslave "$MNT/dev"; mount -t tmpfs tmpfs "$MNT/run"
mv -T "$MNT/etc/resolv.conf" "$MNT/etc/resolv.conf.orion-bak"
cp -L /etc/resolv.conf "$MNT/etc/resolv.conf"
B="$MNT/root/.orion-image-build"; mkdir -p "$B"
cp -r "$HERE/customize.sh" "$HERE/files" "$B/"
cp "$TARBALL" "$B/release.tar.gz"
BUILD_DATE="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
inchroot() { chroot "$MNT" /usr/bin/env -i HOME=/root TERM=dumb LANG=C.UTF-8 PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin "$@"; }
customize() {
  inchroot /bin/bash /root/.orion-image-build/customize.sh --tarball /root/.orion-image-build/release.tar.gz --generalize \
    --image-version "$TAG" --board "$BOARD" --base-image "$FILE" --base-sha256 "$SHA" --git-sha "$GIT_SHA" --build-date "$BUILD_DATE" $RKNN_FLAG
}
snapshot() {  # state that customize.sh writes, to prove a second run changes nothing
  inchroot /bin/sh -c 'cd / && sha256sum etc/fstab boot/armbianEnv.txt etc/hostname etc/hosts etc/netplan/*.yaml etc/ssh/sshd_config.d/*.conf etc/systemd/journald.conf.d/*.conf etc/systemd/resolved.conf.d/*.conf etc/modprobe.d/orion-no-radio.conf etc/avahi/services/orion.service etc/systemd/system/orion*.service etc/systemd/system/orion-performance.service.d/*.conf etc/systemd/system/systemd-networkd-wait-online.service.d/*.conf etc/systemd/system/ssh.service.d/*.conf etc/default/cpufrequtils usr/local/sbin/orion-set-ip etc/update-motd.d/05-orion opt/orion/bin/* etc/udev/rules.d/99-orion.rules; ls -l etc/systemd/system/*.wants etc/systemd/system/default.target | grep -v " total "; grep "^orion:" etc/passwd etc/group; ls etc/cron.d'
}
customize
snapshot > "$WORK/snap1.txt"
stamp "3b/7 run customize.sh a second time: it must be idempotent"
customize
snapshot > "$WORK/snap2.txt"
diff -u "$WORK/snap1.txt" "$WORK/snap2.txt" || { echo "ERROR: customize.sh is not idempotent (diff above)" >&2; exit 1; }
echo "customize.sh second run changed nothing ($(wc -l < "$WORK/snap1.txt") state lines compared)"
rm -rf "$B"
df -h "$MNT"
umount_all || { echo "cannot unmount the image" >&2; exit 1; }
findmnt -rn -S "$P1" && { echo "still mounted" >&2; exit 1; }
e2fsck -f -n "$P1"

# ---- 5. shrink: minimum + headroom, zero the free space -------------------------------------
stamp "4/7 shrink filesystem (ext4 cannot go below its own minimum; see docs/IMAGE.md) to minimum + ${HEADROOM_MB} MiB"
e2fsck -f -y "$P1" || [ $? -le 1 ]
fsinfo "after customizing"
PART_BLK="$(( $(blockdev --getsize64 "$P1") / $(dumpe2fs -h "$P1" 2>/dev/null | awk -F: '/^Block size/{gsub(/ /,"",$2);print $2}') ))"
resize2fs -M "$P1"
fsinfo "after resize2fs -M"
BS="$(dumpe2fs -h "$P1" 2>/dev/null | awk -F: '/^Block size/{gsub(/ /,"",$2);print $2}')"
MINBLK="$(dumpe2fs -h "$P1" 2>/dev/null | awk -F: '/^Block count/{gsub(/ /,"",$2);print $2}')"
TARGET_BYTES=$(( (MINBLK * BS + HEADROOM_MB * 1048576 + 1048575) / 1048576 * 1048576 ))
if [ $(( TARGET_BYTES / BS )) -gt "$PART_BLK" ]; then
  echo "minimum + headroom does not fit the grown partition; using all of it (raise --grow-mb for more headroom)"
  TARGET_BYTES=$(( PART_BLK * BS / 1048576 * 1048576 ))
fi
resize2fs "$P1" "$(( TARGET_BYTES / BS ))"
mount "$P1" "$MNT"
( cat /dev/zero > "$MNT/.zero" 2>/dev/null || true ); sync; rm -f "$MNT/.zero"; sync   # make free space compressible
df -h "$MNT"
umount "$MNT"
e2fsck -f -n "$P1"
detach
END_SECTOR=$(( START_SECTOR + TARGET_BYTES / 512 - 1 ))
# Cut the image to partition end + backup GPT, then rewrite the table (same disk GUID, partition
# start/type/GUID/name; only the size changes). sfdisk puts the backup header at the new end.
truncate -s $(( (END_SECTOR + 1 + 33) * 512 )) "$IMG"
sfdisk --no-reread --no-tell-kernel -q "$IMG" <<T
label: gpt
label-id: $DISK_GUID
unit: sectors
first-lba: ${FIRST_LBA:-2048}

start=$START_SECTOR, size=$(( TARGET_BYTES / 512 )), type=$TYPE_GUID, uuid=$PART_GUID, name="$PART_NAME"
T
sfdisk --verify "$IMG"
sgdisk -v "$IMG"
ls -l "$IMG"

# ---- 6. verify ------------------------------------------------------------------------------
stamp "5/7 verify the final image"
"$HERE/verify-image.sh" --image "$IMG" --base-meta "$WORK/base.meta" --tag "$TAG" --board "$BOARD" \
  --tarball "$TARBALL" --summary "$WORK/verify-summary.md"

# ---- 7. compress, checksum ------------------------------------------------------------------
stamp "6/7 xz -T0 -$XZ_LEVEL"
RAW_SIZE="$(stat -c %s "$IMG")"; RAW_SHA="$(sha256sum "$IMG" | cut -d' ' -f1)"
xz -T0 -"$XZ_LEVEL" -f "$IMG"
mv "$IMG.xz" "$OUT/$NAME.img.xz"
( cd "$OUT" && sha256sum "$NAME.img.xz" > "$NAME.img.xz.sha256" )
XZ_SIZE="$(stat -c %s "$OUT/$NAME.img.xz")"
if [ "$XZ_SIZE" -gt "$MAX_ASSET" ]; then
  echo "ERROR: $NAME.img.xz is $XZ_SIZE bytes; GitHub release assets must be smaller than 2 GiB" >&2; exit 1
fi
XZ_SHA="$(cut -d' ' -f1 "$OUT/$NAME.img.xz.sha256")"
jq -n --arg name "$NAME" --arg tag "$TAG" --arg board "$BOARD" --arg base "$FILE" --arg bsha "$SHA" \
  --arg git "$GIT_SHA" --arg date "$BUILD_DATE" --arg xsha "$XZ_SHA" --argjson xsize "$XZ_SIZE" \
  --arg rsha "$RAW_SHA" --argjson rsize "$RAW_SIZE" \
  '{name:$name,tag:$tag,board:$board,base_image:$base,base_sha256:$bsha,git_sha:$git,build_date:$date,
    xz:{file:($name+".img.xz"),size:$xsize,sha256:$xsha},raw:{size:$rsize,sha256:$rsha}}' > "$OUT/$NAME.json"
cat "$OUT/$NAME.json"
cp "$WORK/verify-summary.md" "$OUT/$NAME.verify.md"
stamp "done: $OUT/$NAME.img.xz ($(numfmt --to=iec "$XZ_SIZE"), raw $(numfmt --to=iec "$RAW_SIZE"))"
