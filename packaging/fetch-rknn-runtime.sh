#!/usr/bin/env bash
# Downloads Rockchip's NPU runtime library (librknnrt.so, RKNN runtime 2.3.2, aarch64 Linux), which
# object detection needs, and Rockchip's licence text for it, and verifies both against pinned
# SHA-256 sums.
#
#   sudo /opt/orion/share/fetch-rknn-runtime.sh            # on the coprocessor -> /opt/orion/lib
#   packaging/fetch-rknn-runtime.sh some/dir               # anywhere else (scripts/package.sh)
#
# The library is Rockchip's (closed source, their own licence, saved next to it as
# librknnrt.LICENSE.txt). It comes from Rockchip's public repository, airockchip/rknn-toolkit2.
# Orion releases carry a copy (scripts/package.sh runs this script); this script is also installed
# on the coprocessor for releases built without it (docs/OBJECT_DETECTION.md "Installing the
# runtime").
set -euo pipefail
RKNN_VERSION="2.3.2"
BASE="https://raw.githubusercontent.com/airockchip/rknn-toolkit2/v${RKNN_VERSION}"
URL="$BASE/rknpu2/runtime/Linux/librknn_api/aarch64/librknnrt.so"
SHA256="d31fc19c85b85f6091b2bd0f6af9d962d5264a4e410bfb536402ec92bac738e8"
LICENSE_URL="$BASE/LICENSE"
LICENSE_SHA256="d846f57d942c7dfdca7b8b54f9e8bb39e1e226790dc4f5ee205d6fd678961720"
DEST="${1:-/opt/orion/lib}"

ok() { [ -f "$1" ] && [ "$(sha256sum "$1" | cut -d' ' -f1)" = "$2" ]; }
download() {   # download URL FILE
  if command -v curl >/dev/null 2>&1; then
    curl -fsSL --retry 3 --connect-timeout 10 --max-time 300 -o "$2" "$1"
  elif command -v wget >/dev/null 2>&1; then
    wget -q --tries=3 --timeout=20 -O "$2" "$1"
  else
    echo "fetch-rknn-runtime: neither curl nor wget is installed" >&2
    return 1
  fi
}
fetch() {      # fetch URL SHA256 NAME: download to a temporary file, verify, move into place
  local tmp
  tmp="$(mktemp "$DEST/.rknn.XXXXXX")"
  if ! download "$1" "$tmp"; then rm -f "$tmp"; return 1; fi
  if ! ok "$tmp" "$2"; then
    echo "fetch-rknn-runtime: $3 does not match the pinned SHA-256 (got $(sha256sum "$tmp" | cut -d' ' -f1))" >&2
    rm -f "$tmp"
    return 1
  fi
  chmod 644 "$tmp"
  mv -f "$tmp" "$DEST/$3"
}

mkdir -p "$DEST"
if ok "$DEST/librknnrt.so" "$SHA256"; then
  echo "librknnrt.so $RKNN_VERSION is already in $DEST"
else
  fetch "$URL" "$SHA256" librknnrt.so
  echo "installed librknnrt.so $RKNN_VERSION in $DEST"
fi
# The licence text travels with the library. On the coprocessor a failure here is only a note;
# scripts/package.sh refuses to build a release without it.
if ! ok "$DEST/librknnrt.LICENSE.txt" "$LICENSE_SHA256"; then
  fetch "$LICENSE_URL" "$LICENSE_SHA256" librknnrt.LICENSE.txt ||
    echo "fetch-rknn-runtime: could not download Rockchip's licence text ($LICENSE_URL)" >&2
fi
