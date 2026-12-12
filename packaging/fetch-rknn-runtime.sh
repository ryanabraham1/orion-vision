#!/usr/bin/env bash
# Downloads Rockchip's NPU runtime library (librknnrt.so, RKNN runtime 2.3.2, aarch64 Linux), which
# object detection needs, and verifies it against the pinned SHA-256.
#
#   sudo /opt/orion/share/fetch-rknn-runtime.sh            # on the coprocessor -> /opt/orion/lib
#   packaging/fetch-rknn-runtime.sh some/dir               # anywhere else
#
# The library is Rockchip's (closed source, their own licence: see
# https://github.com/airockchip/rknn-toolkit2/blob/v2.3.2/LICENSE). It is fetched from Rockchip's
# public repository; Orion Vision does not carry a copy unless a release was built with
# ORION_BUNDLE_RKNN_RUNTIME=1 (docs/OBJECT_DETECTION.md "Installing the runtime").
set -euo pipefail
RKNN_VERSION="2.3.2"
URL="https://raw.githubusercontent.com/airockchip/rknn-toolkit2/v${RKNN_VERSION}/rknpu2/runtime/Linux/librknn_api/aarch64/librknnrt.so"
SHA256="d31fc19c85b85f6091b2bd0f6af9d962d5264a4e410bfb536402ec92bac738e8"
DEST="${1:-/opt/orion/lib}"

ok() { [ -f "$1" ] && [ "$(sha256sum "$1" | cut -d' ' -f1)" = "$SHA256" ]; }
if ok "$DEST/librknnrt.so"; then
  echo "librknnrt.so $RKNN_VERSION is already in $DEST"
  exit 0
fi
mkdir -p "$DEST"
TMP="$(mktemp "$DEST/.librknnrt.XXXXXX")"
trap 'rm -f "$TMP"' EXIT
if command -v curl >/dev/null 2>&1; then
  curl -fsSL --retry 3 --connect-timeout 10 --max-time 300 -o "$TMP" "$URL"
elif command -v wget >/dev/null 2>&1; then
  wget -q --tries=3 --timeout=20 -O "$TMP" "$URL"
else
  echo "fetch-rknn-runtime: neither curl nor wget is installed" >&2
  exit 1
fi
if ! ok "$TMP"; then
  echo "fetch-rknn-runtime: the download does not match the pinned SHA-256 (got $(sha256sum "$TMP" | cut -d' ' -f1))" >&2
  exit 1
fi
chmod 644 "$TMP"
mv -f "$TMP" "$DEST/librknnrt.so"
trap - EXIT
echo "installed librknnrt.so $RKNN_VERSION in $DEST"
