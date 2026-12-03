#!/usr/bin/env bash
# Builds the pinned third-party static libraries (minimal OpenCV + libjpeg-turbo) into .deps/<triple>/.
#   scripts/bootstrap-deps.sh host      # native build for this machine
#   scripts/bootstrap-deps.sh aarch64   # cross build with zig (HYPERION_ZIG_TARGET selects libc)
set -euo pipefail
TRIPLE="${1:-host}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
. "$ROOT/scripts/env.sh"
PREFIX="$ROOT/.deps/$TRIPLE"; SRC="$ROOT/.deps/src"; BLD="$ROOT/.deps/build-$TRIPLE"
OPENCV_VER=4.12.0; JPEG_VER=3.1.0
mkdir -p "$SRC" "$BLD" "$PREFIX"
TC=()
[ "$TRIPLE" = aarch64 ] && TC=(-DCMAKE_TOOLCHAIN_FILE="$ROOT/cmake/aarch64-zig.cmake")
fetch() { [ -d "$SRC/$2" ] || { curl -fsSL "$1" | tar xz -C "$SRC"; }; }
fetch "https://github.com/libjpeg-turbo/libjpeg-turbo/archive/refs/tags/$JPEG_VER.tar.gz" "libjpeg-turbo-$JPEG_VER"
fetch "https://github.com/opencv/opencv/archive/refs/tags/$OPENCV_VER.tar.gz" "opencv-$OPENCV_VER"

if [ ! -f "$PREFIX/lib/libturbojpeg.a" ]; then
  cmake -S "$SRC/libjpeg-turbo-$JPEG_VER" -B "$BLD/jpeg" -G Ninja "${TC[@]}" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PREFIX" -DCMAKE_INSTALL_LIBDIR=lib \
    -DENABLE_SHARED=OFF -DENABLE_STATIC=ON -DWITH_JAVA=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON
  cmake --build "$BLD/jpeg" --target install
fi
if [ ! -f "$PREFIX/lib/cmake/opencv4/OpenCVConfig.cmake" ]; then
  cmake -S "$SRC/opencv-$OPENCV_VER" -B "$BLD/opencv" -G Ninja "${TC[@]}" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PREFIX" -DCMAKE_INSTALL_LIBDIR=lib \
    -DBUILD_LIST=core,imgproc,calib3d,features2d,flann,objdetect \
    -DBUILD_SHARED_LIBS=OFF -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF \
    -DBUILD_opencv_apps=OFF -DBUILD_DOCS=OFF -DBUILD_JAVA=OFF -DBUILD_opencv_python3=OFF \
    -DWITH_IPP=OFF -DWITH_ITT=OFF -DWITH_OPENCL=OFF -DWITH_PROTOBUF=OFF -DWITH_FFMPEG=OFF \
    -DWITH_GSTREAMER=OFF -DWITH_V4L=OFF -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_1394=OFF \
    -DWITH_OPENEXR=OFF -DWITH_JASPER=OFF -DWITH_OPENJPEG=OFF -DWITH_WEBP=OFF -DWITH_TIFF=OFF \
    -DWITH_PNG=OFF -DWITH_JPEG=OFF -DWITH_ADE=OFF -DWITH_QUIRC=OFF -DWITH_LAPACK=OFF -DWITH_EIGEN=OFF \
    -DWITH_OPENMP=OFF -DWITH_TBB=OFF -DWITH_PTHREADS_PF=ON -DBUILD_ZLIB=ON -DOPENCV_GENERATE_PKGCONFIG=OFF \
    -DOPENCV_ENABLE_NONFREE=OFF -DCV_TRACE=OFF -DBUILD_opencv_dnn=OFF -DENABLE_PRECOMPILED_HEADERS=OFF
  cmake --build "$BLD/opencv" --target install
fi
echo "deps ready in $PREFIX"
