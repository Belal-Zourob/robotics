#!/bin/sh
# Rebuilds vendor/lib/macos/libzmq.a and vendor/zmq.h.
#
# Why this exists: Homebrew's zeromq bottle is single-architecture (arm64 on
# Apple Silicon, x86_64 on Intel), but Webots' Makefile.include always links
# a universal (arm64 + x86_64) controller binary on macOS with no opt-out.
# Linking a controller against the Homebrew bottle therefore fails for
# whichever architecture Homebrew did not build. Building libzmq ourselves
# for both architectures and combining them with lipo sidesteps that
# entirely — the resulting static library needs nothing installed on a
# student's machine at all, matching how reveal.js, KaTeX and (in this same
# directory) cppzmq and nlohmann/json are vendored for the same reason:
# works offline, no environment-specific toolchain gap.
#
# CURVE security (which needs libsodium) is disabled: irrelevant for a
# bridge that only ever listens on 127.0.0.1.
#
# Run this again only if bumping the libzmq version. Needs cmake.
#
#   sh vendor/build_libzmq_macos.sh

set -e
VERSION=4.3.5
HERE="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

cd "$WORK"
curl -fsSL "https://github.com/zeromq/libzmq/releases/download/v$VERSION/zeromq-$VERSION.tar.gz" \
	-o zeromq.tar.gz
tar xzf zeromq.tar.gz
cd "zeromq-$VERSION"

for ARCH in arm64 x86_64; do
	cmake -S . -B "build-$ARCH" -G "Unix Makefiles" \
		-DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
		-DCMAKE_OSX_ARCHITECTURES="$ARCH" \
		-DCMAKE_OSX_DEPLOYMENT_TARGET=12.0 \
		-DCMAKE_BUILD_TYPE=Release \
		-DBUILD_SHARED=OFF -DBUILD_STATIC=ON \
		-DBUILD_TESTS=OFF -DWITH_DOCS=OFF \
		-DWITH_LIBSODIUM=OFF -DENABLE_CURVE=OFF \
		-DWITH_PERF_TOOL=OFF
	cmake --build "build-$ARCH" -j 4
done

mkdir -p "$HERE/lib/macos"
lipo -create -output "$HERE/lib/macos/libzmq.a" build-arm64/lib/libzmq.a build-x86_64/lib/libzmq.a
cp include/zmq.h "$HERE/zmq.h"
lipo -info "$HERE/lib/macos/libzmq.a"
echo "vendored libzmq $VERSION (universal) into $HERE"
