#!/bin/sh
# Build isfr_bridge, the C++ Webots controller every ISFR world runs.
#
#   ./scripts/build-bridge.sh          # build (no-op if up to date)
#   ./scripts/build-bridge.sh clean    # arguments pass through to make
#
# Webots never compiles a controller on world open — the "Try to compile the
# C/C++ source code" line it prints is advice, not an action; only its built-in
# editor's Build menu runs make. So the bridge has to be built out of band.
# `webots <world>` from a shell that sourced scripts/webots-env.sh calls this
# first; run it by hand if you build or launch Webots another way.
set -e

# A script executed normally can trust $0 (unlike webots-env.sh, which is
# sourced and cannot). Resolve the repo root from it, symlinks and all, and
# export it so webots-env.sh below adopts it instead of re-deriving it.
ISFR_HOME="$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd -P)"
export ISFR_HOME

# webots-env.sh owns WEBOTS_HOME resolution and the diagnostics for a missing
# or bad install. `. ... || exit` because a sourced script's `return 1` comes
# back here rather than ending this one.
. "$ISFR_HOME/scripts/webots-env.sh" || exit $?

bridge_dir="$ISFR_HOME/webots/controllers/isfr_bridge"

if [ ! -x "$bridge_dir/isfr_bridge" ]; then
	echo "build-bridge: first build — compiling for x86_64 and arm64, this takes a minute" >&2
fi

exec make -C "$bridge_dir" "$@"
