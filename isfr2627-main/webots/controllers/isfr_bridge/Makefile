# isfr_bridge — publishes TIAGo's sensors and accepts motor commands over
# ZeroMQ. Instructor-owned controller; student code never edits this.
#
# cppzmq (zmq.hpp) and nlohmann/json are vendored under vendor/, so nothing
# else is required for either. libzmq itself (the C library) is handled
# differently per platform:
#
#   macOS: a prebuilt universal (arm64 + x86_64) static lib is vendored too,
#   at vendor/lib/macos/libzmq.a — see vendor/build_libzmq_macos.sh for why:
#   Homebrew's zeromq bottle is single-architecture, but Webots'
#   Makefile.include always links a universal binary on macOS with no
#   opt-out, so linking against the Homebrew bottle directly fails for
#   whichever architecture Homebrew did not build. Nothing needs installing.
#
#   Linux: apt install libzmq3-dev, found via pkg-config or the default
#   system search path.

CXX_SOURCES = isfr_bridge.cpp

INCLUDE += -Ivendor
CXXFLAGS += -std=c++17

UNAME := $(shell uname)

ifeq ($(UNAME),Darwin)
  LIBRARIES += $(CURDIR)/vendor/lib/macos/libzmq.a
else
  # Prefer pkg-config when present; otherwise a bare -lzmq is enough once
  # libzmq3-dev has put the library on the compiler's default search path.
  PKG_CONFIG_ZMQ := $(shell pkg-config --exists libzmq 2>/dev/null && echo yes)
  ifeq ($(PKG_CONFIG_ZMQ),yes)
    INCLUDE += $(shell pkg-config --cflags libzmq)
    LIBRARIES += $(shell pkg-config --libs libzmq)
  else
    LIBRARIES += -lzmq
  endif
endif

# On macOS, WEBOTS_HOME points at the .app bundle — CLAUDE.md documents
# this as the value to launch Webots and build isfr_bridge with — and
# Makefile.include's own include-path rules expect exactly that (they
# append /Contents/... themselves). But
# Makefile.include's *first* line, `include $(WEBOTS_HOME_PATH)/resources/
# Makefile.os.include`, is missing that same /Contents/ segment — a bug in
# the shipped file, not something to route around by changing WEBOTS_HOME
# itself, which would double up the /Contents/ that every later rule adds.
# WEBOTS_HOME_PATH is a separate variable Makefile.include only uses for
# that one include line (`?=`, so a value set before the include wins);
# pointing it at Contents/ here fixes just that line and nothing else.
ifeq ($(UNAME),Darwin)
  WEBOTS_HOME_PATH := $(WEBOTS_HOME)/Contents
endif

include $(firstword $(wildcard $(WEBOTS_HOME)/Contents/Resources/Makefile.include $(WEBOTS_HOME)/resources/Makefile.include))
