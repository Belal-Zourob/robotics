#!/bin/sh
# Intelligent Systems for Robotics — course environment.
#
# Source this (do not execute it) before running any example, exercise or
# controller. Afterwards both `import controller` and `import isfr` work from
# any directory:
#
#   source scripts/webots-env.sh
#
# WEBOTS_HOME is mandatory: Webots' own Python bindings read os.environ['WEBOTS_HOME']
# directly in controller/wb.py to locate libController, and raise KeyError without it.

# Locate the repository root so the `isfr` package is importable.
# Override by exporting ISFR_HOME before sourcing.
if [ -z "$ISFR_HOME" ]; then
	# A sourced script cannot use $0 — in bash it holds the shell's name, not
	# this file's path — and each shell exposes the file being sourced
	# differently, so resolve the root per shell.
	#
	# Changing directory inside a $(...) here is unsafe: prompt setups routinely
	# run something on every directory change that writes to stdout — a `cd`
	# wrapper that echoes the new path, or a zsh `chpwd` hook (fired even in a
	# subshell) that prints it (often ~-abbreviated) or runs `ls`. That output is
	# captured alongside pwd and glued to it with a newline, making ISFR_HOME a
	# two-line string that fails the marker check below.
	#
	# So: bash reaches the real `cd`/`pwd` via `builtin`, bypassing a function
	# wrapper (bash has no chpwd-style hook that fires in a subshell); zsh
	# resolves the path with modifiers, changing no directory at all, so neither
	# a wrapper nor a chpwd hook runs. Note zsh's `command cd` is not a fix — it
	# runs the external /usr/bin/cd, which changes only a child process. All
	# three branches yield a symlink-resolved path (`:A`, `pwd -P`).
	if [ -n "$ZSH_VERSION" ]; then
		ISFR_HOME="${${(%):-%x}:A:h:h}"
	elif [ -n "$BASH_VERSION" ]; then
		ISFR_HOME="$(CDPATH= builtin cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && builtin pwd -P)"
	else
		# No reliable path to this file; assume the repository root is the working
		# directory, which the marker check below then verifies. `command cd` here
		# does invoke the POSIX cd builtin rather than an external.
		ISFR_HOME="$(CDPATH= command cd -- "$PWD/scripts/.." && command pwd -P)"
	fi
	export ISFR_HOME
fi

# Fail before exporting anything, so a bad guess never leaves a half-set shell.
# Unset first: a wrong value left in the environment would defeat the retry this
# message asks for, because the block above short-circuits when it is set.
if [ ! -f "$ISFR_HOME/isfr/__init__.py" ]; then
	echo "webots-env: not an isfr checkout: $ISFR_HOME" >&2
	echo "webots-env: source this from the repository, or export ISFR_HOME=/path/to/isfr first." >&2
	unset ISFR_HOME
	return 1 2>/dev/null || exit 1
fi

# Override by exporting WEBOTS_HOME before sourcing, e.g. on Linux:
#   export WEBOTS_HOME=/usr/local/webots
if [ -z "$WEBOTS_HOME" ]; then
	case "$(uname -s)" in
		Darwin) WEBOTS_HOME=/Applications/Webots.app ;;
		Linux)  WEBOTS_HOME=/usr/local/webots ;;
	esac
	export WEBOTS_HOME
fi

if [ ! -d "$WEBOTS_HOME" ]; then
	echo "webots-env: WEBOTS_HOME does not exist: $WEBOTS_HOME" >&2
	echo "webots-env: install Webots, or export WEBOTS_HOME before sourcing this file." >&2
	return 1 2>/dev/null || exit 1
fi

# macOS nests everything under Contents/; Linux does not.
if [ -d "$WEBOTS_HOME/Contents" ]; then
	_wb_root="$WEBOTS_HOME/Contents"
	_wb_bin="$_wb_root/MacOS"
else
	_wb_root="$WEBOTS_HOME"
	_wb_bin="$_wb_root/bin"
fi

# `webots` and `webots-controller` are not on PATH by default.
export PATH="$_wb_bin:$PATH"
# ${VAR:+:$VAR} rather than :$VAR — appending to an unset variable would leave a
# trailing colon, and an empty path entry means "the current directory".
export DYLD_LIBRARY_PATH="$_wb_root/lib/controller${DYLD_LIBRARY_PATH:+:$DYLD_LIBRARY_PATH}"
export LD_LIBRARY_PATH="$_wb_root/lib/controller${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

# Wrap `webots` so launching it always builds isfr_bridge first. Webots does not
# compile a controller on world open (only its editor's Build menu does), so
# without this a fresh checkout opens every world with no bridge: isfr.robot then
# times out against the <generic> controller with nothing to point at the cause.
# Set ISFR_SKIP_BRIDGE_BUILD=1 to bypass, e.g. to open an unrelated sample world
# while the bridge is mid-change.
#
# The wrapper also fixes a macOS-only launch bug: the GUI binary derives its
# install directory from argv[0], ignoring WEBOTS_HOME. Called as a bare PATH
# name ("webots some.wbt") argv[0] carries no directory, Webots falls back to
# $HOME, cannot find $HOME/Contents/Resources/, and Qt aborts with
#   Could not find the Qt platform plugin "cocoa" in ""
# Calling the absolute path forces an absolute argv[0]. On Linux argv[0] is a
# non-issue; `command webots` there reaches the PATH entry added above, past this
# function. webots-controller reads WEBOTS_HOME and needs neither fix.
webots() {
	if [ -z "$ISFR_SKIP_BRIDGE_BUILD" ]; then
		"$ISFR_HOME/scripts/build-bridge.sh" || return $?
	fi
	if [ -d "$WEBOTS_HOME/Contents" ]; then
		"$WEBOTS_HOME/Contents/MacOS/webots" "$@"
	else
		command webots "$@"
	fi
}

# Skip entries already present, so re-sourcing in one shell does not grow the
# path. Listed Webots-first so that ISFR_HOME, prepended last, ends up first.
for _isfr_p in "$_wb_root/lib/controller/python" "$ISFR_HOME"; do
	case ":$PYTHONPATH:" in
		*":$_isfr_p:"*) ;;
		*) PYTHONPATH="$_isfr_p${PYTHONPATH:+:$PYTHONPATH}" ;;
	esac
done
export PYTHONPATH

unset _wb_root _wb_bin _isfr_p

echo "webots-env: WEBOTS_HOME=$WEBOTS_HOME ISFR_HOME=$ISFR_HOME"
