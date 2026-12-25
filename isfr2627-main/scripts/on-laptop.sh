#!/bin/bash
# Run a command and keep its Webots and matplotlib windows on the laptop screen, without
# taking the keyboard focus from the window you are working in.
#
#   scripts/on-laptop.sh webots --mode=realtime webots/worlds/project_apartment.wbt
#   scripts/on-laptop.sh .venv/bin/python -m project.view
#
# Webots ignores the position in its own settings and opens on whichever screen is in use,
# so only the window manager can do this. It gets a small script (KDE on X11) that is
# removed when the command ends; no setting changes. LAPTOP_SCREEN names the screen
# (default eDP-1), see `xrandr --listmonitors`.

screen="${LAPTOP_SCREEN:-eDP-1}"
kwin() { qdbus org.kde.KWin /Scripting "org.kde.kwin.Scripting.$1" "${@:2}"; }

# "... 2560/344x1440/215+0+0  eDP-1" -> 0 0
read -r left top < <(xrandr --listmonitors | awk -v s="$screen" \
	'$NF == s { split($3, p, "+"); print p[2], p[3] }')
if [ -z "$top" ]; then
	echo "on-laptop: screen $screen is not on, so nothing is started" >&2
	exit 1
fi

source "$(dirname -- "${BASH_SOURCE[0]}")/webots-env.sh" >/dev/null || exit 1

rules=$(mktemp --suffix=.js)
name="on-laptop-$$"
trap 'kwin unloadScript "$name" >/dev/null; rm -f "$rules"' EXIT
cat > "$rules" <<JS
function ours(c) { return /webots|matplotlib/i.test(String(c.resourceClass)); }
var current = workspace.activeClient, previous = null;
workspace.clientActivated.connect(function (c) {
	if (c && c !== current) { previous = current; current = c; }
});
workspace.clientAdded.connect(function (c) {
	if (!ours(c)) return;
	for (var i = 0; i < workspace.numScreens; i++) {
		var area = workspace.clientArea(KWin.ScreenArea, i, workspace.currentDesktop);
		if (area.x === $left && area.y === $top) workspace.sendClientToScreen(c, i);
	}
	// Whoever works in Webots itself keeps its dialogs in front.
	var back = current === c ? previous : current;
	if (back && !ours(back)) workspace.activeClient = back;
});
JS
if ! id=$(kwin loadScript "$rules" "$name") || [ "${id:--1}" -lt 0 ] || ! kwin start; then
	echo "on-laptop: the window manager did not take the script, so nothing is started" >&2
	exit 1
fi

set -m # its own process group, so stopping this script stops all the command started
"$@" &
trap 'kill -- -$! 2>/dev/null' INT TERM
wait $!
code=$?
wait $! 2>/dev/null # a signal ends the first wait before the command has stopped
exit $code
