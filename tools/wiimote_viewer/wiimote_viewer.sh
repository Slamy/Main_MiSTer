#!/bin/bash
# MiSTer's Scripts menu enables the framebuffer and releases input grabs.
SCRIPT_DIR=$(cd -- "$(dirname -- "$0")" && pwd) || exit 1
if [ ! -t 0 ]; then
    echo "Launch Wiimote Viewer from MiSTer's Scripts menu (fb_terminal=1)."
    exit 1
fi
if [ ! -x "$SCRIPT_DIR/.wiimote_viewer" ]; then
    echo "Missing viewer executable: $SCRIPT_DIR/.wiimote_viewer"
    exit 1
fi
"$SCRIPT_DIR/.wiimote_viewer"
