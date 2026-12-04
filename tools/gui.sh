#!/usr/bin/env bash
# Run a command that opens a window (MuJoCo viewer, OpenCV) from a VS Code terminal.
# VS Code installed as a snap leaks GTK / GIO variables that make GLFW and GTK windows crash
# ("GLib-GIO-ERROR ... schema ... antialiasing"): restore the desktop environment first.
#   tools/gui.sh .venv/bin/python -m g1d_sim --viewer
if [[ -n "${XDG_DATA_DIRS_VSCODE_SNAP_ORIG:-}" ]]; then
    export XDG_DATA_DIRS="$XDG_DATA_DIRS_VSCODE_SNAP_ORIG"
    export XDG_CONFIG_DIRS="${XDG_CONFIG_DIRS_VSCODE_SNAP_ORIG:-${XDG_CONFIG_DIRS:-}}"
    unset GSETTINGS_SCHEMA_DIR GTK_EXE_PREFIX GTK_PATH GTK_IM_MODULE_FILE GDK_PIXBUF_MODULE_FILE \
          GDK_PIXBUF_MODULEDIR GIO_MODULE_DIR LOCPATH
fi
exec "$@"
