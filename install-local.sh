#!/bin/bash
# Builds and installs for this user only, without root: the programs in ~/.local/bin, an entry in the
# application menu and an icon on the desktop. Run it again to update. --uninstall removes them.
set -euo pipefail
cd "$(dirname "$0")"
prefix="$HOME/.local"
desktop="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
entry="$prefix/share/applications/lio-sam-viewer.desktop"
icon="$desktop/lio-sam-viewer.desktop"
refresh() { update-desktop-database "$prefix/share/applications" 2>/dev/null || true; }

if [ "${1:-}" = "--uninstall" ]; then
  rm -fv "$prefix/bin/lio-sam-offline" "$prefix/bin/lio-sam-viewer" "$entry" "$icon" \
    "$prefix/share/icons/hicolor/scalable/apps/lio-sam-viewer.svg"
  refresh
  exit
fi

cmake -S . -B build-install -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DCMAKE_INSTALL_PREFIX="$prefix"
cmake --build build-install -j "${JOBS:-4}"
if [ ! -x build-install/plugins/viewer/lio-sam-viewer ]; then
  echo "The viewer was not built. Install qtbase5-dev and libvtk9-qt-dev, then run this again." >&2
  exit 1
fi
cmake --install build-install
refresh
# Without a desktop folder there is nowhere to put the icon; the menu entry still works.
if [ -d "$desktop" ] && [ "$desktop" != "$HOME" ]; then
  install -m 755 "$entry" "$icon"
  gio set "$icon" metadata::trusted true 2>/dev/null || true  # GNOME asks before starting it otherwise
  echo "Desktop icon: $icon"
fi
echo "Installed. Start LIO-SAM Viewer from the desktop or the application menu, or run $prefix/bin/lio-sam-viewer"
