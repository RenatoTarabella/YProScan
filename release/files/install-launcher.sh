#!/bin/sh
# Adds YProScan to the application menu of this user (no root needed).
# Run it from the folder where you extracted YProScan. Run it again if you move the folder.
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
APPS="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
ICONS="${XDG_DATA_HOME:-$HOME/.local/share}/icons/hicolor"
mkdir -p "$APPS" "$ICONS/256x256/apps" "$ICONS/scalable/apps"
cp "$DIR/icon/yproscan.png" "$ICONS/256x256/apps/yproscan.png"
cp "$DIR/icon/yproscan.svg" "$ICONS/scalable/apps/yproscan.svg"
cat > "$APPS/yproscan.desktop" <<DESKTOP
[Desktop Entry]
Type=Application
Name=YProScan
Comment=3D scanning with the Revopoint MetroY Pro
Exec="$DIR/YProScan"
Icon=yproscan
Terminal=false
Categories=Graphics;3DGraphics;
StartupWMClass=YProScan
DESKTOP
command -v update-desktop-database >/dev/null 2>&1 && update-desktop-database "$APPS" >/dev/null 2>&1 || true
command -v gtk-update-icon-cache >/dev/null 2>&1 && gtk-update-icon-cache -f -t "$ICONS" >/dev/null 2>&1 || true
echo "YProScan added to the application menu."
