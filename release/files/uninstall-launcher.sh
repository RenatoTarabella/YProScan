#!/bin/sh
# Removes YProScan from the application menu. Settings and scans are kept:
# delete ~/.config/YProScan and ~/.cache/YProScan as well to remove everything.
DATA="${XDG_DATA_HOME:-$HOME/.local/share}"
rm -f "$DATA/applications/yproscan.desktop" "$DATA/icons/hicolor/256x256/apps/yproscan.png" "$DATA/icons/hicolor/scalable/apps/yproscan.svg"
echo "YProScan removed from the application menu."
