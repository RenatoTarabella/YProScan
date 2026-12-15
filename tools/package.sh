#!/bin/bash
# Pacchetto di rilascio di YProScan per Linux x86-64: app autonoma (con .NET dentro), README, licenze, launcher.
# Uso: tools/package.sh <versione>   ->   dist/YProScan-<versione>-linux-x64.tar.gz
set -euo pipefail
VER="${1:?versione, es. 0.1.0-alpha}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/dist"
mkdir -p "$OUT"
for RID in ${RIDS:-linux-x64}; do   # ARM64: RIDS="linux-x64 linux-arm64" (mai provato su ARM)
ARCH=${RID#linux-}
STAGE="$OUT/YProScan-$VER-$ARCH"
rm -rf "$STAGE"
mkdir -p "$STAGE"
# un solo eseguibile: .NET, librerie native e piani laser di partenza dentro (al primo avvio le parti native si
# estraggono in ~/.net); compresso
systemd-run --user --scope -q -p MemoryMax=6G -p MemorySwapMax=0 -p CPUQuota=400% nice \
  dotnet publish "$ROOT/src/MetroYPro.App" -c Release -r "$RID" --self-contained true -m:4 \
  -p:PublishSingleFile=true -p:IncludeNativeLibrariesForSelfExtract=true -p:IncludeAllContentForSelfExtract=true \
  -p:EnableCompressionInSingleFile=true \
  -p:Version="${VER%%-*}" -p:InformationalVersion="$VER" -p:DebugType=none -p:DebugSymbols=false \
  -p:SatelliteResourceLanguages=en -o "$STAGE" | grep -E " error |Error\(s\)|-> .*$ARCH" || true
test -x "$STAGE/YProScan"
# niente file di sviluppo nel pacchetto
find "$STAGE" -name "*.pdb" -delete
# icona e script del menu
mkdir -p "$STAGE/icon"
cp "$ROOT/src/MetroYPro.App/Assets/app.svg" "$STAGE/icon/yproscan.svg"
cp "$ROOT/src/MetroYPro.App/Assets/app-256.png" "$STAGE/icon/yproscan.png"
install -m755 "$ROOT/release/files/install-launcher.sh" "$ROOT/release/files/uninstall-launcher.sh" "$STAGE/"
cp "$ROOT/README.md" "$ROOT/LICENSE" "$STAGE/"
echo "$VER" > "$STAGE/VERSION"
# licenze dei componenti di terzi: dai pacchetti NuGet usati (project.assets.json della pubblicazione)
mkdir -p "$STAGE/licenses"
python3 - "$ROOT/src/MetroYPro.App/obj/project.assets.json" "$ROOT/src/MetroYPro.Core/obj/project.assets.json" "$STAGE/licenses" <<'PY'
import json, os, sys, glob, re
out = sys.argv[-1]
pk = os.path.expanduser('~/.nuget/packages')
seen = {}
for a in sys.argv[1:-1]:
    j = json.load(open(a))
    for k, v in j['libraries'].items():
        if v.get('type') != 'package':
            continue
        name, ver = k.split('/')
        seen[name.lower()] = (name, ver)
lines = []
for low, (name, ver) in sorted(seen.items()):
    d = os.path.join(pk, low, ver.lower())
    nuspec = glob.glob(os.path.join(d, '*.nuspec'))
    lic = ''
    if nuspec:
        t = open(nuspec[0], encoding='utf-8', errors='replace').read()
        m = re.search(r'<license type="expression">([^<]+)</license>', t)
        lic = m.group(1) if m else ''
        if not lic:
            m = re.search(r'<licenseUrl>([^<]+)</licenseUrl>', t)
            lic = m.group(1) if m else 'see package'
    files = [f for f in glob.glob(os.path.join(d, '*')) if re.search(r'(licen[cs]e|notice|third.?party)', os.path.basename(f), re.I) and os.path.isfile(f)]
    for f in files:
        dst = os.path.join(out, f'{name}-{os.path.basename(f)}')
        if not dst.lower().endswith(('.txt', '.md')):
            dst += '.txt'
        open(dst, 'wb').write(open(f, 'rb').read())
    cr = ''
    if nuspec:
        m = re.search(r'<copyright>([^<]+)</copyright>', open(nuspec[0], encoding='utf-8', errors='replace').read())
        cr = m.group(1).strip() if m else ''
    lines.append(f'{name} {ver}: {lic}' + (f'  ({cr})' if cr else ''))
MIT = '''MIT License

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
documentation files (the "Software"), to deal in the Software without restriction, including without limitation the
rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit
persons to whom the Software is furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the
Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE
WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
'''
open(os.path.join(out, 'MIT.txt'), 'w').write(MIT)
ap = '/usr/share/licenses/spdx/Apache-2.0.txt'
if os.path.exists(ap):
    open(os.path.join(out, 'Apache-2.0.txt'), 'w').write(open(ap).read())
open(os.path.join(out, 'THIRD-PARTY.txt'), 'w').write(
    'YProScan includes the following components, each under its own licence.\n'
    'The .NET runtime is included under the MIT licence (https://github.com/dotnet/runtime).\n'
    'OpenCV, inside the OpenCvSharp native library, is under the Apache 2.0 licence (https://opencv.org/license/).\n\n'
    + 'Licence texts: MIT.txt and Apache-2.0.txt in this folder.\n\n'
    + '\n'.join(lines) + '\n')
print('\n'.join(lines))
PY
# .NET runtime: licenza dal pacchetto del runtime, se c'e'
RT=$(ls -d ~/.nuget/packages/microsoft.netcore.app.runtime.linux-x64/10.* 2>/dev/null | sort -V | tail -1 || true)
[ -n "$RT" ] && for f in "$RT"/LICENSE* "$RT"/THIRD-PARTY-NOTICES*; do [ -f "$f" ] && cp "$f" "$STAGE/licenses/dotnet-runtime-$(basename "$f").txt"; done
(cd "$OUT" && tar -czf "YProScan-$VER-linux-$ARCH.tar.gz" "YProScan-$VER-$ARCH" \
  && sha256sum "YProScan-$VER-linux-$ARCH.tar.gz" > "YProScan-$VER-linux-$ARCH.tar.gz.sha256")
du -sh "$OUT/YProScan-$VER-linux-$ARCH.tar.gz"

# ---------- AppImage e .deb (come Runebrace): stessa app, due involucri ----------
# AppImage: un file solo, gira ovunque; per il doppio click vuole libfuse2.
# .deb: si installa, compare nel menu, non dipende da FUSE (Debian, Ubuntu, Mint).
[ "$ARCH" = x64 ] || continue
APPIMAGETOOL="${APPIMAGETOOL:-$HOME/rb-pack/appimagetool}"
DESKTOP() {
  cat <<DESK
[Desktop Entry]
Type=Application
Name=YProScan
GenericName=3D Scanner
Comment=3D scanning with the Revopoint MetroY Pro
Exec=$1
Icon=yproscan
Terminal=false
Categories=Graphics;3DGraphics;
StartupWMClass=YProScan
StartupNotify=true
DESK
}
if [ -x "$APPIMAGETOOL" ]; then
  APPDIR="$OUT/AppDir"
  rm -rf "$APPDIR"
  mkdir -p "$APPDIR/usr/bin" "$APPDIR/usr/share/applications" "$APPDIR/usr/share/icons/hicolor/256x256/apps" \
           "$APPDIR/usr/share/icons/hicolor/scalable/apps" "$APPDIR/usr/share/doc/yproscan"
  cp "$STAGE/YProScan" "$APPDIR/usr/bin/YProScan"
  cp "$STAGE/icon/yproscan.png" "$APPDIR/usr/share/icons/hicolor/256x256/apps/yproscan.png"
  cp "$STAGE/icon/yproscan.svg" "$APPDIR/usr/share/icons/hicolor/scalable/apps/yproscan.svg"
  cp "$STAGE/icon/yproscan.png" "$APPDIR/yproscan.png"
  cp -r "$STAGE/LICENSE" "$STAGE/README.md" "$STAGE/licenses" "$APPDIR/usr/share/doc/yproscan/"
  DESKTOP YProScan > "$APPDIR/usr/share/applications/yproscan.desktop"
  cp "$APPDIR/usr/share/applications/yproscan.desktop" "$APPDIR/yproscan.desktop"
  cat > "$APPDIR/AppRun" <<'RUN'
#!/bin/sh
HERE="$(dirname "$(readlink -f "$0")")"
exec "$HERE/usr/bin/YProScan" "$@"
RUN
  chmod +x "$APPDIR/AppRun" "$APPDIR/usr/bin/YProScan"
  # appimagetool e' esso stesso un AppImage: senza FUSE si estrae da solo e gira lo stesso
  ARCH=x86_64 "$APPIMAGETOOL" --appimage-extract-and-run "$APPDIR" "$OUT/YProScan-$VER-x86_64.AppImage" > "$OUT/appimage.log" 2>&1 \
    || { tail -5 "$OUT/appimage.log"; exit 1; }
  rm -rf "$APPDIR"
  (cd "$OUT" && sha256sum "YProScan-$VER-x86_64.AppImage" > "YProScan-$VER-x86_64.AppImage.sha256")
  du -sh "$OUT/YProScan-$VER-x86_64.AppImage"
else
  echo "manca appimagetool ($APPIMAGETOOL): niente AppImage"
fi
if command -v dpkg-deb >/dev/null; then
  DEBVER="${VER//-/\~}"                       # 0.1.0-alpha -> 0.1.0~alpha (viene prima della 0.1.0 vera)
  DEB="$OUT/deb"
  rm -rf "$DEB"
  mkdir -p "$DEB/DEBIAN" "$DEB/opt/yproscan" "$DEB/usr/bin" "$DEB/usr/share/applications" \
           "$DEB/usr/share/icons/hicolor/256x256/apps" "$DEB/usr/share/icons/hicolor/scalable/apps" "$DEB/usr/share/doc/yproscan"
  install -m755 "$STAGE/YProScan" "$DEB/opt/yproscan/YProScan"
  cp "$STAGE/icon/yproscan.png" "$DEB/usr/share/icons/hicolor/256x256/apps/yproscan.png"
  cp "$STAGE/icon/yproscan.svg" "$DEB/usr/share/icons/hicolor/scalable/apps/yproscan.svg"
  cp -r "$STAGE/README.md" "$STAGE/licenses" "$DEB/usr/share/doc/yproscan/"
  cp "$STAGE/LICENSE" "$DEB/usr/share/doc/yproscan/copyright"
  DESKTOP yproscan > "$DEB/usr/share/applications/yproscan.desktop"
  printf '#!/bin/sh\nexec /opt/yproscan/YProScan "$@"\n' > "$DEB/usr/bin/yproscan"
  chmod 755 "$DEB/usr/bin/yproscan"
  SIZE_KB=$(du -sk "$DEB" | cut -f1)
  cat > "$DEB/DEBIAN/control" <<CTRL
Package: yproscan
Version: $DEBVER
Section: graphics
Priority: optional
Architecture: amd64
Installed-Size: $SIZE_KB
Depends: libgtk-3-0t64 | libgtk-3-0, libfontconfig1
Maintainer: ${YPROSCAN_MAINTAINER:?set YPROSCAN_MAINTAINER, e.g. "Name <email>"}
Homepage: https://github.com/RenatoTarabella/YProScan
Description: 3D scanning on Linux for the Revopoint MetroY Pro
 Connects to the Revopoint MetroY Pro over its Wi-Fi network, scans in Cross,
 Parallel, Single Line and Full Field modes, and exports point clouds and meshes.
 Self-contained: it carries its own runtime. Not affiliated with Revopoint.
CTRL
  dpkg-deb --build --root-owner-group "$DEB" "$OUT/yproscan_${VER}_amd64.deb" >/dev/null
  rm -rf "$DEB"
  (cd "$OUT" && sha256sum "yproscan_${VER}_amd64.deb" > "yproscan_${VER}_amd64.deb.sha256")
  du -sh "$OUT/yproscan_${VER}_amd64.deb"
else
  echo "manca dpkg-deb: niente .deb"
fi
done
