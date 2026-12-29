#!/usr/bin/env bash
# Builds Route Arrows as a PengVIn mod, tests the finished library over a made-up host and game, and puts it together:
#     build/pengvin/route-arrows/     the mod's folder, to copy into PengVIn's mods folder
# It needs a C++17 compiler, the ViceHook SDK's inc/ (VICEHOOK_SDK, see ../build.sh) and PengVIn's source (PENGVIN_SOURCE;
# where none is named, the installed one's), for its mod headers.
if [ -z "$BUILD_WHILE_GAME_RUNS" ] && { pgrep -x wineserver || pgrep -x pengvin; } > /dev/null; then
    echo "wineserver or pengvin is running (the game may be up): not building." >&2
    exit 1
fi
P="$(cd "$(dirname "$0")" && pwd)" || exit 1
[ -f "$P/../build.local.sh" ] && . "$P/../build.local.sh"
V="${VICEHOOK_SDK:?set VICEHOOK_SDK to the ViceHook SDK folder, the one holding inc/}"
G="${PENGVIN_SOURCE:-$(ls -d "$HOME"/.local/share/PengVIn/versions/*/source 2> /dev/null | tail -n 1)}"
[ -f "$G/mods/sdk/include/pengvin_mod.hpp" ] || { echo "set PENGVIN_SOURCE to PengVIn's source folder" >&2; exit 1; }
CXX="${CXX:-g++}"
B="$P/../build/pengvin"
M="$B/route-arrows"
mkdir -p "$M" "$B/try Ä" || exit 1
rm -f "$M/RouteArrows.so" "$B/try Ä"/RouteArrows.{ini,log}
FLAGS=(-std=c++17 -O2 -Wall -Wextra -I"$P" -isystem "$V/inc" -isystem "$G/crates/pengvin-mod/include" -isystem "$G/mods/sdk/include")

compile() {  # flags for the library as PengVIn's own tool sets them; no warning is expected
    "$CXX" "${FLAGS[@]}" -Wno-format-truncation -fPIC -shared -fvisibility=hidden -fvisibility-inlines-hidden -fno-gnu-unique -s \
        "-ffile-prefix-map=$P/=" -Wl,-z,defs,-z,now,-z,relro "-Wl,--version-script=$P/exports.map" "$P/route_arrows.cpp" -o "$B/built.so" 2>&1 | tee "$B/compiled.txt"
    [ "${PIPESTATUS[0]}" = 0 ] && [ ! -s "$B/compiled.txt" ]
}
compile || { echo "FAILED: it does not compile cleanly" >&2; exit 1; }
exports="$(nm -D --defined-only "$B/built.so" | awk '{ print $3 }')"
[ "$exports" = pengvin_mod_entry ] || { echo "FAILED: it exports $exports" >&2; exit 1; }
"$CXX" "${FLAGS[@]}" -w -g -rdynamic "$P/test_pengvin.cpp" -o "$B/test_pengvin" -ldl -pthread &&
    "$B/test_pengvin" "$B/built.so" "$B/try Ä" || { echo "FAILED: test_pengvin" >&2; exit 1; }
cp "$P/mod.toml" "$P/../LICENSE" "$P/../THIRD-PARTY-NOTICES.txt" "$M/" && mv "$B/built.so" "$M/RouteArrows.so" || exit 1
echo "built $M: $(stat -c %s "$M/RouteArrows.so") bytes, $(sha256sum < "$M/RouteArrows.so" | cut -c1-64)"
