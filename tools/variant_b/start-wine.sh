#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "$0")/../.." && pwd)"
pilot="$root/local/variant-b"
portable="$pilot/build/wine-11.22-amd64-wow64/bin"
exe="$pilot/RoboterImport.exe"

if [[ ! -f "$exe" ]]; then
    printf 'Windows-Build fehlt: %s\n' "$exe" >&2
    exit 1
fi

export ROBOT_IMPORT_WINE_BRIDGE="$root/tools/variant_b/run-wine-ros-bridge.sh"
export WINEPREFIX="$pilot/wine-desktop-prefix"
export WINEDLLOVERRIDES="mscoree,mshtml="
if [[ -x "$portable/wine" && -x "$portable/wineserver" ]]; then
    unset WINEDLLPATH
    export WINELOADER="$portable/wine"
    export WINESERVER="$portable/wineserver"
    wine="$WINELOADER"
else
    wine="$(command -v wine)" || { printf 'Wine wurde nicht gefunden.\n' >&2; exit 1; }
fi

sample="${1:-$root/docs/lehre/Staeubli_Scara.stp}"
if [[ -f "$sample" ]]; then
    exec "$wine" "$exe" "$(realpath -- "$sample")"
fi
exec "$wine" "$exe"
