#!/bin/bash
set -euo pipefail
cd -- "$(dirname -- "$0")"

mode=${1:-build}
case "$mode" in
    build|test) ;;
    *) printf 'Usage: %s [build|test]\n' "$0" >&2; exit 2 ;;
esac

swiftc=$(xcrun --find swiftc)
flags=(-sdk "$(xcrun --sdk macosx --show-sdk-path)" -target "$(uname -m)-apple-macosx13.0" -swift-version 6 -parse-as-library)
usr=$(dirname "$(dirname "$swiftc")")

# Some Command Line Tools upgrades leave two SwiftBridging module maps in the same directory.
if [[ "$usr" == */CommandLineTools/usr && -f "$usr/include/swift/module.modulemap" && -f "$usr/include/swift/bridging.modulemap" ]]; then
    clean=$(mktemp -d "${TMPDIR:-/tmp}/daikin-swift.XXXXXX")
    trap 'rm -r -- "$clean"' EXIT
    mkdir -p "$clean/lib/swift" "$clean/include/swift"
    for item in "$usr"/lib/swift/* "$usr"/include/swift/*; do
        if [[ "$item" != "$usr/include/swift/module.modulemap" ]]; then
            ln -s "$item" "$clean/${item#"$usr/"}"
        fi
    done
    flags+=(-resource-dir "$clean/lib/swift")
fi

if [[ "$mode" == test ]]; then
    mkdir -p build
    "$swiftc" "${flags[@]}" Sources/AirSample.swift Sources/AirScale.swift Sources/AirWarnings.swift Sources/AirOTA.swift Tests/AirSampleTests.swift -o build/AirSampleTests
    build/AirSampleTests
else
    app=build/办公室空气检测.app
    mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources"
    "$swiftc" "${flags[@]}" -O -whole-module-optimization -module-name DaikinAir Sources/*.swift -o "$app/Contents/MacOS/DaikinAir"
    install -m 644 Resources/Info.plist "$app/Contents/Info.plist"
    install -m 644 Resources/DaikinAir.icns "$app/Contents/Resources/DaikinAir.icns"
    codesign --force --sign - --entitlements Resources/DaikinAir.entitlements "$app"
    codesign --verify --strict "$app"
    printf '%s/%s\n' "$PWD" "$app"
fi
