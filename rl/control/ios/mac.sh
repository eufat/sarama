#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# Builds the app as a Mac program (Catalyst), to look at it and test it without an iPhone or Xcode.
#   ios/mac.sh OUT.app              needs only Apple's command line tools
#   QUICK=-Onone ios/mac.sh OUT.app a slower program, built sooner
set -e
cd "$(dirname "$0")"
OUT=${1:-/tmp/Sarama.app}
SDK=$(xcrun --show-sdk-path --sdk macosx); IOS=$SDK/System/iOSSupport; T=arm64-apple-ios17.0-macabi
OBJ=$OUT.build; mkdir -p "$OUT/Contents/MacOS" "$OUT/Contents/Resources" "$OBJ"
clang++ -std=c++17 -O2 -target $T -isysroot "$SDK" -I ../core -I ../../${ROBOT:-mg996/clip/robot} -c Sarama/Engine.cpp -o "$OBJ/engine.o" &
swiftc ${QUICK:--O} -wmo -swift-version 5 -target $T -sdk "$SDK" -module-cache-path "$(dirname "$OUT")/sarama-module-cache" -Fsystem "$IOS/System/Library/Frameworks" -I "$IOS/usr/lib/swift" \
  -import-objc-header Sarama/Engine.h -module-name Sarama -parse-as-library ${MAIN:-Sarama/SaramaApp.swift} $(ls Sarama/*.swift | grep -v SaramaApp) -c -o "$OBJ/app.o"
wait
swiftc -target $T -sdk "$SDK" -Fsystem "$IOS/System/Library/Frameworks" -L "$IOS/usr/lib/swift" "$OBJ/app.o" "$OBJ/engine.o" -lc++ -o "$OUT/Contents/MacOS/Sarama"
cp Sarama/robot-*.bin "$OUT/Contents/Resources/"
cat > "$OUT/Contents/Info.plist" <<'P'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>CFBundleIdentifier</key><string>org.sarama.control.mac</string><key>CFBundleName</key><string>Sarama</string>
<key>CFBundleExecutable</key><string>Sarama</string><key>CFBundlePackageType</key><string>APPL</string>
<key>CFBundleShortVersionString</key><string>1.0</string><key>CFBundleVersion</key><string>1</string>
<key>LSMinimumSystemVersion</key><string>14.0</string><key>UIDeviceFamily</key><array><integer>2</integer></array>
<key>NSLocalNetworkUsageDescription</key><string>To talk to the robot over its own Wi-Fi.</string>
</dict></plist>
P
codesign -s - -f "$OUT" 2>/dev/null
