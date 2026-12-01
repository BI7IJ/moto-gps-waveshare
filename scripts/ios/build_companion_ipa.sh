#!/bin/bash
# Build an unsigned, unencrypted IPA of the 外设数据流 sensor app for
# user-side signing (SideStore / AltStore). Not a TestFlight or App Store build.
set -euo pipefail
repo_root="$(cd "$(dirname "$0")/../.." && pwd)"
output_dir="${1:-$repo_root/build/sideload-companion}"
mkdir -p "$output_dir"
output_dir="$(cd "$output_dir" && pwd)"
derived_dir="$output_dir/DerivedData"
staging_dir="$(mktemp -d)"
trap 'rm -rf "$staging_dir"' EXIT
xcodegen generate --spec "$repo_root/platforms/ios-companion/project.yml"
xcodebuild -project "$repo_root/platforms/ios-companion/PeripheralDataFlow.xcodeproj" \
  -scheme PeripheralDataFlow -configuration Release -destination 'generic/platform=iOS' \
  -derivedDataPath "$derived_dir" \
  CODE_SIGNING_ALLOWED=NO CODE_SIGNING_REQUIRED=NO DEVELOPMENT_TEAM= build
app_path="$derived_dir/Build/Products/Release-iphoneos/PeripheralDataFlow.app"
version="$(/usr/libexec/PlistBuddy -c 'Print : CFBundleShortVersionString' "$app_path/Info.plist")"
build_number="$(/usr/libexec/PlistBuddy -c 'Print : CFBundleVersion' "$app_path/Info.plist")"
mkdir -p "$staging_dir/Payload"
ditto "$app_path" "$staging_dir/Payload/PeripheralDataFlow.app"
ipa_path="$output_dir/PeripheralDataFlow-$version-$build_number-unsigned.ipa"
ditto -c -k --keepParent "$staging_dir/Payload" "$ipa_path"
python3 "$repo_root/scripts/ios/verify_companion_ipa.py" "$ipa_path"
(cd "$output_dir" && shasum -a 256 "$(basename "$ipa_path")" > SHA256SUMS.txt)
echo "Unsigned IPA: $ipa_path"
