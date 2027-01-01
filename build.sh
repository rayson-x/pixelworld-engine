#!/bin/sh
# Builds the library for Godot and puts it where the addon looks for it (addon/pixelworld/bin/).
#   ./build.sh                       for this machine, quickly, to work on
#   ./build.sh macos windows android ios linux     as it is given out
# What each one needs:
#   macos     rustup target add aarch64-apple-darwin x86_64-apple-darwin
#   windows   rustup target add x86_64-pc-windows-gnu, and mingw-w64 when not on Windows
#   android   rustup target add aarch64-linux-android, cargo install cargo-ndk, ANDROID_NDK_HOME
#   ios       rustup target add aarch64-apple-ios, Xcode
#   linux     on Linux
set -e
cd "$(dirname "$0")"
bin=addon/pixelworld/bin
out=${CARGO_TARGET_DIR:-target}
put() { mkdir -p "$(dirname "$2")"; cp "$1" "$2.new"; mv "$2.new" "$2"; echo "$2"; }
release() { cargo build -p pixelworld --release --target "$1"; }
[ $# -gt 0 ] || set -- here
for what in "$@"; do
	case $what in
	here)
		cargo build -p pixelworld
		case $(uname -s) in
		Darwin) put "$out/debug/libpixelworld.dylib" $bin/macos/debug/libpixelworld.dylib ;;
		Linux) put "$out/debug/libpixelworld.so" $bin/linux/libpixelworld.so ;;
		*) put "$out/debug/pixelworld.dll" $bin/windows/pixelworld.dll ;;
		esac ;;
	macos)
		release aarch64-apple-darwin
		release x86_64-apple-darwin
		lipo -create -output "$out/libpixelworld.dylib" "$out/aarch64-apple-darwin/release/libpixelworld.dylib" "$out/x86_64-apple-darwin/release/libpixelworld.dylib"
		put "$out/libpixelworld.dylib" $bin/macos/libpixelworld.dylib ;;
	windows)
		release x86_64-pc-windows-gnu
		put "$out/x86_64-pc-windows-gnu/release/pixelworld.dll" $bin/windows/pixelworld.dll ;;
	android)
		cargo ndk -t arm64-v8a -P 29 build -p pixelworld --release
		put "$out/aarch64-linux-android/release/libpixelworld.so" $bin/android/arm64/libpixelworld.so ;;
	ios)
		release aarch64-apple-ios
		put "$out/aarch64-apple-ios/release/libpixelworld.dylib" $bin/ios/libpixelworld.dylib ;;
	linux)
		release x86_64-unknown-linux-gnu
		put "$out/x86_64-unknown-linux-gnu/release/libpixelworld.so" $bin/linux/libpixelworld.so ;;
	*) echo "no such platform: $what" >&2; exit 2 ;;
	esac
done
