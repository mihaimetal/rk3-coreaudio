# RK3 Mapper: MIDI mapping editor for the rk3-coreaudio helper in ../src
APP := build/RK3 Mapper.app
SWIFTFLAGS := -O -swift-version 5 -target arm64-apple-macos14.0

.PHONY: app test icon install clean

# Phony on purpose: the space in the bundle name can't be a make target.
app:
	rm -rf "$(APP)" && mkdir -p "$(APP)/Contents/MacOS" "$(APP)/Contents/Resources"
	cp Info.plist "$(APP)/Contents/"
	cp AppIcon.icns "$(APP)/Contents/Resources/"
	swiftc $(SWIFTFLAGS) -parse-as-library App.swift Config.swift -o "$(APP)/Contents/MacOS/RK3Mapper"
	codesign --force --sign - "$(APP)"

# Regenerate AppIcon.icns (checked in) from tools/makeicon.swift
icon:
	rm -rf build/AppIcon.iconset && mkdir -p build/AppIcon.iconset
	swift tools/makeicon.swift build/icon.png
	for s in 16 32 128 256 512; do \
		sips -z $$s $$s build/icon.png --out build/AppIcon.iconset/icon_$${s}x$${s}.png >/dev/null; \
		sips -z $$((s*2)) $$((s*2)) build/icon.png --out build/AppIcon.iconset/icon_$${s}x$${s}@2x.png >/dev/null; \
	done
	iconutil -c icns build/AppIcon.iconset -o AppIcon.icns

test:
	mkdir -p build && swiftc -swift-version 5 Config.swift tests/main.swift -o build/configtest && ./build/configtest

install: app
	rm -rf "/Applications/RK3 Mapper.app" && cp -R "$(APP)" /Applications/

clean:
	rm -rf build
