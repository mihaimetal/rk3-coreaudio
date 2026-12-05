# rk3-coreaudio — RigKontrol 3 audio driver for macOS (userspace)
#
# Targets:
#   make usbprobe   build the step-1 USB enumeration probe (tools/usbprobe.c)
#   make clean      remove build artifacts

CC      := clang
CFLAGS  := -Wall -Wextra -O2 -fobjc-arc -mmacosx-version-min=12.0
FRAMEWORKS := -framework CoreFoundation -framework IOKit

BUILD := build

PROTO_SRC := usb_iokit.c caiaq_protocol.c
STREAM_SRC := usb_iokit.c caiaq_protocol.c codec_mode2.c

# Sandboxed coreaudiod loads HAL plugins from the SYSTEM dir only (root:wheel),
# never ~/Library — confirmed empirically. install-probe uses sudo.
HAL_DIR := /Library/Audio/Plug-Ins/HAL
PROBE_BUNDLE := $(BUILD)/RK3SandboxProbe.driver
MIDI_PROBE_BUNDLE := $(BUILD)/RK3MidiProbe.driver
DRIVER_BUNDLE := $(BUILD)/RigKontrol3.driver
ENGINE_SRC := usb_iokit.c caiaq_protocol.c codec_mode2.c rk3_engine.c

.PHONY: hosttest hoststream all usbprobe handshake codectest stream epdump test clean \
        sandboxprobe install-probe uninstall-probe probe-log \
        midiprobe install-midi-probe uninstall-midi-probe midi-probe-log \
        driver install-driver uninstall-driver driver-log rk3midi rk3led \
        rk3monitor install uninstall \
        midihelper install-midihelper uninstall-midihelper midihelper-log

all: usbprobe handshake codectest stream epdump

usbprobe: $(BUILD)/usbprobe
handshake: $(BUILD)/handshake
codectest: $(BUILD)/codectest
stream: $(BUILD)/stream
epdump: $(BUILD)/epdump

$(BUILD)/stream: tools/stream.c $(STREAM_SRC) usb_iokit.h caiaq_protocol.h codec_mode2.h | $(BUILD)
	$(CC) $(CFLAGS) tools/stream.c $(STREAM_SRC) $(FRAMEWORKS) -o $@
	@echo "Built $@ — run ./build/stream <seconds> [--play] with the RK3 plugged in."

# Codec unit test — no hardware required.
test: $(BUILD)/codectest $(BUILD)/miditest
	./$(BUILD)/codectest
	./$(BUILD)/miditest

$(BUILD)/miditest: tools/miditest.c rk3_midi.c rk3_midi.h | $(BUILD)
	$(CC) $(CFLAGS) tools/miditest.c rk3_midi.c $(FRAMEWORKS) -framework CoreMIDI -o $@

$(BUILD)/codectest: tools/codectest.c codec_mode2.c codec_mode2.h | $(BUILD)
	$(CC) $(CFLAGS) tools/codectest.c codec_mode2.c -o $@

$(BUILD)/usbprobe: tools/usbprobe.c | $(BUILD)
	$(CC) $(CFLAGS) $< $(FRAMEWORKS) -o $@
	@echo "Built $@ — run it with the RigKontrol 3 plugged in."

$(BUILD)/handshake: tools/handshake.c $(PROTO_SRC) usb_iokit.h caiaq_protocol.h | $(BUILD)
	$(CC) $(CFLAGS) tools/handshake.c $(PROTO_SRC) $(FRAMEWORKS) -o $@
	@echo "Built $@ — run it with the RigKontrol 3 plugged in."

# Hardware direct-monitoring (EP1 0x0e) sweep tool — discovers the mode byte.
# Cannot run while the audio driver is streaming (shared USB interface).
rk3monitor: $(BUILD)/rk3monitor
$(BUILD)/rk3monitor: tools/rk3monitor.c $(PROTO_SRC) usb_iokit.h caiaq_protocol.h | $(BUILD)
	$(CC) $(CFLAGS) tools/rk3monitor.c $(PROTO_SRC) $(FRAMEWORKS) -o $@
	@echo "Built $@ — run ./build/rk3monitor with the RK3 plugged in (audio idle)."

# Standalone "RK3 controls -> MIDI" bridge (CoreMIDI virtual source).
# Cannot run while the audio driver is streaming (shared USB interface).
rk3midi: $(BUILD)/rk3midi
$(BUILD)/rk3midi: tools/rk3midi.c $(PROTO_SRC) rk3_midi.c \
		usb_iokit.h caiaq_protocol.h rk3_midi.h | $(BUILD)
	$(CC) $(CFLAGS) tools/rk3midi.c $(PROTO_SRC) rk3_midi.c \
		$(FRAMEWORKS) -framework CoreMIDI -o $@
	@echo "Built $@ — run ./build/rk3midi with the RK3 plugged in (audio idle)."

# Standalone RK3 LED / 7-segment display driver (sends EP1_CMD_WRITE_IO).
# Hardware-validation tool for the reverse-engineered control_state bit map.
# Cannot run while the audio driver is streaming (shared USB interface).
rk3led: $(BUILD)/rk3led
$(BUILD)/rk3led: tools/rk3led.c $(PROTO_SRC) \
		usb_iokit.h caiaq_protocol.h rk3_midi.h | $(BUILD)
	$(CC) $(CFLAGS) tools/rk3led.c $(PROTO_SRC) $(FRAMEWORKS) -o $@
	@echo "Built $@ — run ./build/rk3led --walk with the RK3 plugged in (audio idle)."

# User-space MIDI helper: owns the "RigKontrol 3" CoreMIDI source and turns the
# foot-control reports the audio engine relays over loopback UDP into MIDI. Runs
# alongside the audio driver (touches no USB). No proto/USB sources needed —
# rk3_midi.c uses caiaq_protocol.h only for the EP1_CMD_* constants (macros).
#   make midihelper            build ./build/rk3midihelper (run manually to test)
#   make install-midihelper    install to /usr/local/bin + load LaunchAgent
#   make uninstall-midihelper  unload LaunchAgent + remove
#   make midihelper-log        tail the helper's log
HELPER_PLIST := launchd/com.mihai.rk3.midihelper.plist
HELPER_AGENT := $(HOME)/Library/LaunchAgents/com.mihai.rk3.midihelper.plist

midihelper: $(BUILD)/rk3midihelper
$(BUILD)/rk3midihelper: tools/rk3midihelper.c rk3_midi.c \
		rk3_midi.h caiaq_protocol.h | $(BUILD)
	$(CC) $(CFLAGS) tools/rk3midihelper.c rk3_midi.c \
		$(FRAMEWORKS) -framework CoreMIDI -o $@
	@echo "Built $@ — run ./build/rk3midihelper while the RK3 audio driver streams."

# A LaunchAgent must be (un)loaded in the invoking user's GUI domain, NOT the
# root/system domain. If this target is run under sudo, launchctl run as root
# would target the wrong domain ("Load failed: 5") — so resolve the real user's
# uid via $SUDO_UID (set under sudo) and fall back to id -u, and use the modern
# bootstrap/bootout which take an explicit gui/<uid> domain. The plist is also
# chowned back to that user so a sudo run doesn't leave it root-owned.
install-midihelper: $(BUILD)/rk3midihelper
	sudo cp $(BUILD)/rk3midihelper /usr/local/bin/rk3midihelper
	sudo cp tools/rk3-reload-config tools/rk3-calibrate /usr/local/bin/
	sudo chmod +x /usr/local/bin/rk3-reload-config /usr/local/bin/rk3-calibrate
	mkdir -p $(HOME)/Library/LaunchAgents
	cp $(HELPER_PLIST) $(HELPER_AGENT)
	@uid=$${SUDO_UID:-$$(id -u)}; gid=$${SUDO_GID:-$$(id -g)}; \
	chown $$uid:$$gid $(HELPER_AGENT); \
	launchctl bootout gui/$$uid $(HELPER_AGENT) 2>/dev/null || true; \
	launchctl bootstrap gui/$$uid $(HELPER_AGENT) && \
	  echo "Loaded LaunchAgent in gui/$$uid. 'RigKontrol 3' MIDI source should now be present." || \
	  echo "launchctl bootstrap failed; run WITHOUT sudo: make install-midihelper"

uninstall-midihelper:
	@uid=$${SUDO_UID:-$$(id -u)}; \
	launchctl bootout gui/$$uid $(HELPER_AGENT) 2>/dev/null || true
	rm -f $(HELPER_AGENT)
	sudo rm -f /usr/local/bin/rk3midihelper
	sudo rm -f /usr/local/bin/rk3-reload-config /usr/local/bin/rk3-calibrate
	@echo "Uninstalled MIDI helper."

midihelper-log:
	@tail -n 50 /tmp/rk3midihelper.log 2>/dev/null || echo "(no log yet)"

# IOUSBHost transport experiment (small isoc requests on a dispatch queue).
# Needs the device free: sudo make uninstall-driver first.
hoststream: $(BUILD)/hoststream
$(BUILD)/hoststream: tools/hoststream.m codec_mode2.c codec_mode2.h | $(BUILD)
	$(CC) $(CFLAGS) tools/hoststream.m codec_mode2.c -framework Foundation \
		-framework IOKit -framework IOUSBHost -o $@

# The IOUSBHost engine (rk3_host.m) driven like the Core Audio plug-in drives it.
# Needs the device free: sudo make uninstall-driver first.
hosttest: $(BUILD)/hosttest
$(BUILD)/hosttest: tools/hosttest.m rk3_host.m rk3_host.h codec_mode2.c codec_mode2.h rk3_midi.h | $(BUILD)
	$(CC) $(CFLAGS) tools/hosttest.m rk3_host.m codec_mode2.c -framework Foundation \
		-framework IOKit -framework IOUSBHost -o $@

# Config-descriptor / isoc endpoint sync-type dump (no audio).
$(BUILD)/epdump: tools/epdump.c usb_iokit.c usb_iokit.h | $(BUILD)
	$(CC) $(CFLAGS) tools/epdump.c usb_iokit.c $(FRAMEWORKS) -o $@

# Exercises the installed RigKontrol3.driver (AUHAL bound to our device by UID).
iotest: $(BUILD)/iotest
$(BUILD)/iotest: tools/iotest.c | $(BUILD)
	$(CC) $(CFLAGS) tools/iotest.c -framework CoreFoundation \
		-framework CoreAudio -framework AudioToolbox -o $@

# ---- Step 4 de-risk: sandboxed-coreaudiod USB probe (HAL plugin bundle) ----
#
# Builds an AudioServerPlugin .driver that, when loaded by coreaudiod, attempts
# to open the RK3 USB interface and logs the result via os_log. See plugin/.
#   make install-probe   build + copy to ~/Library/Audio/Plug-Ins/HAL + restart coreaudiod
#   make probe-log       print the probe's os_log output from the last 2 min
#   make uninstall-probe remove it + restart coreaudiod
sandboxprobe: $(PROBE_BUNDLE)

$(PROBE_BUNDLE): plugin/sandbox_probe.c plugin/Info.plist | $(BUILD)
	rm -rf $(PROBE_BUNDLE)
	mkdir -p $(PROBE_BUNDLE)/Contents/MacOS
	cp plugin/Info.plist $(PROBE_BUNDLE)/Contents/Info.plist
	$(CC) $(CFLAGS) -bundle plugin/sandbox_probe.c \
		-framework CoreFoundation -framework CoreAudio -framework IOKit \
		-o $(PROBE_BUNDLE)/Contents/MacOS/RK3SandboxProbe
	codesign --force --sign - $(PROBE_BUNDLE) 2>/dev/null || true
	@echo "Built $(PROBE_BUNDLE)"

install-probe: $(PROBE_BUNDLE)
	sudo rm -rf $(HAL_DIR)/RK3SandboxProbe.driver
	sudo cp -R $(PROBE_BUNDLE) $(HAL_DIR)/
	@echo "Installed to $(HAL_DIR). Restarting coreaudiod..."
	sudo killall coreaudiod || true
	@echo "Wait ~3s, then: make probe-log"

uninstall-probe:
	sudo rm -rf $(HAL_DIR)/RK3SandboxProbe.driver
	sudo killall coreaudiod || true
	@echo "Uninstalled."

probe-log:
	log show --last 3m --predicate 'subsystem == "com.mihai.rk3.probe"' --info --debug

# ---- Phase-2 de-risk: can sandboxed coreaudiod publish a CoreMIDI source? ----
#   make install-midi-probe   build + copy to HAL dir + restart coreaudiod
#   make midi-probe-log       print the probe's os_log output
#   make uninstall-midi-probe remove it + restart coreaudiod
midiprobe: $(MIDI_PROBE_BUNDLE)

$(MIDI_PROBE_BUNDLE): plugin/midi_probe.c plugin/midi_probe.plist | $(BUILD)
	rm -rf $(MIDI_PROBE_BUNDLE)
	mkdir -p $(MIDI_PROBE_BUNDLE)/Contents/MacOS
	cp plugin/midi_probe.plist $(MIDI_PROBE_BUNDLE)/Contents/Info.plist
	$(CC) $(CFLAGS) -bundle plugin/midi_probe.c \
		-framework CoreFoundation -framework CoreAudio \
		-o $(MIDI_PROBE_BUNDLE)/Contents/MacOS/RK3MidiProbe
	codesign --force --sign - $(MIDI_PROBE_BUNDLE) 2>/dev/null || true
	@echo "Built $(MIDI_PROBE_BUNDLE)"

install-midi-probe: $(MIDI_PROBE_BUNDLE)
	sudo rm -rf $(HAL_DIR)/RK3MidiProbe.driver
	sudo cp -R $(MIDI_PROBE_BUNDLE) $(HAL_DIR)/
	sudo codesign --force --sign - $(HAL_DIR)/RK3MidiProbe.driver
	@echo "Installed to $(HAL_DIR). Restarting coreaudiod..."
	sudo killall coreaudiod || true
	@echo "Wait ~3s, then: make midi-probe-log"

uninstall-midi-probe:
	sudo rm -rf $(HAL_DIR)/RK3MidiProbe.driver
	sudo killall coreaudiod || true
	@echo "Uninstalled."

midi-probe-log:
	log show --last 3m --predicate 'subsystem == "com.mihai.rk3.midiprobe"' --info --debug

# ---- Step 4: the real RigKontrol 3 AudioServerPlugin device ----
#   make install-driver   build + copy to /Library/Audio/Plug-Ins/HAL + restart coreaudiod
#   make driver-log       print the driver's os_log output
#   make uninstall-driver remove it + restart coreaudiod
driver: $(DRIVER_BUNDLE)

$(DRIVER_BUNDLE): plugin/rk3_device.c plugin/rk3_device.plist rk3_host.m rk3_host.h \
		codec_mode2.c codec_mode2.h rk3_midi.h | $(BUILD)
	rm -rf $(DRIVER_BUNDLE)
	mkdir -p $(DRIVER_BUNDLE)/Contents/MacOS
	cp plugin/rk3_device.plist $(DRIVER_BUNDLE)/Contents/Info.plist
	$(CC) $(CFLAGS) -bundle plugin/rk3_device.c rk3_host.m codec_mode2.c \
		-framework CoreFoundation -framework CoreAudio -framework Foundation \
		-framework IOKit -framework IOUSBHost \
		-o $(DRIVER_BUNDLE)/Contents/MacOS/RigKontrol3
	codesign --force --sign - $(DRIVER_BUNDLE) 2>/dev/null || true
	@echo "Built $(DRIVER_BUNDLE)"

install-driver: $(DRIVER_BUNDLE)
	sudo rm -rf $(HAL_DIR)/RigKontrol3.driver
	sudo cp -R $(DRIVER_BUNDLE) $(HAL_DIR)/
	# Re-sign in place so the seal matches the exact installed bytes; without a
	# clean rm + this, a copy-over-existing leaves stale pages and the sandboxed
	# Core-Audio-Driver-Service helper is SIGKILLed at dlopen (Code Signature
	# Invalid / Invalid Page) even though `codesign -vv` reports "valid on disk".
	sudo codesign --force --sign - $(HAL_DIR)/RigKontrol3.driver
	@echo "Installed to $(HAL_DIR). Restarting coreaudiod..."
	sudo killall coreaudiod || true
	@echo "Wait ~3s, then check Audio MIDI Setup / 'make driver-log'."

uninstall-driver:
	sudo rm -rf $(HAL_DIR)/RigKontrol3.driver
	sudo killall coreaudiod || true
	@echo "Uninstalled."

# Convenience: build + install BOTH components (audio driver + MIDI helper).
# Helper first, so the coreaudiod restart in install-driver happens last. Works
# with or without a sudo prefix (both sub-targets resolve the user domain).
install: install-midihelper install-driver
	@echo "Driver + MIDI helper installed."

uninstall: uninstall-midihelper uninstall-driver
	@echo "Driver + MIDI helper removed."

driver-log:
	log show --last 3m --predicate 'subsystem == "com.mihai.rk3"' --info --debug

$(BUILD):
	mkdir -p $(BUILD)

clean:
	rm -rf $(BUILD)
