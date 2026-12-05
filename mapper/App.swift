// RK3 Mapper: edits the rk3-coreaudio MIDI mapping, replacing NI Controller Editor.
import SwiftUI
import CoreMIDI
import UniformTypeIdentifiers

// MARK: - Helper process (src/tools/rk3midihelper.c)

enum Helper {
    static let label = "com.mihai.rk3.midihelper"
    static let calPort: UInt16 = 17892   // RK3_CTL_UDP_PORT in src/rk3_midi.h
    static let calSeconds = 6.5          // helper captures for RK3_CAL_MS = 6000

    // Same as src/tools/rk3-reload-config: SIGHUP makes the helper re-read midi.conf.
    static func reload() -> Bool {
        run("/bin/launchctl", ["kill", "HUP", "gui/\(getuid())/\(label)"]) ||
            run("/usr/bin/pkill", ["-HUP", "-x", "rk3midihelper"])
    }

    static func startCalibration(_ p: Pedal) -> Bool {
        let fd = socket(AF_INET, SOCK_DGRAM, 0)
        guard fd >= 0 else { return false }
        defer { close(fd) }
        var a = sockaddr_in()
        a.sin_len = UInt8(MemoryLayout<sockaddr_in>.size)
        a.sin_family = sa_family_t(AF_INET)
        a.sin_port = calPort.bigEndian
        a.sin_addr.s_addr = inet_addr("127.0.0.1")
        let msg = Array("CAL \(p.axis)".utf8)
        let sent = withUnsafePointer(to: &a) {
            $0.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                sendto(fd, msg, msg.count, 0, $0, socklen_t(MemoryLayout<sockaddr_in>.size))
            }
        }
        return sent == msg.count
    }

    private static func run(_ path: String, _ args: [String]) -> Bool {
        let p = Process()
        p.executableURL = URL(fileURLWithPath: path)
        p.arguments = args
        p.standardOutput = FileHandle.nullDevice
        p.standardError = FileHandle.nullDevice
        guard (try? p.run()) != nil else { return false }
        p.waitUntilExit()
        return p.terminationStatus == 0
    }
}

// MARK: - Live view of the "RigKontrol 3" CoreMIDI source

final class MIDIMonitor: ObservableObject {
    static let sourceName = "RigKontrol 3"
    @Published var values: [String: Int] = [:]   // MsgType.key -> last value
    @Published var flash: Set<String> = []       // keys seen in the last 250 ms (tap pulses are value then rest)
    @Published var connected = false
    private var client = MIDIClientRef()
    private var port = MIDIPortRef()
    private var sources: [MIDIEndpointRef] = []

    init() {
        MIDIClientCreateWithBlock("RK3 Mapper" as CFString, &client) { [weak self] _ in
            DispatchQueue.main.async { self?.connect() }
        }
        MIDIInputPortCreateWithProtocol(client, "in" as CFString, ._1_0, &port) { [weak self] list, _ in
            let msgs = Self.messages(list)
            if !msgs.isEmpty { DispatchQueue.main.async { self?.apply(msgs) } }
        }
        connect()
    }

    private func connect() {
        sources.forEach { MIDIPortDisconnectSource(port, $0) }
        sources = (0..<MIDIGetNumberOfSources()).map(MIDIGetSource).filter { src in
            var name: Unmanaged<CFString>?
            MIDIObjectGetStringProperty(src, kMIDIPropertyDisplayName, &name)
            return (name?.takeRetainedValue() as String?)?.contains(Self.sourceName) == true
        }
        sources.forEach { MIDIPortConnectSource(port, $0, nil) }
        connected = !sources.isEmpty
    }

    private func apply(_ msgs: [(String, Int)]) {
        for (key, v) in msgs {
            values[key] = v
            flash.insert(key)
            DispatchQueue.main.asyncAfter(deadline: .now() + 0.25) { self.flash.remove(key) }
        }
    }

    // MIDI 1.0 channel and transport messages out of a UMP event list, as (MsgType.key, value).
    static func messages(_ list: UnsafePointer<MIDIEventList>) -> [(String, Int)] {
        let wordsPerType = [1, 1, 1, 2, 2, 4, 1, 1, 2, 2, 2, 3, 3, 4, 4, 4]
        var out: [(String, Int)] = []
        for pkt in list.unsafeSequence() {
            let n = Int(pkt.pointee.wordCount)
            withUnsafeBytes(of: pkt.pointee.words) { raw in
                let w = raw.bindMemory(to: UInt32.self)
                var i = 0
                while i < n {
                    let word = w[i]
                    let d1 = Int((word >> 8) & 0x7F), d2 = Int(word & 0x7F)
                    if word >> 28 == 0x2 {
                        switch (word >> 20) & 0xF {
                        case 0x8: out.append((MsgType.note.key(d1), 0))
                        case 0x9: out.append((MsgType.note.key(d1), d2))
                        case 0xA: out.append((MsgType.polyat.key(d1), d2))
                        case 0xB: out.append((MsgType.cc.key(d1), d2))
                        case 0xC: out.append((MsgType.program.key(0), d1))
                        case 0xD: out.append((MsgType.chanat.key(0), d1))
                        case 0xE: out.append((MsgType.pitchbend.key(0), d1 | d2 << 7))
                        default: break
                        }
                    } else if word >> 28 == 0x1 {
                        switch (word >> 16) & 0xFF {
                        case 0xF2: out.append((MsgType.songpos.key(0), d1 | d2 << 7))
                        case 0xFA: out.append((MsgType.start.key(0), 1))
                        case 0xFB: out.append((MsgType.continue.key(0), 1))
                        case 0xFC: out.append((MsgType.stop.key(0), 1))
                        default: break
                        }
                    }
                    i += wordsPerType[Int(word >> 28)]
                }
            }
        }
        return out
    }
}

extension MsgType {
    /// Key of this message in MIDIMonitor: the type, plus the number where there is one.
    func key(_ number: Int) -> String { hasNumber ? "\(rawValue)\(number)" : rawValue }
}

// MARK: - App state

enum Control: Hashable { case button(Int), pedal(Pedal) }

@MainActor
final class AppModel: ObservableObject {
    let midi = MIDIMonitor()
    @Published var config = RK3Config.load()
    @Published var saved = RK3Config.load()
    @Published var status = ""
    @Published var calibrating: Pedal?
    @Published var selected = Control.button(0)

    var dirty: Bool { config != saved }

    func save() {
        do {
            try config.save()
            config = RK3Config.load()   // show values clamped the same way the file has them
            saved = config
            status = Helper.reload() ? "Saved and applied" : "Saved. The MIDI helper isn't running, so it applies on next start."
        } catch {
            status = "Save failed: \(error.localizedDescription)"
        }
    }

    func revert() {
        config = RK3Config.load()
        saved = config
        status = "Reverted to the saved mapping"
    }

    func resetDefaults() {
        config = RK3Config()
        status = "Defaults loaded. Save to apply them."
    }

    // Templates are mappings saved next to midi.conf. Opening one replaces the
    // controls and keeps this pedal's calibration, which belongs to the hardware.
    private func adopt(_ t: RK3Config, _ name: String) {
        var t = t
        for p in Pedal.allCases where t.jackSwitch[p] == nil && config.jackSwitch[p] == nil {
            t.pedals[p]!.calibMin = config.pedals[p]!.calibMin
            t.pedals[p]!.calibMax = config.pedals[p]!.calibMax
        }
        config = t
        status = "Loaded \(name). Save to apply it."
    }

    func openTemplate() {
        let panel = NSOpenPanel()
        try? FileManager.default.createDirectory(at: RK3Config.templatesURL, withIntermediateDirectories: true)
        panel.directoryURL = RK3Config.templatesURL
        panel.allowedContentTypes = [.init(filenameExtension: "conf")!]
        guard panel.runModal() == .OK, let url = panel.url else { return }
        adopt(RK3Config.load(from: url), url.deletingPathExtension().lastPathComponent)
    }

    func saveTemplate() {
        let panel = NSSavePanel()
        try? FileManager.default.createDirectory(at: RK3Config.templatesURL, withIntermediateDirectories: true)
        panel.directoryURL = RK3Config.templatesURL
        panel.nameFieldStringValue = "Template.conf"
        panel.allowedContentTypes = [.init(filenameExtension: "conf")!]
        guard panel.runModal() == .OK, let url = panel.url else { return }
        do {
            try config.save(to: url)
            status = "Template saved as \(url.lastPathComponent)"
        } catch {
            status = "Save failed: \(error.localizedDescription)"
        }
    }

    func loadNIDefaults() {
        config = RK3Config.niDefaults(base: config)
        status = "Controller Editor's factory mapping loaded. Save to apply it."
    }

    func importNI() {
        let panel = NSOpenPanel()
        panel.message = "Choose a Controller Editor template (.ncg) or configuration (.ncs)"
        panel.allowedContentTypes = ["ncg", "ncs"].map { .init(filenameExtension: $0)! }
        guard panel.runModal() == .OK, let url = panel.url else { return }
        guard let data = try? Data(contentsOf: url), let t = RK3Config.importNI(data, base: config) else {
            status = "\(url.lastPathComponent) is not a Rig Kontrol 3 template"
            return
        }
        adopt(t, url.lastPathComponent)
    }

    // The helper captures raw min/max for 6 s and writes them into midi.conf itself.
    // Only that pedal's calibration is merged back, so unsaved edits survive.
    func calibrate(_ p: Pedal) {
        guard midi.connected, Helper.startCalibration(p) else {
            status = "Calibration needs the RK3 plugged in and the MIDI helper running"
            return
        }
        calibrating = p
        status = "Sweep the \(p.title.lowercased()) through its full travel a few times"
        Task {
            try? await Task.sleep(for: .seconds(Helper.calSeconds))
            calibrating = nil
            let disk = RK3Config.load().pedals[p]!
            let before = saved.pedals[p]!
            guard (disk.calibMin, disk.calibMax) != (before.calibMin, before.calibMax) else {
                status = "No change. Move the pedal through its full travel and try again."
                return
            }
            config.pedals[p]!.calibMin = disk.calibMin
            config.pedals[p]!.calibMax = disk.calibMax
            saved.pedals[p]!.calibMin = disk.calibMin
            saved.pedals[p]!.calibMax = disk.calibMax
            status = "\(p.title) calibrated: \(disk.calibMin) to \(disk.calibMax)"
        }
    }
}

// MARK: - App

final class AppDelegate: NSObject, NSApplicationDelegate {
    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
}

@main
struct RK3MapperApp: App {
    @NSApplicationDelegateAdaptor(AppDelegate.self) private var delegate
    @StateObject private var model = AppModel()

    var body: some Scene {
        Window("RK3 Mapper", id: "main") {
            ContentView(model: model, midi: model.midi)
                .preferredColorScheme(.dark)
                .tint(Theme.accent)
        }
        .defaultSize(width: 1120, height: 620)
        .commands {
            CommandGroup(replacing: .saveItem) {
                Button("Save & Apply") { model.save() }
                    .keyboardShortcut("s")
                    .disabled(!model.dirty)
                Button("Revert to Saved") { model.revert() }
                    .disabled(!model.dirty)
                Divider()
                Button("Open Template…") { model.openTemplate() }
                    .keyboardShortcut("o")
                Button("Save as Template…") { model.saveTemplate() }
                    .keyboardShortcut("s", modifiers: [.command, .shift])
                Button("Import Controller Editor Template…") { model.importNI() }
                Button("Load Controller Editor Defaults") { model.loadNIDefaults() }
                Divider()
                Button("Reset to Defaults") { model.resetDefaults() }
            }
        }
    }
}

enum Theme {
    static let accent = Color(red: 1.0, green: 0.29, blue: 0.23)
    static let canvasTop = Color(white: 0.17), canvasBottom = Color(white: 0.08)
    static let panel = Color(white: 0.115)
}

struct ContentView: View {
    @ObservedObject var model: AppModel
    @ObservedObject var midi: MIDIMonitor

    var body: some View {
        HStack(spacing: 0) {
            canvas
            Rectangle().fill(Color.black.opacity(0.6)).frame(width: 1)
            InspectorView(model: model, midi: midi).frame(width: 310)
        }
        .frame(minWidth: 960, minHeight: 520)
        .navigationSubtitle(midi.connected ? "Rig Kontrol 3 connected" : "Rig Kontrol 3 not connected")
        .toolbar {
            ToolbarItem {
                Button { model.revert() } label: { Label("Revert", systemImage: "arrow.uturn.backward") }
                    .help("Discard changes and reload the saved mapping")
                    .disabled(!model.dirty)
            }
            ToolbarItem {
                Button("Save & Apply") { model.save() }
                    .buttonStyle(.borderedProminent)
                    .help("Write the mapping and apply it to the pedal now")
                    .disabled(!model.dirty)
            }
        }
    }

    private var canvas: some View {
        GeometryReader { g in
            let scale = min((g.size.width - 80) / DeviceView.size.width,
                            (g.size.height - 120) / DeviceView.size.height, 1.5)
            DeviceView(config: model.config, midi: midi, selected: $model.selected)
                .scaleEffect(max(scale, 0.5))
                .frame(width: g.size.width, height: g.size.height)
        }
        .background(RadialGradient(colors: [Theme.canvasTop, Theme.canvasBottom],
                                   center: .center, startRadius: 40, endRadius: 700))
        .overlay(alignment: .bottom) { statusBar }
    }

    private var statusBar: some View {
        HStack(spacing: 8) {
            Circle().fill(midi.connected ? Color.green : Color.orange).frame(width: 8, height: 8)
            Text(midi.connected ? "Connected"
                 : "Not connected. Plug in the RK3. If it stays this way, check that the MIDI helper is installed.")
            Spacer()
            Text(model.status)
        }
        .font(.callout)
        .foregroundStyle(.secondary)
        .padding(.horizontal, 18).padding(.vertical, 12)
    }
}

// MARK: - Assign panel

struct InspectorView: View {
    @ObservedObject var model: AppModel
    @ObservedObject var midi: MIDIMonitor

    var body: some View {
        VStack(spacing: 0) {
            header
            Form {
                switch model.selected {
                case .button(let i): buttonSections($model.config.buttons[i])
                case .pedal(let p): pedalSections(p)
                }
                Section {
                    Picker("MIDI channel", selection: $model.config.channel) {
                        ForEach(1...16, id: \.self) { Text("\($0)").tag($0) }
                    }
                    Picker("Send to", selection: $model.config.output) {
                        ForEach(Output.allCases) { Text($0.title).tag($0) }
                    }
                    Picker("Display shows", selection: $model.config.display) {
                        ForEach(Display.allCases) { Text($0.title).tag($0) }
                    }
                } header: {
                    Text("All controls")
                } footer: {
                    Text("Controls send on this channel unless they have their own.")
                }
            }
            .formStyle(.grouped)
            .scrollContentBackground(.hidden)
        }
        .background(Theme.panel)
    }

    private var header: some View {
        let (icon, title, subtitle, chip): (String, String, String, String) = {
            switch model.selected {
            case .button(let i):
                let b = model.config.buttons[i]
                return ("circle.circle.fill", i == 8 ? "Toe switch" : "Switch \(i + 1)", i == 8 ? "Switch 9, under the treadle" : "Foot switch", b.type.chip(b.cc))
            case .pedal(let p):
                if let j = model.config.jackSwitch[p] { return ("circle.circle.fill", p.title, "Footswitch", j.type.chip(j.cc)) }
                return ("slider.vertical.3", p.title, "Expression pedal", model.config.pedals[p]!.chipText)
            }
        }()
        return HStack(spacing: 12) {
            Image(systemName: icon)
                .font(.system(size: 17, weight: .semibold))
                .foregroundStyle(Theme.accent)
                .frame(width: 38, height: 38)
                .background(Circle().fill(Theme.accent.opacity(0.14)))
            VStack(alignment: .leading, spacing: 2) {
                Text(title).font(.headline)
                Text(subtitle).font(.caption).foregroundStyle(.secondary)
            }
            Spacer()
            Text(chip)
                .font(.system(size: 12, weight: .semibold).monospacedDigit())
                .padding(.horizontal, 9).padding(.vertical, 4)
                .background(Capsule().fill(Color.white.opacity(0.08)))
        }
        .padding(.horizontal, 20).padding(.top, 18).padding(.bottom, 6)
    }

    private func channelPicker(_ ch: Binding<Int?>) -> some View {
        Picker("Channel", selection: ch) {
            Text("Global (\(model.config.channel))").tag(Int?.none)
            ForEach(1...16, id: \.self) { Text("\($0)").tag(Int?.some($0)) }
        }
    }

    // Modes a type can use: Note toggles or gates, Pitchbend has no Inc, and
    // messages without a value can only be triggered.
    private static func modes(for t: MsgType) -> [ButtonMode] {
        switch t {
        case .start, .continue, .stop, .off: [.trigger]
        case .note: [.momentary, .toggle, .hold, .tap]
        case .pitchbend, .songpos: [.momentary, .toggle, .trigger]
        default: ButtonMode.allCases
        }
    }

    @ViewBuilder private func buttonSections(_ b: Binding<ButtonMap>, hasLED: Bool = true) -> some View {
        let v = b.wrappedValue
        let top = v.type.maxValue
        Section {
            Picker("Type", selection: b.type) {
                ForEach(MsgType.allCases) { Text($0.title).tag($0) }
            }
            if v.type.hasNumber {
                NumberField(title: v.type == .cc ? "CC number" : "Note", value: b.cc)
            }
            if v.type.hasChannel { channelPicker(b.channel) }
            if v.type.hasValue {
                Picker("Mode", selection: b.mode) {
                    ForEach(Self.modes(for: v.type)) { Text($0.title).tag($0) }
                }
            }
        } footer: {
            Text(v.type == .off ? "The switch sends nothing." : !v.type.hasValue ? "Sent once on each press." : Self.help[v.mode]!)
        }
        .onChange(of: v.type) { _, t in
            if !Self.modes(for: t).contains(b.wrappedValue.mode) { b.wrappedValue.mode = Self.modes(for: t)[0] }
            if b.wrappedValue.value > t.maxValue || t.maxValue != top { b.wrappedValue.value = t.maxValue }
            if b.wrappedValue.max > t.maxValue || t.maxValue != top { b.wrappedValue.max = t.maxValue }
        }
        if v.type.hasValue {
            Section("Values") {
                if v.mode == .inc {
                    NumberField(title: "From", value: b.min, range: 0...top)
                    NumberField(title: "To", value: b.max, range: 0...top)
                    NumberField(title: "Step", value: b.step, range: -127...127)
                    Toggle("Wrap around", isOn: b.wrap)
                } else {
                    NumberField(title: v.mode == .trigger ? "Value" : "On value", value: b.value, range: 0...top)
                    if v.mode != .trigger {
                        NumberField(title: "Off value", value: b.rest, range: 0...top)
                    }
                }
                if [.toggle, .trigger, .inc].contains(v.mode) {
                    Picker("Action on", selection: b.onUp) {
                        Text("Down").tag(false)
                        Text("Up").tag(true)
                    }
                }
            }
        }
        if v.mode == .hold || v.mode == .tap, v.type.hasNumber {
            Section("Long press") {
                LabeledContent(v.type == .cc ? "CC number" : "Note") {
                    TextField("", value: b.longCC, format: .number, prompt: Text("none"))
                        .labelsHidden().multilineTextAlignment(.trailing)
                        .textFieldStyle(.roundedBorder).frame(width: 64)
                }
                NumberField(title: "Hold time (ms)", value: b.timeMs, range: 1...10000, step: 50)
            }
        }
        if v.type != .off && hasLED {
            Section {
                Picker("LED on", selection: b.ledIn) {
                    Text("For MIDI out").tag(false)
                    Text("For MIDI in").tag(true)
                }
            } footer: {
                Text(v.ledIn
                     ? "The LED shows what the host last sent back for this control, so it follows changes made on screen."
                     : "The LED shows the switch's own state. The host can still set a toggle by sending the same message back.")
            }
        }
    }

    private static let help: [ButtonMode: String] = [
        .momentary: "Sends the on value on press and the off value on release.",
        .toggle: "Each press flips between the on and off values.",
        .trigger: "Sends the value on each press. Nothing on release.",
        .inc: "Each press adds the step to the last value, within the range.",
        .hold: "Works like Gate, and also sends the long-press number when held past the hold time.",
        .tap: "A quick tap sends the number. Holding past the hold time sends the long-press number instead.",
    ]

    @ViewBuilder private func pedalSections(_ p: Pedal) -> some View {
        let m = Binding(get: { model.config.pedals[p]! }, set: { model.config.pedals[p] = $0 })
        let v = m.wrappedValue
        let top = v.type.maxValue
        let hasSwitch = Binding(get: { m.wrappedValue.switchCC != nil },
                                set: { m.wrappedValue.switchCC = $0 ? 64 : nil })
        let outMax = Binding(get: { m.wrappedValue.outMax ?? top },
                             set: { m.wrappedValue.outMax = $0 == top ? nil : $0 })
        let isSwitch = Binding(get: { model.config.jackSwitch[p] != nil },
                               set: { model.config.jackSwitch[p] = $0 ? ButtonMap(mode: .toggle, cc: 64) : nil })
        if p != .treadle {
            Section {
                Toggle("A footswitch is plugged in", isOn: isSwitch)
            } footer: {
                Text("Treats this jack as one more switch. Start with the footswitch released: the helper takes the first reading as the released position.")
            }
        }
        if isSwitch.wrappedValue {
            buttonSections(Binding(get: { model.config.jackSwitch[p] ?? ButtonMap(cc: 64) },
                                   set: { model.config.jackSwitch[p] = $0 }), hasLED: false)
        } else {
            pedalBody(p, m, top: top, outMax: outMax, hasSwitch: hasSwitch)
        }
    }

    @ViewBuilder private func pedalBody(_ p: Pedal, _ m: Binding<PedalMap>, top: Int, outMax: Binding<Int>,
                                        hasSwitch: Binding<Bool>) -> some View {
        let v = m.wrappedValue
        Section {
            Picker("Type", selection: m.type) {
                ForEach(MsgType.pedalTypes) { Text($0.title).tag($0) }
            }
            if v.enabled {
                if v.type.hasNumber { NumberField(title: v.type == .cc ? "CC number" : "Note", value: m.cc) }
                channelPicker(m.channel)
                NumberField(title: "Heel value", value: m.outMin, range: 0...top)
                NumberField(title: "Toe value", value: outMax, range: 0...top)
                LabeledContent("Live") {
                    let live = midi.values[v.type.key(v.cc)] ?? 0
                    HStack(spacing: 8) {
                        // Drawn by hand: ProgressView eases to each new value and trails the pedal.
                        Capsule().fill(Color.white.opacity(0.12))
                            .overlay(alignment: .leading) {
                                Capsule().fill(Theme.accent).frame(width: 96 * Double(min(live, top)) / Double(top))
                            }
                            .frame(width: 96, height: 5)
                        Text("\(live)").monospacedDigit().foregroundStyle(.secondary).frame(width: 44, alignment: .trailing)
                    }
                }
            }
        } footer: {
            if v.enabled { Text("A heel value above the toe value inverts the pedal.") }
        }
        .onChange(of: v.type) { _, t in
            m.wrappedValue.outMax = nil
            if m.wrappedValue.outMin > t.maxValue { m.wrappedValue.outMin = 0 }
        }
        Section {
            NumberField(title: "Minimum", value: m.calibMin, range: 0...65535)
            NumberField(title: "Maximum", value: m.calibMax, range: 0...65535)
            NumberField(title: "Dead zone (%)", value: m.dead, range: 0...40)
            Button {
                model.calibrate(p)
            } label: {
                Label(model.calibrating == p ? "Sweep the pedal now…" : "Calibrate…", systemImage: "scope")
                    .frame(maxWidth: .infinity)
            }
            .disabled(model.calibrating != nil)
        } header: {
            Text("Calibration")
        } footer: {
            Text("Raw sensor readings at the two ends of the pedal's travel. Calibrate measures them for 6 seconds. The dead zone is the part of the travel at each end that already counts as the end.")
        }
        Section {
            Toggle("Send an on/off CC too", isOn: hasSwitch)
            if hasSwitch.wrappedValue {
                NumberField(title: "CC number", value: Binding(get: { m.wrappedValue.switchCC ?? 64 },
                                                               set: { m.wrappedValue.switchCC = $0 }))
                NumberField(title: "Turns on at", value: m.son)
                NumberField(title: "Turns off below", value: m.soff)
            }
        } header: {
            Text("On/off switch")
        }
    }
}

struct NumberField: View {
    let title: String
    @Binding var value: Int
    var range = 0...127
    var step = 1

    var body: some View {
        LabeledContent(title) {
            HStack(spacing: 4) {
                TextField("", value: $value, format: .number.grouping(.never))
                    .labelsHidden().multilineTextAlignment(.trailing)
                    .textFieldStyle(.roundedBorder).frame(width: 64)
                Stepper("", value: $value, in: range, step: step).labelsHidden()
            }
        }
        .onChange(of: value) { _, v in
            let c = min(max(v, range.lowerBound), range.upperBound)
            if c != v { value = c }
        }
    }
}

extension PedalMap {
    var chipText: String { enabled ? type.chip(cc) : (switchCC.map { "SW \($0)" } ?? "Off") }
}

// MARK: - Device drawing (laid out like NI Controller Editor's RK3 view)

struct DeviceView: View {
    static let size = CGSize(width: 630, height: 312)
    static let cell = CGSize(width: 104, height: 116)
    // As printed on the hardware: the top row doubles as Guitar Rig shortcuts.
    static let labels = ["1", "2", "3", "4", "5 / PREV", "6 / NEXT", "7 / TUNER", "8 / TAP", "9"]

    let config: RK3Config
    @ObservedObject var midi: MIDIMonitor
    @Binding var selected: Control

    var body: some View {
        VStack(alignment: .leading, spacing: 0) {
            jacks.padding(.leading, 118)
            HStack(spacing: 10) {
                VStack(spacing: 8) {
                    HStack(spacing: 8) {
                        ForEach(4..<8, id: \.self) { switchCell($0) }
                    }
                    HStack(spacing: 8) {
                        ForEach(0..<4, id: \.self) { switchCell($0) }
                    }
                }
                treadle
            }
            .padding(14)
            .background(chassis(radius: 14))
        }
        .frame(width: Self.size.width, height: Self.size.height)
        .shadow(color: .black.opacity(0.55), radius: 24, y: 14)
        .animation(.easeOut(duration: 0.12), value: selected)
    }

    private func chassis(radius: CGFloat, topOnly: Bool = false) -> some View {
        let shape = UnevenRoundedRectangle(topLeadingRadius: radius, bottomLeadingRadius: topOnly ? 0 : radius,
                                           bottomTrailingRadius: topOnly ? 0 : radius, topTrailingRadius: radius,
                                           style: .continuous)
        return shape
            .fill(LinearGradient(colors: [Color(white: 0.27), Color(white: 0.18)], startPoint: .top, endPoint: .bottom))
            .overlay(shape.stroke(LinearGradient(colors: [Color.white.opacity(0.22), Color.black.opacity(0.5)],
                                                 startPoint: .top, endPoint: .bottom), lineWidth: 1))
    }

    // The two rear expression jacks, labelled 2, Pedal, 1 in the original.
    private var jacks: some View {
        HStack(spacing: 18) {
            jack(.exp2, "EXP 2")
            jack(.exp1, "EXP 1")
        }
        .padding(.horizontal, 14).padding(.top, 8).padding(.bottom, 6)
        .background(chassis(radius: 10, topOnly: true))
    }

    private func jack(_ p: Pedal, _ name: String) -> some View {
        HStack(spacing: 7) {
            Circle().strokeBorder(Color(white: 0.55), lineWidth: 2)
                .background(Circle().fill(Color.black))
                .frame(width: 12, height: 12)
            Text(name).font(.system(size: 10, weight: .semibold)).foregroundStyle(.white.opacity(0.55))
            let text = config.jackSwitch[p].map { $0.type.chip($0.cc) } ?? config.pedals[p]!.chipText
            Chip(text: text, selected: selected == .pedal(p), dimmed: text == "Off")
        }
        .contentShape(Rectangle())
        .onTapGesture { selected = .pedal(p) }
    }

    private func switchCell(_ i: Int) -> some View {
        let b = config.buttons[i]
        let lit = isLit(b)
        return Well(selected: selected == .button(i)) {
            VStack(spacing: 8) {
                HStack {
                    Text(Self.labels[i]).font(.system(size: 11, weight: .bold, design: .rounded))
                        .foregroundStyle(.white.opacity(0.5))
                    Spacer()
                    LED(lit: lit)
                }
                .padding(.horizontal, 11)
                FootSwitch(pressed: lit)
                Chip(text: b.type.chip(b.cc), selected: selected == .button(i), dimmed: b.type == .off)
            }
        }
        .onTapGesture { selected = .button(i) }
    }

    // Switch 9 is the toe switch under the treadle, so it is drawn on the pedal.
    private var treadle: some View {
        let b = config.buttons[8]
        return TreadleView(
            level: level(.treadle),
            chip: config.pedals[.treadle]!.chipText,
            selected: selected == .pedal(.treadle),
            toeChip: b.type.chip(b.cc),
            toeOff: b.type == .off,
            toeLit: isLit(b),
            toeSelected: selected == .button(8),
            onPedal: { selected = .pedal(.treadle) },
            onToe: { selected = .button(8) })
    }

    // Lit like the hardware LED in "for MIDI out": on while the control's last
    // value is above its off value, and for a moment after any message from it.
    private func isLit(_ b: ButtonMap) -> Bool {
        guard b.type != .off else { return false }
        let key = b.type.key(b.cc)
        if midi.flash.contains(key) { return true }
        guard b.type.hasValue, b.mode != .trigger, let v = midi.values[key] else { return false }
        return v > (b.mode == .inc ? b.min : min(b.rest, b.value))
    }

    private func level(_ p: Pedal) -> Double {
        let m = config.pedals[p]!
        guard m.enabled, let v = midi.values[m.type.key(m.cc)] else { return 0 }
        let lo = Double(m.outMin), hi = Double(m.outMax ?? m.type.maxValue)
        return hi == lo ? 0 : min(max((Double(v) - lo) / (hi - lo), 0), 1)
    }
}

struct Well<Content: View>: View {
    let selected: Bool
    @ViewBuilder var content: Content
    @State private var hover = false

    var body: some View {
        let shape = RoundedRectangle(cornerRadius: 9, style: .continuous)
        content
            .padding(.vertical, 10)
            .frame(width: DeviceView.cell.width, height: DeviceView.cell.height)
            .background(shape.fill(Color.black.opacity(hover || selected ? 0.2 : 0.32)))
            .overlay(shape.stroke(LinearGradient(colors: [Color.black.opacity(0.6), Color.white.opacity(0.1)],
                                                 startPoint: .top, endPoint: .bottom), lineWidth: 1))
            .overlay(shape.stroke(Theme.accent.opacity(selected ? 0.9 : 0), lineWidth: 1.5))
            .contentShape(shape)
            .onHover { hover = $0 }
    }
}

struct LED: View {
    let lit: Bool
    var body: some View {
        Circle()
            .fill(lit ? Theme.accent : Color(red: 0.3, green: 0.07, blue: 0.06))
            .frame(width: 7, height: 7)
            .overlay(Circle().stroke(Color.black.opacity(0.5), lineWidth: 0.5))
            .shadow(color: lit ? Theme.accent : .clear, radius: 5)
    }
}

struct FootSwitch: View {
    let pressed: Bool
    var body: some View {
        ZStack {
            Circle()
                .fill(LinearGradient(colors: [Color(white: 0.06), Color(white: 0.34)], startPoint: .top, endPoint: .bottom))
                .frame(width: 40, height: 40)
            Circle()
                .fill(LinearGradient(colors: [Color(white: 0.98), Color(white: 0.4)],
                                     startPoint: .topLeading, endPoint: .bottomTrailing))
                .frame(width: 31, height: 31)
            Circle()
                .fill(RadialGradient(colors: [Color(white: 0.86), Color(white: 0.58)],
                                     center: UnitPoint(x: 0.4, y: 0.35), startRadius: 0, endRadius: 14))
                .frame(width: 23, height: 23)
        }
        .scaleEffect(pressed ? 0.92 : 1)
        .shadow(color: .black.opacity(0.55), radius: pressed ? 1 : 3, y: pressed ? 1 : 2)
        .animation(.easeOut(duration: 0.07), value: pressed)
    }
}

struct Chip: View {
    let text: String
    let selected: Bool
    var dimmed = false
    var body: some View {
        let shape = RoundedRectangle(cornerRadius: 4, style: .continuous)
        Text(text)
            .font(.system(size: 12, weight: .semibold).monospacedDigit())
            .foregroundStyle(Color(white: 0.1))
            .frame(width: 76, height: 22)
            .background(shape.fill(LinearGradient(colors: [Color(white: 0.96), Color(white: 0.8)],
                                                  startPoint: .top, endPoint: .bottom)))
            .opacity(dimmed ? 0.45 : 1)
            .overlay(shape.stroke(selected ? Theme.accent : Color.black.opacity(0.4), lineWidth: selected ? 2 : 1))
            .shadow(color: selected ? Theme.accent.opacity(0.7) : .clear, radius: 5)
    }
}

struct TreadleView: View {
    let level: Double
    let chip: String
    let selected: Bool
    let toeChip: String
    let toeOff: Bool
    let toeLit: Bool
    let toeSelected: Bool
    let onPedal: () -> Void
    let onToe: () -> Void
    @State private var hover = false

    var body: some View {
        let shape = RoundedRectangle(cornerRadius: 10, style: .continuous)
        HStack(spacing: 8) {
            VStack(spacing: 8) {
                toe
                VStack(spacing: 6) {   // rubber tread, then the pedal's assignment
                    ForEach(0..<8, id: \.self) { _ in
                        Capsule().fill(LinearGradient(colors: [Color.black.opacity(0.75), Color(white: 0.2)],
                                                      startPoint: .top, endPoint: .bottom))
                    }
                    Chip(text: chip, selected: selected, dimmed: chip == "Off").padding(.top, 4)
                }
            }
            GeometryReader { g in   // position meter, the pedal's full height
                ZStack(alignment: .bottom) {
                    Capsule().fill(Color.black.opacity(0.6))
                    Capsule().fill(Theme.accent).frame(height: max(5, g.size.height * level))
                        .shadow(color: Theme.accent.opacity(0.8), radius: 4)
                }
            }
            .frame(width: 5)
        }
        .padding(10)
        .frame(width: 124)
        .background(shape.fill(LinearGradient(colors: [Color(white: hover ? 0.16 : 0.13), Color(white: 0.07)],
                                              startPoint: .top, endPoint: .bottom)))
        .overlay(shape.stroke(selected ? Theme.accent : Color.white.opacity(0.14), lineWidth: selected ? 2 : 1))
        .contentShape(shape)
        .onHover { hover = $0 }
        .onTapGesture(perform: onPedal)
    }

    // The toe switch at the top of the pedal. Its tap wins over the pedal's.
    private var toe: some View {
        let shape = RoundedRectangle(cornerRadius: 7, style: .continuous)
        return VStack(spacing: 6) {
            HStack {
                Text("TOE SWITCH").font(.system(size: 9, weight: .bold)).foregroundStyle(.white.opacity(0.5))
                Spacer()
                LED(lit: toeLit)
            }
            FootSwitch(pressed: toeLit).scaleEffect(0.8).frame(height: 32)
            Chip(text: toeChip, selected: toeSelected, dimmed: toeOff)
        }
        .padding(.horizontal, 6).padding(.vertical, 8)
        .background(shape.fill(Color.black.opacity(toeSelected ? 0.25 : 0.4)))
        .overlay(shape.stroke(toeSelected ? Theme.accent.opacity(0.9) : Color.white.opacity(0.12),
                              lineWidth: toeSelected ? 1.5 : 1))
        .contentShape(shape)
        .onTapGesture(perform: onToe)
    }
}
