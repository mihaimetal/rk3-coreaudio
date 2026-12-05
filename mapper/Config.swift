// Model + reader/writer for rk3-coreaudio's ~/.config/rk3/midi.conf.
// Mirrors rk3_midi_load_config() in src/rk3_midi.c; keep the two in sync.
import Foundation

/// What a control sends. Raw values are the config keywords.
enum MsgType: String, CaseIterable, Identifiable {
    case cc, note, polyat, chanat, program, pitchbend, songpos, start, `continue`, stop, off
    var id: String { rawValue }
    var title: String {
        switch self {
        case .cc: "Control Change"
        case .note: "Note"
        case .polyat: "Poly Pressure"
        case .chanat: "Channel Pressure"
        case .program: "Program Change"
        case .pitchbend: "Pitchbend"
        case .songpos: "Song Position"
        case .start: "Start"
        case .continue: "Continue"
        case .stop: "Stop"
        case .off: "Off"
        }
    }
    var hasNumber: Bool { self == .cc || self == .note || self == .polyat }
    var hasValue: Bool { ![.start, .continue, .stop, .off].contains(self) }
    var hasChannel: Bool { hasValue && self != .songpos }
    var maxValue: Int { self == .pitchbend || self == .songpos ? 16383 : 127 }
    func chip(_ number: Int) -> String {
        switch self {
        case .cc: "CC \(number)"
        case .note: "Note \(number)"
        case .polyat: "PAT \(number)"
        case .chanat: "CAT"
        case .program: "PC"
        case .pitchbend: "Bend"
        case .songpos: "SPP"
        case .start: "Start"
        case .continue: "Cont"
        case .stop: "Stop"
        case .off: "Off"
        }
    }
    static let pedalTypes: [MsgType] = [.cc, .polyat, .chanat, .program, .pitchbend, .off]
}

enum ButtonMode: String, CaseIterable, Identifiable {
    case momentary, toggle, trigger, inc, hold, tap
    var id: String { rawValue }
    var title: String { self == .momentary ? "Gate" : self == .inc ? "Increment" : rawValue.capitalized }
}

struct ButtonMap: Equatable {
    var mode: ButtonMode = .momentary
    var type: MsgType = .cc
    var cc: Int                 // CC or note number
    var longCC: Int? = nil      // hold/tap secondary number
    var timeMs: Int = 350       // hold/tap threshold
    var channel: Int? = nil     // 1...16, nil = the global channel
    var value = 127             // sent when on
    var rest = 0                // sent when off
    var min = 0                 // inc range
    var max = 127
    var step = 1
    var wrap = false
    var onUp = false            // toggle, trigger and inc act on release
    var ledIn = false           // the LED follows MIDI from the host
}

// Helper axis numbers for the "CAL <axis>" request: exp1=0, exp2=1, treadle=2.
enum Pedal: String, CaseIterable, Identifiable {
    case treadle, exp1, exp2
    var id: String { rawValue }
    var axis: Int { self == .exp1 ? 0 : self == .exp2 ? 1 : 2 }
    var title: String { self == .treadle ? "Built-in treadle" : self == .exp1 ? "EXP 1 jack" : "EXP 2 jack" }
}

struct PedalMap: Equatable {
    var type: MsgType = .cc     // .off = no continuous output
    var cc: Int
    var channel: Int? = nil
    var outMin = 0              // output at rest; above outMax inverts the pedal
    var outMax: Int? = nil      // nil = full scale for the type
    var dead = 2                // percent of travel ignored at each end
    var calibMin: Int
    var calibMax: Int
    var switchCC: Int? = nil
    var son = 5
    var soff = 3
    var enabled: Bool { type != .off }
}

enum Output: String, CaseIterable, Identifiable {
    case usb, jack, both
    var id: String { rawValue }
    var title: String { self == .usb ? "Computer" : self == .jack ? "MIDI OUT jack" : "Both" }
}

enum Display: String, CaseIterable, Identifiable {
    case con, program, value
    var id: String { rawValue }
    var title: String { self == .con ? "Con" : self == .program ? "Program number" : "Last value sent" }
}

struct RK3Config: Equatable {
    var channel = 1
    var output = Output.usb
    var display = Display.con
    /// A rear jack that carries a footswitch, not a pedal. Only exp1 and exp2.
    var jackSwitch: [Pedal: ButtonMap] = [:]
    var buttons: [ButtonMap] = (1...9).map { ButtonMap(cc: 19 + $0) }   // P1..P9 -> CC20..28
    var pedals: [Pedal: PedalMap] = [
        .treadle: PedalMap(cc: 11, calibMin: 40, calibMax: 270),
        .exp1: PedalMap(cc: 12, calibMin: 0, calibMax: 1023),
        .exp2: PedalMap(cc: 13, calibMin: 0, calibMax: 1023),
    ]

    static var defaultURL: URL {
        if let p = ProcessInfo.processInfo.environment["RK3_MIDI_CONFIG"] { return URL(fileURLWithPath: p) }
        return FileManager.default.homeDirectoryForCurrentUser.appendingPathComponent(".config/rk3/midi.conf")
    }
    static var templatesURL: URL { defaultURL.deletingLastPathComponent().appendingPathComponent("templates") }

    // Lenient like the C parser: unknown lines or tokens are skipped.
    static func parse(_ text: String) -> RK3Config {
        var c = RK3Config()
        let seps = CharacterSet.whitespaces.union(CharacterSet(charactersIn: "=\r"))
        for raw in text.split(separator: "\n", omittingEmptySubsequences: false) {
            let line = raw.split(separator: "#", maxSplits: 1, omittingEmptySubsequences: false).first ?? ""
            let t = line.components(separatedBy: seps).filter { !$0.isEmpty }.map { $0.lowercased() }
            guard let head = t.first else { continue }
            func int(_ i: Int) -> Int? { i < t.count ? Int(t[i]) : nil }
            // "cc N", "note N", "chanat" ... at t[i]: returns how many tokens it took, 0 if not a type.
            func takeType(_ i: Int, _ type: inout MsgType, _ num: inout Int, _ ch: inout Int?) -> Int {
                if t[i] == "mcu", let v = int(i + 1) { type = .note; num = v; ch = 1; return 2 }
                guard let ty = MsgType(rawValue: t[i]) else { return 0 }
                if ty.hasNumber {
                    guard let v = int(i + 1) else { return 0 }
                    num = v
                }
                type = ty
                return ty.hasNumber ? 2 : 1
            }

            func button(defaultCC: Int) -> ButtonMap {
                var b = ButtonMap(cc: defaultCC)
                var i = 2
                while i < t.count {
                    let took = takeType(i, &b.type, &b.cc, &b.channel)
                    if took > 0 { i += took; continue }
                    if let m = ButtonMode(rawValue: t[i]) { b.mode = m }
                    else if t[i] == "gate" { b.mode = .momentary }
                    else if t[i] == "wrap" { b.wrap = true }
                    else if t[i] == "up" { b.onUp = true }
                    else if t[i] == "led", i + 1 < t.count { b.ledIn = t[i + 1] == "in"; i += 1 }
                    else if let v = int(i + 1) {
                        switch t[i] {
                        case "long": b.longCC = v
                        case "time": b.timeMs = v
                        case "ch": b.channel = v
                        case "value": b.value = v
                        case "rest": b.rest = v
                        case "min": b.min = v
                        case "max": b.max = v
                        case "step": b.step = v
                        default: i -= 1
                        }
                        i += 1
                    }
                    i += 1
                }
                if b.type != .off && !b.type.hasValue { b.mode = .trigger }
                return b
            }

            switch head {
            case "channel":
                if let v = int(1), (1...16).contains(v) { c.channel = v }
            case "output":
                if t.count > 1, let o = Output(rawValue: t[1]) { c.output = o }
            case "display":
                if t.count > 1, let d = Display(rawValue: t[1]) { c.display = d }
            case "button":
                guard let n = int(1), (1...9).contains(n) else { continue }
                c.buttons[n - 1] = button(defaultCC: RK3Config().buttons[n - 1].cc)   // a line fully redefines the button
            case "jack":
                guard t.count > 1, let p = Pedal(rawValue: t[1]), p != .treadle else { continue }
                c.jackSwitch[p] = button(defaultCC: 64)
                // the two readings of the switch travel on the same line
                if let i = t.firstIndex(of: "calibmin"), let v = int(i + 1) { c.pedals[p]!.calibMin = v }
                if let i = t.firstIndex(of: "calibmax"), let v = int(i + 1) { c.pedals[p]!.calibMax = v }
            case "pedal":
                guard t.count > 1, let p = Pedal(rawValue: t[1]) else { continue }
                var m = RK3Config().pedals[p]!
                var i = 2
                while i < t.count {
                    let took = takeType(i, &m.type, &m.cc, &m.channel)
                    if took > 0 { i += took; continue }
                    if let v = int(i + 1) {
                        switch t[i] {
                        case "ch": m.channel = v
                        case "min": m.outMin = v
                        case "max": m.outMax = v
                        case "dead": m.dead = v
                        case "calibmin": m.calibMin = v
                        case "calibmax": m.calibMax = v
                        case "switch": m.switchCC = v
                        case "son": m.son = v
                        case "soff": m.soff = v
                        default: i -= 1
                        }
                        i += 1
                    }
                    i += 1
                }
                c.pedals[p] = m
            default: continue
            }
        }
        return c
    }

    /// Only settings that differ from the defaults are written, so a simple mapping stays a short file.
    func serialized() -> String {
        func clamp(_ v: Int, _ lo: Int, _ hi: Int) -> Int { Swift.min(Swift.max(v, lo), hi) }
        func typeWords(_ t: MsgType, _ n: Int) -> String { t.hasNumber ? "\(t.rawValue) \(clamp(n, 0, 127))" : t.rawValue }
        var out = "# RigKontrol 3 MIDI mapping, written by RK3 Mapper.\n"
        out += "# Format: docs/midi.conf.example\n\n"
        out += "channel = \(clamp(channel, 1, 16))\n"
        if output != .usb { out += "output = \(output.rawValue)\n" }
        if display != .con { out += "display = \(display.rawValue)\n" }
        out += "\n"
        func buttonWords(_ b: ButtonMap) -> String {
            var w: [String] = []
            let top = b.type.maxValue
            if b.type != .off {
                if b.mode != .momentary && b.type.hasValue { w.append(b.mode.rawValue) }
                if !b.type.hasValue { w.append("trigger") }
            }
            w.append(typeWords(b.type, b.cc))
            if b.type != .off {
                if let ch = b.channel, b.type.hasChannel { w.append("ch \(clamp(ch, 1, 16))") }
                if b.type.hasValue {
                    if b.mode == .inc {
                        let lo = clamp(b.min, 0, top), hi = clamp(b.max, lo, top)
                        w.append("min \(lo) max \(hi) step \(clamp(b.step, -127, 127))")
                        if b.wrap { w.append("wrap") }
                    } else {
                        if b.value != 127 { w.append("value \(clamp(b.value, 0, top))") }
                        if b.rest != 0 && b.mode != .trigger { w.append("rest \(clamp(b.rest, 0, top))") }
                    }
                }
                if b.mode == .hold || b.mode == .tap {
                    if let l = b.longCC { w.append("long \(clamp(l, 0, 127))") }
                    w.append("time \(clamp(b.timeMs, 1, 10000))")
                }
                if b.onUp && [.toggle, .trigger, .inc].contains(b.mode) { w.append("up") }
                if b.ledIn { w.append("led in") }
            }
            return w.joined(separator: " ")
        }
        for (i, b) in buttons.enumerated() { out += "button \(i + 1) = " + buttonWords(b) + "\n" }
        out += "\n"
        for p in Pedal.allCases {
            let m = pedals[p]!
            if let j = jackSwitch[p], p != .treadle {   // a footswitch in the jack: no pedal line
                let lo = clamp(m.calibMin, 0, 65534), hi = clamp(m.calibMax, lo + 1, 65535)
                out += "jack \(p.rawValue) = \(buttonWords(j)) calibMin \(lo) calibMax \(hi)\n"
                continue
            }
            var w = [typeWords(m.type, m.cc)]
            if m.type != .off {
                let top = m.type.maxValue
                if let ch = m.channel { w.append("ch \(clamp(ch, 1, 16))") }
                if m.outMin != 0 { w.append("min \(clamp(m.outMin, 0, top))") }
                if let hi = m.outMax { w.append("max \(clamp(hi, 0, top))") }
            }
            if m.dead != 2 { w.append("dead \(clamp(m.dead, 0, 40))") }
            let lo = clamp(m.calibMin, 0, 65534), hi = clamp(m.calibMax, lo + 1, 65535)
            w.append("calibMin \(lo) calibMax \(hi)")
            if let sw = m.switchCC {
                let on = clamp(m.son, 0, 127)
                w.append("switch \(clamp(sw, 0, 127)) son \(on) soff \(Swift.min(clamp(m.soff, 0, 127), on))")
            }
            out += "pedal \(p.rawValue) = " + w.joined(separator: " ") + "\n"
        }
        return out
    }

    static func load(from url: URL = defaultURL) -> RK3Config {
        (try? String(contentsOf: url, encoding: .utf8)).map(parse) ?? RK3Config()
    }

    func save(to url: URL = defaultURL) throws {
        try FileManager.default.createDirectory(at: url.deletingLastPathComponent(), withIntermediateDirectories: true)
        try serialized().write(to: url, atomically: true, encoding: .utf8)
    }
}

// MARK: - Import from NI Controller Editor (.ncg, .ncs)

extension RK3Config {
    /// Controller Editor's factory template for the Rig Kontrol 3: toggles on
    /// CC 80...83 (switches 1...4), 76...79 (5...8) and 64 (the toe switch),
    /// treadle CC 4, jacks CC 16 and 17, with the LEDs following the host.
    static func niDefaults(base: RK3Config = RK3Config()) -> RK3Config {
        var c = base
        c.channel = 1
        c.jackSwitch = [:]
        c.buttons = [80, 81, 82, 83, 76, 77, 78, 79, 64].map { ButtonMap(mode: .toggle, cc: $0, ledIn: true) }
        for (p, cc) in [(Pedal.treadle, 4), (.exp1, 16), (.exp2, 17)] {
            let m = c.pedals[p]!
            c.pedals[p] = PedalMap(cc: cc, dead: m.dead, calibMin: m.calibMin, calibMax: m.calibMax)
        }
        return c
    }

    /// Reads the first template of a Controller Editor file for the Rig Kontrol 3.
    /// Calibration is not part of those files, so `base` supplies it.
    static func importNI(_ data: Data, base: RK3Config = RK3Config()) -> RK3Config? {
        guard let doc = try? XMLDocument(data: data),
              let map = try? doc.nodes(forXPath: "//midi-map").first as? XMLElement,
              let controls = map.elements(forName: "controls").first else { return nil }
        var c = base
        if map.attribute(forName: "port")?.stringValue == "external" { c.output = .jack }
        // Element name of the assignment -> our type. The text of the first three is the number.
        let types: [(String, MsgType)] = [
            ("controller", .cc), ("note", .note), ("polyat", .polyat), ("mcu-button", .note),
            ("channelat", .chanat), ("program", .program), ("pitchbend", .pitchbend), ("songpos", .songpos),
            ("start", .start), ("continue", .continue), ("stop", .stop),
        ]
        func int(_ e: XMLElement, _ name: String) -> Int? {
            e.elements(forName: name).first?.stringValue.flatMap { Int($0.trimmingCharacters(in: .whitespacesAndNewlines)) }
        }
        func assignment(_ e: XMLElement) -> (MsgType, Int?, Int?) {
            if !e.elements(forName: "disabled").isEmpty { return (.off, nil, nil) }
            for (name, type) in types where !e.elements(forName: name).isEmpty {
                let ch = name == "mcu-button" ? 1 : int(e, "channel").map { $0 + 1 }
                return (type, int(e, name), ch)
            }
            return (.off, nil, nil)
        }
        for case let e as XMLElement in controls.children ?? [] {
            guard let id = e.attribute(forName: "id")?.stringValue else { continue }
            let (type, num, ch) = assignment(e)
            if e.name == "footswitch" {
                guard let n = id == "PedalSwitch" ? 9 : Int(id.dropFirst(3)), (1...9).contains(n) else { continue }
                var b = ButtonMap(type: type, cc: num ?? base.buttons[n - 1].cc)
                b.channel = ch
                let behavior = e.elements(forName: "behavior").first
                let word = behavior?.stringValue?.lowercased() ?? ""
                b.mode = word.hasPrefix("to") ? .toggle : word.hasPrefix("tr") ? .trigger : word.hasPrefix("i") ? .inc : .momentary
                if name(of: e) == "mcu-button" { b.mode = .momentary }
                b.ledIn = behavior?.attribute(forName: "onIfDown")?.stringValue != "on"
                b.onUp = e.elements(forName: "reaction").first?.stringValue == "onup"
                if let v = int(e, "on") ?? int(e, "max") { b.value = v; b.max = v }
                if let v = int(e, "off") ?? int(e, "min") { b.rest = v; b.min = v }
                if let v = int(e, "inc") { b.step = v }
                b.wrap = e.elements(forName: "wrap").first?.stringValue == "on"
                if type != .off && !type.hasValue { b.mode = .trigger }
                c.buttons[n - 1] = b
            } else if e.name == "pedal" {
                guard let p: Pedal = ["Pedal": .treadle, "PedalPlug1": .exp1, "PedalPlug2": .exp2][id] else { continue }
                var m = c.pedals[p]!
                m.type = MsgType.pedalTypes.contains(type) ? type : .off
                if let n = num { m.cc = n }
                m.channel = ch
                m.outMin = int(e, "min") ?? 0
                m.outMax = int(e, "max").flatMap { $0 == m.type.maxValue ? nil : $0 }
                c.pedals[p] = m
            }
        }
        // NI has one channel per control. If they all agree, make it the global one.
        let chans = Set(c.buttons.filter { $0.type.hasChannel }.compactMap(\.channel) + c.pedals.values.filter(\.enabled).compactMap(\.channel))
        if chans.count == 1, let ch = chans.first {
            c.channel = ch
            for i in c.buttons.indices { c.buttons[i].channel = nil }
            for p in Pedal.allCases { c.pedals[p]!.channel = nil }
        }
        return c
    }

    private static func name(of e: XMLElement) -> String {
        e.elements(forName: "mcu-button").isEmpty ? "" : "mcu-button"
    }
}
