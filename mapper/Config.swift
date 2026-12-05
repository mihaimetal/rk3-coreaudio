// Model + reader/writer for rk3-coreaudio's ~/.config/rk3/midi.conf.
// Mirrors rk3_midi_load_config() in src/rk3_midi.c; keep the two in sync.
import Foundation

enum ButtonMode: String, CaseIterable, Identifiable {
    case momentary, toggle, hold, tap, off
    var id: String { rawValue }
}

struct ButtonMap: Equatable {
    var mode: ButtonMode = .momentary
    var cc: Int
    var longCC: Int? = nil      // hold/tap secondary CC
    var timeMs: Int = 350       // hold/tap threshold
}

// Helper axis numbers for the "CAL <axis>" request: exp1=0, exp2=1, treadle=2.
enum Pedal: String, CaseIterable, Identifiable {
    case treadle, exp1, exp2
    var id: String { rawValue }
    var axis: Int { self == .exp1 ? 0 : self == .exp2 ? 1 : 2 }
    var title: String { self == .treadle ? "Built-in treadle" : self == .exp1 ? "EXP 1 jack" : "EXP 2 jack" }
}

struct PedalMap: Equatable {
    var enabled = true          // false = "off" (no continuous CC)
    var cc: Int
    var calibMin: Int
    var calibMax: Int
    var switchCC: Int? = nil
    var son = 5
    var soff = 3
}

struct RK3Config: Equatable {
    var channel = 1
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

    // Lenient like the C parser: unknown lines or tokens are skipped.
    static func parse(_ text: String) -> RK3Config {
        var c = RK3Config()
        let seps = CharacterSet.whitespaces.union(CharacterSet(charactersIn: "=\r"))
        for raw in text.split(separator: "\n", omittingEmptySubsequences: false) {
            let line = raw.split(separator: "#", maxSplits: 1, omittingEmptySubsequences: false).first ?? ""
            let t = line.components(separatedBy: seps).filter { !$0.isEmpty }.map { $0.lowercased() }
            guard let head = t.first else { continue }
            func int(_ i: Int) -> Int? { i < t.count ? Int(t[i]) : nil }

            switch head {
            case "channel":
                if let v = int(1), (1...16).contains(v) { c.channel = v }
            case "button":
                guard let n = int(1), (1...9).contains(n) else { continue }
                var b = ButtonMap(cc: RK3Config().buttons[n - 1].cc)   // a line fully redefines the button
                var i = 2
                while i < t.count {
                    switch t[i] {
                    case "momentary", "toggle", "hold", "tap", "off": b.mode = ButtonMode(rawValue: t[i])!
                    case "cc": if let v = int(i + 1) { b.cc = v; i += 1 }
                    case "long": if let v = int(i + 1) { b.longCC = v; i += 1 }
                    case "time": if let v = int(i + 1) { b.timeMs = v; i += 1 }
                    default: break
                    }
                    i += 1
                }
                c.buttons[n - 1] = b
            case "pedal":
                guard t.count > 1, let p = Pedal(rawValue: t[1]) else { continue }
                var m = RK3Config().pedals[p]!
                var i = 2
                while i < t.count {
                    if t[i] == "off" { m.enabled = false }
                    else if let v = int(i + 1) {
                        switch t[i] {
                        case "cc": m.cc = v; m.enabled = true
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

    func serialized() -> String {
        func cc(_ v: Int) -> Int { min(max(v, 0), 127) }
        var out = "# RigKontrol 3 MIDI mapping, written by RK3 Mapper.\n"
        out += "# Format: src/docs/midi.conf.example\n\n"
        out += "channel = \(min(max(channel, 1), 16))\n\n"
        for (i, b) in buttons.enumerated() {
            var s = "button \(i + 1) = "
            switch b.mode {
            case .off: s += "off"
            case .momentary: s += "cc \(cc(b.cc))"
            case .toggle: s += "toggle cc \(cc(b.cc))"
            case .hold, .tap:
                s += "\(b.mode.rawValue) cc \(cc(b.cc))"
                if let l = b.longCC { s += " long \(cc(l))" }
                s += " time \(min(max(b.timeMs, 1), 10000))"
            }
            out += s + "\n"
        }
        out += "\n"
        for p in Pedal.allCases {
            let m = pedals[p]!
            var s = "pedal \(p.rawValue) = " + (m.enabled ? "cc \(cc(m.cc))" : "off")
            let lo = min(max(m.calibMin, 0), 65534), hi = min(max(m.calibMax, lo + 1), 65535)
            s += " calibMin \(lo) calibMax \(hi)"
            if let sw = m.switchCC {
                let on = cc(m.son)
                s += " switch \(cc(sw)) son \(on) soff \(min(cc(m.soff), on))"
            }
            out += s + "\n"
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
