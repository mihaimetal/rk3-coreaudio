// Renders the app icon: swift tools/makeicon.swift out.png  (see `make icon`)
import SwiftUI

let accent = Color(red: 1.0, green: 0.29, blue: 0.23)

struct Switch: View {
    let lit: Bool
    var body: some View {
        ZStack(alignment: .topTrailing) {
            RoundedRectangle(cornerRadius: 34, style: .continuous).fill(Color.black.opacity(0.35))
            Circle().fill(lit ? accent : Color(red: 0.3, green: 0.07, blue: 0.06))
                .frame(width: 26, height: 26).shadow(color: lit ? accent : .clear, radius: 16).padding(24)
            ZStack {
                Circle().fill(LinearGradient(colors: [Color(white: 0.05), Color(white: 0.36)], startPoint: .top, endPoint: .bottom))
                    .frame(width: 124, height: 124)
                Circle().fill(LinearGradient(colors: [.white, Color(white: 0.4)], startPoint: .topLeading, endPoint: .bottomTrailing))
                    .frame(width: 98, height: 98)
                Circle().fill(RadialGradient(colors: [Color(white: 0.88), Color(white: 0.58)], center: UnitPoint(x: 0.4, y: 0.35),
                                             startRadius: 0, endRadius: 44)).frame(width: 72, height: 72)
            }
            .frame(maxWidth: .infinity, maxHeight: .infinity).offset(y: 14)
        }
        .frame(width: 200, height: 200)
    }
}

struct Icon: View {
    var body: some View {
        ZStack {
            RoundedRectangle(cornerRadius: 185, style: .continuous)
                .fill(LinearGradient(colors: [Color(white: 0.3), Color(white: 0.12)], startPoint: .top, endPoint: .bottom))
                .overlay(RoundedRectangle(cornerRadius: 185, style: .continuous)
                    .strokeBorder(LinearGradient(colors: [Color.white.opacity(0.3), Color.black.opacity(0.4)],
                                                 startPoint: .top, endPoint: .bottom), lineWidth: 6))
                .frame(width: 824, height: 824)
                .shadow(color: .black.opacity(0.35), radius: 22, y: 12)
            HStack(spacing: 30) {
                VStack(spacing: 30) {
                    HStack(spacing: 30) { Switch(lit: false); Switch(lit: false) }
                    HStack(spacing: 30) { Switch(lit: true); Switch(lit: false) }
                }
                VStack(spacing: 15) {
                    ForEach(0..<14, id: \.self) { _ in Capsule().fill(Color.black.opacity(0.7)) }
                }
                .padding(22)
                .frame(width: 170, height: 430)
                .background(RoundedRectangle(cornerRadius: 34, style: .continuous).fill(Color(white: 0.09)))
                .overlay(RoundedRectangle(cornerRadius: 34, style: .continuous).stroke(accent, lineWidth: 5))
            }
        }
        .frame(width: 1024, height: 1024)
    }
}

MainActor.assumeIsolated {
    let r = ImageRenderer(content: Icon())
    guard let tiff = r.nsImage?.tiffRepresentation, let png = NSBitmapImageRep(data: tiff)?.representation(using: .png, properties: [:])
    else { fatalError("render failed") }
    try! png.write(to: URL(fileURLWithPath: CommandLine.arguments[1]))
}
