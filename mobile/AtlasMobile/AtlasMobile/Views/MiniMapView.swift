import SwiftUI
import CoreGraphics
import simd

/// A scan on the mini-map, and how its 360 shot went.
struct MiniMapScan {
    enum Shot {
        /// takePicture went out and the shot hasn't ended.
        case pending
        /// A photo came back and the phone was steady enough for the
        /// export to keep it (COLMAPExporter.x5MaxMeanDps).
        case good
        /// A photo came back, but the phone turned too fast: the export
        /// leaves it out.
        case moved
        /// No photo came back.
        case failed
    }

    /// x, z (ARKit world) of the phone at the scan.
    let position: SIMD2<Float>
    /// Nil without a 360 shot.
    var shot: Shot? = nil
}

/// What the mini-map draws (CaptureSessionManager.miniMapModel()).
struct MiniMapModel {
    /// The phone's path, x and z, points at least 5 cm apart.
    var path: [SIMD2<Float>] = []
    var scans: [MiniMapScan] = []
    /// Where the phone is, and the direction it looks in (unit vector, x
    /// and z).
    var phone: SIMD2<Float>?
    var heading: SIMD2<Float>?
    var coverage: MiniMapCoverage.Layer?
    /// Where the 360 guide sends the user next, while the guide is on.
    var target: SIMD2<Float>?
}

/// The LiDAR coverage seen from above, for the mini-map: CoverageMap's 5 cm
/// cells counted in 10 cm columns and drawn into an image, one pixel per
/// column. A column is green when at least half of its cells are in the
/// export (CoverageMap's sharp cells) and yellow when most are LiDAR the
/// export leaves out (CoverageMap's colours). It is faint with few cells
/// (floor or ceiling only) and bright with many (walls, furniture). Room
/// columns without ceiling LiDAR are red (CeilingCoverage). The image is
/// rebuilt on a background queue when the coverage changes, at most once a
/// second.
final class MiniMapCoverage: @unchecked Sendable {
    struct Layer {
        let image: CGImage
        /// x, z of the image's top-left corner (the smallest x and z).
        let origin: SIMD2<Float>
        /// Width (x) and depth (z) in metres.
        let extent: SIMD2<Float>
        /// Nil when the session has no ceiling layer (CeilingCoverage).
        let ceiling: CeilingCoverage.Summary?
    }

    /// Column size in metres; larger when the session is over 100 m
    /// across, so the image stays at most maxPixels on a side.
    static let column: Float = 0.10
    static let maxPixels = 1024
    /// 5 cm cells in a column: up to faintCells it's drawn faint, from
    /// brightCells bright. A floor or ceiling column has about 4 cells, a
    /// wall column dozens.
    static let faintCells: Float = 8
    static let brightCells: Float = 32
    static let minInterval: TimeInterval = 1.0
    /// Room columns without ceiling LiDAR, drawn over the coverage
    /// (MiniMapStyle.noCeiling).
    static let noCeilingColor = SIMD3<Float>(0.95, 0.22, 0.20)
    static let noCeilingAlpha: Float = 0.8

    private let queue = DispatchQueue(
        label: "atlas.minimap", qos: .utility)
    private let lock = NSLock()

    // Guarded by lock.
    private var latest: Layer?
    private var builtVersion = -1
    private var building = false
    private var lastStart = -TimeInterval.infinity

    /// The latest image of `coverage`. Starts a rebuild if the map has
    /// changed since. `scans` (x, z) choose the room of the ceiling layer.
    func layer(
        of coverage: CoverageMap?, scans: [SIMD2<Float>] = []
    ) -> Layer? {
        guard let coverage else { return nil }
        let snapshot = coverage.snapshot()
        let now = ProcessInfo.processInfo.systemUptime
        lock.lock()
        defer { lock.unlock() }
        if snapshot.version != builtVersion, !building,
           now - lastStart >= Self.minInterval
        {
            building = true
            lastStart = now
            queue.async { [self] in
                let layer = Self.render(snapshot, scans: scans)
                lock.lock()
                latest = layer
                builtVersion = snapshot.version
                building = false
                lock.unlock()
            }
        }
        return latest
    }

    /// The image of a map's cells (also for a saved session's map,
    /// SessionPreview), with its ceiling layer for the room of `scans`.
    static func render(
        _ s: CoverageMap.Snapshot, scans: [SIMD2<Float>] = []
    ) -> Layer? {
        let n = s.count
        guard n > 0, s.positions.count >= 12 * n, s.colors.count >= 12 * n
        else { return nil }
        let ceiling = CeilingCoverage(s, scans: scans)
        return s.positions.withUnsafeBytes { rawPositions in
            s.colors.withUnsafeBytes { rawColors in
                render(
                    positions: rawPositions.bindMemory(to: Float.self),
                    colors: rawColors.bindMemory(to: Float.self),
                    count: n, ceiling: ceiling)
            }
        }
    }

    private static func render(
        positions p: UnsafeBufferPointer<Float>,
        colors c: UnsafeBufferPointer<Float>,
        count n: Int,
        ceiling: CeilingCoverage?
    ) -> Layer? {
        var lo = SIMD2<Float>(repeating: .greatestFiniteMagnitude)
        var hi = -lo
        for i in 0..<n {
            let q = SIMD2(p[3 * i], p[3 * i + 2])
            lo = simd_min(lo, q)
            hi = simd_max(hi, q)
        }
        let extent = hi - lo
        guard extent.x.isFinite, extent.y.isFinite else { return nil }
        let size = max(
            column, max(extent.x, extent.y) / Float(maxPixels - 1))
        let w = Int(extent.x / size) + 1
        let h = Int(extent.y / size) + 1
        var cells = [UInt32](repeating: 0, count: w * h)
        var sharp = [UInt32](repeating: 0, count: w * h)
        for i in 0..<n {
            let col = min(w - 1, Int((p[3 * i] - lo.x) / size))
            let row = min(h - 1, Int((p[3 * i + 2] - lo.y) / size))
            let k = row * w + col
            cells[k] += 1
            // Red is 0.2 in CoverageMap.sharpColor, 1 in lidarOnlyColor.
            if c[3 * i] < 0.6 {
                sharp[k] += 1
            }
        }
        var pixels = [UInt8](repeating: 0, count: 4 * w * h)
        for k in 0..<(w * h) where cells[k] > 0 {
            let color = 2 * sharp[k] >= cells[k]
                ? CoverageMap.sharpColor : CoverageMap.lidarOnlyColor
            let fill = (Float(cells[k]) - faintCells)
                / (brightCells - faintCells)
            let t = min(Float(1), max(Float(0), fill))
            let alpha: Float = 0.3 + 0.65 * t
            // Premultiplied RGBA.
            pixels[4 * k] = UInt8(color.x * alpha * 255)
            pixels[4 * k + 1] = UInt8(color.y * alpha * 255)
            pixels[4 * k + 2] = UInt8(color.z * alpha * 255)
            pixels[4 * k + 3] = UInt8(alpha * 255)
        }
        if let ceiling {
            // Premultiplied: the red at noCeilingAlpha over the coverage.
            let a = noCeilingAlpha
            let red = noCeilingColor * (a * 255)
            func over(_ top: Float, _ below: UInt8) -> UInt8 {
                UInt8(min(255, (top + Float(below) * (1 - a)).rounded()))
            }
            for row in 0..<h {
                let z = lo.y + (Float(row) + 0.5) * size
                for col in 0..<w {
                    let x = lo.x + (Float(col) + 0.5) * size
                    guard ceiling.isMissing(x: x, z: z) else { continue }
                    let k = 4 * (row * w + col)
                    pixels[k] = over(red.x, pixels[k])
                    pixels[k + 1] = over(red.y, pixels[k + 1])
                    pixels[k + 2] = over(red.z, pixels[k + 2])
                    pixels[k + 3] = over(a * 255, pixels[k + 3])
                }
            }
        }
        guard let provider = CGDataProvider(data: Data(pixels) as CFData),
              let image = CGImage(
                  width: w, height: h, bitsPerComponent: 8,
                  bitsPerPixel: 32, bytesPerRow: 4 * w,
                  space: CGColorSpaceCreateDeviceRGB(),
                  bitmapInfo: CGBitmapInfo(
                      rawValue: CGImageAlphaInfo.premultipliedLast.rawValue),
                  provider: provider, decode: nil,
                  shouldInterpolate: false, intent: .defaultIntent)
        else { return nil }
        return Layer(
            image: image, origin: lo,
            extent: SIMD2(Float(w), Float(h)) * size,
            ceiling: ceiling?.summary)
    }
}

/// The mini-map in the lower left corner of the capture screen. Tapping it
/// opens MiniMapSheet full screen (CaptureOverlayView); the corner icon
/// says so.
struct MiniMapPanel: View {
    let sessionManager: CaptureSessionManager

    var body: some View {
        TimelineView(.periodic(from: .now, by: 0.5)) { _ in
            MiniMapCanvas(model: sessionManager.miniMapModel())
        }
        .background(Color.black.opacity(0.55))
        .clipShape(RoundedRectangle(cornerRadius: 10))
        .overlay(
            RoundedRectangle(cornerRadius: 10)
                .stroke(Color.white.opacity(0.5), lineWidth: 1))
        .overlay(alignment: .topTrailing) {
            Image(systemName: "arrow.up.left.and.arrow.down.right")
                .font(.caption2.weight(.semibold))
                .foregroundColor(.white.opacity(0.85))
                .padding(6)
        }
        .contentShape(RoundedRectangle(cornerRadius: 10))
    }
}

/// The mini-map full screen, with its legend: pinch to zoom, drag to move,
/// double-tap to fit (FootprintView, as in the session viewer). The zoom
/// stays while the map updates.
struct MiniMapSheet: View {
    let sessionManager: CaptureSessionManager
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationStack {
            VStack(spacing: 10) {
                TimelineView(.periodic(from: .now, by: 0.5)) { _ in
                    let model = sessionManager.miniMapModel()
                    VStack(spacing: 8) {
                        FootprintView(model: model)
                            .frame(maxWidth: .infinity, maxHeight: .infinity)
                            .background(Color.black)
                            .clipShape(RoundedRectangle(cornerRadius: 12))
                        if let ceiling = model.coverage?.ceiling {
                            Text(ceiling.sentence)
                                .font(.caption)
                                .foregroundColor(ceiling.warns
                                    ? Color.orange : Color.secondary)
                                .frame(maxWidth: .infinity, alignment: .leading)
                        }
                    }
                }
                Text("Pinch to zoom, drag to move, double-tap to fit.")
                    .font(.caption2)
                    .foregroundStyle(.secondary)
                    .frame(maxWidth: .infinity, alignment: .leading)
                MiniMapLegend()
            }
            .padding()
            .navigationTitle("Map")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .confirmationAction) {
                    Button("Done") { dismiss() }
                }
            }
        }
    }
}

/// Draws a MiniMapModel seen from above: world x to the right and z down,
/// so what was ahead at the start of the session is up. Fitted to the
/// view, at least 4 m across.
struct MiniMapCanvas: View {
    let model: MiniMapModel
    /// A scale bar in the lower left corner.
    var showScale = false
    /// Magnification about the view's centre, then a shift in points
    /// (the session viewer's pinch and drag).
    var zoom: CGFloat = 1
    var pan: CGSize = .zero

    var body: some View {
        Canvas { context, size in
            let fit = MiniMapFit(model, size: size, zoom: zoom, pan: pan)

            if let layer = model.coverage {
                let a = fit.point(layer.origin)
                let b = fit.point(layer.origin + layer.extent)
                context.draw(
                    Image(decorative: layer.image, scale: 1)
                        .interpolation(.none),
                    in: CGRect(
                        x: a.x, y: a.y, width: b.x - a.x, height: b.y - a.y))
            }

            if model.path.count > 1 {
                var path = Path()
                path.addLines(model.path.map(fit.point))
                context.stroke(
                    path, with: .color(.white.opacity(0.5)),
                    style: StrokeStyle(
                        lineWidth: 1.5, lineCap: .round, lineJoin: .round))
            }

            for scan in model.scans where scan.shot == nil {
                let p = fit.point(scan.position)
                context.fill(
                    Path(ellipseIn: CGRect(
                        x: p.x - 2, y: p.y - 2, width: 4, height: 4)),
                    with: .color(.white))
            }
            for scan in model.scans {
                guard let shot = scan.shot else { continue }
                let p = fit.point(scan.position)
                let circle = Path(ellipseIn: CGRect(
                    x: p.x - 4.5, y: p.y - 4.5, width: 9, height: 9))
                context.fill(circle, with: .color(MiniMapStyle.color(shot)))
                context.stroke(
                    circle, with: .color(.black.opacity(0.8)), lineWidth: 1.5)
            }

            if let target = model.target {
                let t = fit.point(target)
                if let phone = model.phone {
                    var line = Path()
                    line.move(to: fit.point(phone))
                    line.addLine(to: t)
                    context.stroke(
                        line, with: .color(MiniMapStyle.target.opacity(0.8)),
                        style: StrokeStyle(lineWidth: 1.5, dash: [4, 3]))
                }
                context.stroke(
                    Path(ellipseIn: CGRect(
                        x: t.x - 7, y: t.y - 7, width: 14, height: 14)),
                    with: .color(MiniMapStyle.target), lineWidth: 2.5)
            }

            if let phone = model.phone {
                let p = fit.point(phone)
                if let h = model.heading {
                    // 60° wide, 24 pt long.
                    let length: CGFloat = 24
                    let ahead = atan2(CGFloat(h.y), CGFloat(h.x))
                    var cone = Path()
                    cone.move(to: p)
                    for k in 0...6 {
                        let spread = (CGFloat(k) / 6 - 0.5) * CGFloat.pi / 3
                        let a = ahead + spread
                        cone.addLine(to: CGPoint(
                            x: p.x + length * cos(a),
                            y: p.y + length * sin(a)))
                    }
                    cone.closeSubpath()
                    context.fill(
                        cone, with: .color(MiniMapStyle.phone.opacity(0.35)))
                }
                let dot = Path(ellipseIn: CGRect(
                    x: p.x - 5, y: p.y - 5, width: 10, height: 10))
                context.fill(dot, with: .color(MiniMapStyle.phone))
                context.stroke(dot, with: .color(.white), lineWidth: 1.5)
            }

            if showScale {
                let metres = MiniMapFit.scaleBarMetres(
                    pointsPerMetre: fit.scale, maxPoints: size.width * 0.3)
                let length = CGFloat(metres) * fit.scale
                let y = size.height - 12
                var bar = Path()
                bar.move(to: CGPoint(x: 12, y: y))
                bar.addLine(to: CGPoint(x: 12 + length, y: y))
                context.stroke(bar, with: .color(.white), lineWidth: 2)
                let label = metres < 1
                    ? String(format: "%.0f cm", metres * 100)
                    : String(format: "%.0f m", metres)
                context.draw(
                    Text(label).font(.caption2).foregroundColor(.white),
                    at: CGPoint(x: 12, y: y - 4), anchor: .bottomLeading)
            }
        }
    }
}

/// What the mini-map's colours mean.
struct MiniMapLegend: View {
    /// False for a saved session (no phone, no guide).
    var live = true

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            Grid(alignment: .leading, horizontalSpacing: 16, verticalSpacing: 6) {
                GridRow {
                    entry(MiniMapStyle.sharp, "LiDAR in the export")
                    entry(MiniMapStyle.lidarOnly, "LiDAR, not in the export")
                }
                GridRow {
                    entry(MiniMapStyle.noCeiling, "No ceiling LiDAR")
                }
                if live {
                    GridRow {
                        entry(.white, "Path and scans")
                        entry(MiniMapStyle.phone, "You")
                    }
                    GridRow {
                        entry(MiniMapStyle.color(.good), "360 shot")
                        entry(MiniMapStyle.color(.moved), "360 shot, moved")
                    }
                    GridRow {
                        entry(MiniMapStyle.color(.failed), "360 shot, no photo")
                        entry(MiniMapStyle.target, "Next 360 spot (guide)")
                    }
                } else {
                    GridRow {
                        entry(.white, "Path and scans")
                        entry(MiniMapStyle.color(.good), "360 shot")
                    }
                    GridRow {
                        entry(MiniMapStyle.color(.moved), "360 shot, moved")
                        entry(MiniMapStyle.color(.failed), "360 shot, no photo")
                    }
                }
            }
            Text("Bright: walls and furniture. Faint: floor or ceiling"
                + " only. Red: room with no ceiling LiDAR above it; capture"
                + " it with the phone tilted about 45° up. The export"
                + " leaves out moved 360 shots.")
                .font(.caption2)
                .foregroundStyle(.secondary)
                .fixedSize(horizontal: false, vertical: true)
        }
        .font(.caption)
    }

    private func entry(_ color: Color, _ title: String) -> some View {
        HStack(spacing: 6) {
            Circle()
                .fill(color)
                .frame(width: 9, height: 9)
                .overlay(Circle().stroke(Color.black.opacity(0.4), lineWidth: 0.5))
            Text(title)
        }
    }
}

private enum MiniMapStyle {
    /// CoverageMap.sharpColor and lidarOnlyColor.
    static let sharp = Color(red: 0.20, green: 0.78, blue: 0.35)
    static let lidarOnly = Color(red: 1.00, green: 0.80, blue: 0.00)
    /// MiniMapCoverage.noCeilingColor.
    static let noCeiling = Color(red: 0.95, green: 0.22, blue: 0.20)
    static let phone = Color.blue
    /// ARCameraView's colour of the guide's target.
    static let target = Color(red: 0.0, green: 0.85, blue: 1.0)

    static func color(_ shot: MiniMapScan.Shot) -> Color {
        switch shot {
        case .pending: return .white
        case .good: return Color(red: 0.2, green: 0.85, blue: 0.4)
        case .moved: return .orange
        case .failed: return Color(red: 1.0, green: 0.3, blue: 0.25)
        }
    }
}

/// World x, z to view points: the model's extent, at least minSpan across,
/// centred and scaled to fit inside a margin.
private struct MiniMapFit {
    static let minSpan: Float = 4
    static let margin: CGFloat = 10

    let center: SIMD2<Float>
    /// Points per metre.
    let scale: CGFloat
    let size: CGSize
    let pan: CGSize

    init(
        _ model: MiniMapModel, size: CGSize,
        zoom: CGFloat = 1, pan: CGSize = .zero
    ) {
        self.size = size
        self.pan = pan
        let (lo, hi) = Self.bounds(of: model)
        center = (lo + hi) / 2
        let span = simd_max(hi - lo, SIMD2(repeating: Self.minSpan))
        let w = max(size.width - 2 * Self.margin, 1)
        let h = max(size.height - 2 * Self.margin, 1)
        let fitted = min(w / CGFloat(span.x), h / CGFloat(span.y))
        scale = fitted * max(zoom, 0.01)
    }

    func point(_ p: SIMD2<Float>) -> CGPoint {
        let dx = CGFloat(p.x - center.x) * scale
        let dy = CGFloat(p.y - center.y) * scale
        return CGPoint(
            x: size.width / 2 + dx + pan.width,
            y: size.height / 2 + dy + pan.height)
    }

    /// The longest of 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50 and 100 m that is
    /// at most maxPoints long (0.1 m if none is).
    static func scaleBarMetres(
        pointsPerMetre: CGFloat, maxPoints: CGFloat
    ) -> Double {
        let lengths: [Double] = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100]
        return lengths.last { CGFloat($0) * pointsPerMetre <= maxPoints }
            ?? lengths[0]
    }

    private static func bounds(
        of model: MiniMapModel
    ) -> (SIMD2<Float>, SIMD2<Float>) {
        var points = model.path + model.scans.map(\.position)
        if let p = model.phone { points.append(p) }
        if let t = model.target { points.append(t) }
        if let c = model.coverage {
            points.append(c.origin)
            points.append(c.origin + c.extent)
        }
        guard var lo = points.first else {
            return (SIMD2(-2, -2), SIMD2(2, 2))
        }
        var hi = lo
        for p in points {
            lo = simd_min(lo, p)
            hi = simd_max(hi, p)
        }
        return (lo, hi)
    }
}
