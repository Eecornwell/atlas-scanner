import SceneKit
import SwiftUI
import simd

/// A saved session's summary (SessionSummaryView), coloured point cloud
/// and coverage footprint, opened from the session list and the export
/// screen. The first view of a session builds the cloud and footprint
/// from its files (SessionPreviewBuilder: a few seconds); later views read
/// the saved result.
struct SessionViewerView: View {
    let sessionDirectory: URL
    @StateObject private var loader = SessionPreviewLoader()
    @StateObject private var reporter = SessionReportLoader()
    @State private var mode: Mode = .summary

    enum Mode: String, CaseIterable, Identifiable {
        case summary = "Summary"
        case cloud = "Point Cloud"
        case footprint = "Footprint"
        var id: String { rawValue }
    }

    private static let firstTimeNote = "The first time, the session's"
        + " scans and LiDAR frames are read. The result is kept for next"
        + " time."
    private static let cloudHelp = "Drag to turn, pinch to zoom, two"
        + " fingers to move."
    private static let footprintHelp = "Pinch and drag; double-tap to fit."

    var body: some View {
        VStack(spacing: 10) {
            Picker("View", selection: $mode) {
                ForEach(Mode.allCases) { m in
                    Text(m.rawValue).tag(m)
                }
            }
            .pickerStyle(.segmented)
            .padding(.horizontal)

            if mode == .summary {
                SessionSummaryView(
                    sessionDirectory: sessionDirectory,
                    report: reporter.report, preview: loader.preview,
                    previewFailed: loader.failed, previewStep: loader.step)
            } else {
                content
                    .frame(maxWidth: .infinity, maxHeight: .infinity)
                    .background(Color.black)
                    .clipShape(RoundedRectangle(cornerRadius: 12))
                    .padding(.horizontal)

                details
                    .frame(maxWidth: .infinity, alignment: .leading)
                    .padding(.horizontal)
                    .padding(.bottom, 8)
            }
        }
        .padding(.top, 8)
        .navigationTitle(loader.title)
        .navigationBarTitleDisplayMode(.inline)
        .task { await loader.load(sessionDirectory) }
        .task { await reporter.load(sessionDirectory) }
    }

    @ViewBuilder
    private var content: some View {
        if let preview = loader.preview {
            switch mode {
            case .cloud:
                if preview.cloud.count > 0 {
                    PointCloudSceneView(cloud: preview.cloud)
                } else {
                    note("No LiDAR depth in this session.")
                }
            case .footprint:
                FootprintView(model: preview.map)
            case .summary:
                EmptyView()
            }
        } else if loader.failed {
            note("This session has no scans or LiDAR frames to show.")
        } else {
            VStack(spacing: 12) {
                ProgressView(value: loader.fraction)
                    .tint(.white)
                    .frame(maxWidth: 240)
                Text(loader.step)
                    .font(.caption)
                    .foregroundColor(.white.opacity(0.7))
                Text(Self.firstTimeNote)
                    .font(.caption2)
                    .foregroundColor(.white.opacity(0.5))
                    .multilineTextAlignment(.center)
            }
            .padding()
        }
    }

    private func note(_ text: String) -> some View {
        Text(text)
            .font(.callout)
            .foregroundColor(.white.opacity(0.7))
            .multilineTextAlignment(.center)
            .padding()
    }

    @ViewBuilder
    private var details: some View {
        if let preview = loader.preview {
            switch mode {
            case .cloud:
                VStack(alignment: .leading, spacing: 4) {
                    Text(cloudLine(preview))
                        .font(.caption)
                    Text(Self.cloudHelp)
                        .font(.caption2)
                        .foregroundStyle(.secondary)
                }
            case .footprint:
                VStack(alignment: .leading, spacing: 8) {
                    Text(footprintLine(preview))
                        .font(.caption)
                    MiniMapLegend(live: false)
                }
            case .summary:
                EmptyView()
            }
        }
    }

    static func scanText(_ n: Int) -> String {
        n == 1 ? "1 scan" : "\(n) scans"
    }

    /// A cube edge (metres) in cm: "2" or "2.5".
    static func cubeCm(_ size: Float) -> String {
        let tenths = Int((size * 1000).rounded())
        return tenths % 10 == 0
            ? "\(tenths / 10)" : String(format: "%.1f", Double(tenths) / 10)
    }

    private func cloudLine(_ p: SessionPreview) -> String {
        let cm = Self.cubeCm(p.cloud.cubeSize)
        var s = p.cloud.count.formatted()
        s += " points in \(cm) cm cubes, from " + Self.scanText(p.scans)
        if p.lidarFrames > 0 {
            s += " and \(p.lidarFrames.formatted()) LiDAR frames"
        }
        return s + "."
    }

    private func footprintLine(_ p: SessionPreview) -> String {
        var s = String(format: "%.1f m² covered from above", p.area)
        if p.area > 0 {
            let share = 100 * p.sharpArea / p.area
            s += String(format: ", %.0f %% with LiDAR in the export", share)
        }
        s += ". "
        if let ceiling = p.ceiling {
            s += ceiling.sentence + " "
        }
        s += Self.scanText(p.scans)
        if p.blurryScans > 0 {
            s += " (\(p.blurryScans) blurry)"
        }
        if p.shots > 0 {
            s += ", \(p.shots) with a 360 photo"
        }
        return s + ". " + Self.footprintHelp
    }
}

/// The viewer's Summary tab: the session's photos and its last export,
/// its point clouds, what it covered and how ARKit's tracking went. Rows
/// fill in as SessionReport and the preview load (the preview takes a few
/// seconds the first time).
struct SessionSummaryView: View {
    /// For the photo review (Blurry scans).
    let sessionDirectory: URL
    let report: SessionReport?
    let preview: SessionPreview?
    let previewFailed: Bool
    let previewStep: String

    private static let reading = "Reading the session…"
    private static let noExport = "No finished COLMAP export. Export on"
        + " the session's export screen makes the training images and"
        + " points3D."
    private static let noPreview = "This session has no scans or LiDAR"
        + " frames to show."
    private static let coverageNote = "Areas are seen from above in 10 cm"
        + " columns. The ceiling counts only the rooms the scans were"
        + " taken in. Tap Blurry scans to check those photos."
    private static let driftNote = "Drift can't be measured without a"
        + " reference. These are the corrections ARKit made to its world"
        + " (it moves its map when it recognises a place), sudden jumps in"
        + " the phone's path, and scans taken while tracking was limited."

    var body: some View {
        List {
            Section("Images") { imageRows }
            Section("Point Cloud") { pointRows }
            Section("Coverage") { coverageRows }
            Section("Drift") { driftRows }
        }
    }

    @ViewBuilder
    private var imageRows: some View {
        if let r = report {
            row("Scans", r.scans)
            row("iPhone photos", r.iphoneImages)
            row("360 photos", r.photos360)
            row("Photos in all", r.iphoneImages + r.photos360)
            if let e = r.export {
                row("Exported iPhone images", e.iphoneImages)
                row(e.fisheye ? "Exported 360 fisheye images"
                        : "Exported 360 tiles",
                    e.images360)
                row("Exported images in all", e.iphoneImages + e.images360)
                caption(exportLine(e))
            } else {
                caption(Self.noExport)
            }
        } else {
            loading(Self.reading)
        }
    }

    @ViewBuilder
    private var pointRows: some View {
        if let r = report {
            if let e = r.export {
                row("Exported points3D",
                    e.points.map { $0.formatted() } ?? "unreadable")
                if let source = e.pointSource {
                    row("Made from", source == "SfM"
                        ? "SfM (image features)" : "LiDAR depth")
                }
            } else {
                row("Exported points3D", "no export yet")
            }
        } else {
            loading(Self.reading)
        }
        if let p = preview {
            row("Viewer cloud", p.cloud.count)
            caption(viewerLine(p))
        } else if previewFailed {
            caption(Self.noPreview)
        } else {
            loading(previewStep)
        }
    }

    @ViewBuilder
    private var coverageRows: some View {
        if let p = preview {
            row("Floor area covered", Self.area(p.area))
            if p.area > 0 {
                row("With LiDAR in the export",
                    Self.percent(p.sharpArea / p.area))
            }
            if let c = p.ceiling {
                row("Room floor plan", Self.area(c.roomArea))
                row("Ceiling with LiDAR", Self.area(c.ceilingArea))
                row("Ceiling without LiDAR",
                    Self.area(c.missingArea)
                        + " (" + Self.percent(c.missingShare) + ")",
                    warn: c.warns)
            }
            // Opens the photo review, to check the photos and keep or
            // leave them out.
            NavigationLink {
                PhotoReviewView(sessionDirectory: sessionDirectory)
            } label: {
                row("Blurry scans", p.blurryScans)
            }
            row("LiDAR frames", p.lidarFrames)
            caption(Self.coverageNote)
        } else if previewFailed {
            caption(Self.noPreview)
        } else {
            loading(previewStep)
        }
    }

    @ViewBuilder
    private var driftRows: some View {
        if let r = report {
            if let d = r.duration {
                row("Capture time", Self.duration(d))
            }
            if let path = r.pathLength {
                row("Path walked", String(format: "%.1f m", path))
            }
            row("ARKit corrections", r.corrections)
            if r.corrections > 0 {
                correctionRows(r)
            }
            row("Position jumps over 5 cm", r.jumps)
            row("Scans with limited tracking", r.limitedScans,
                warn: r.limitedScans > 0)
            adviceRows(r)
            if r.largeCorrections > 0 || r.limitedScans > 0 {
                caption(r.trackingSummary + ".")
            }
            caption(Self.driftNote)
        } else {
            loading(Self.reading)
        }
    }

    /// What the poses need in processing (as the export screen says).
    @ViewBuilder
    private func adviceRows(_ r: SessionReport) -> some View {
        let advice = ARKitTrackingCheck.poseAdvice(
            corrections: r.corrections, large: r.largeCorrections,
            limited: r.limitedScans, largestShiftCm: r.largestShiftCm,
            largestYawDeg: r.largestYawDeg)
        HStack {
            Circle()
                .fill(SessionExportView.color(of: advice.need))
                .frame(width: 10, height: 10)
            Text(advice.title)
                .font(.subheadline.weight(.semibold))
        }
        caption(advice.text)
    }

    @ViewBuilder
    private func correctionRows(_ r: SessionReport) -> some View {
        row("Large corrections", r.largeCorrections,
            warn: r.largeCorrections > 0)
        row("Largest correction", String(
            format: "%.0f cm, %.1f°", r.largestShiftCm, r.largestYawDeg))
        row("Corrections added up",
            String(format: "%.0f cm", r.totalShiftCm))
        if let per = r.shiftPer10m {
            row("Per 10 m walked", String(format: "%.1f cm", per))
        }
    }

    private func exportLine(_ e: SessionReport.Export) -> String {
        var s = "Exported "
        s += e.date.formatted(date: .abbreviated, time: .shortened)
        if !e.details.isEmpty {
            s += ": " + e.details
        }
        return s + "."
    }

    private func viewerLine(_ p: SessionPreview) -> String {
        var s = "LiDAR depth in "
        s += SessionViewerView.cubeCm(p.cloud.cubeSize) + " cm cubes, from "
        s += SessionViewerView.scanText(p.scans)
        if p.lidarFrames > 0 {
            s += " and \(p.lidarFrames.formatted()) LiDAR frames"
        }
        return s + ". The Point Cloud tab shows it."
    }

    private func row(
        _ label: String, _ value: Int, warn: Bool = false
    ) -> some View {
        row(label, value.formatted(), warn: warn)
    }

    private func row(
        _ label: String, _ value: String, warn: Bool = false
    ) -> some View {
        LabeledContent(label) {
            Text(value)
                .monospacedDigit()
                .foregroundColor(warn ? Color.orange : Color.secondary)
        }
    }

    private func caption(_ text: String) -> some View {
        Text(text)
            .font(.caption)
            .foregroundColor(.secondary)
    }

    private func loading(_ text: String) -> some View {
        HStack(spacing: 10) {
            ProgressView()
            Text(text)
                .font(.caption)
                .foregroundColor(.secondary)
        }
    }

    private static func area(_ m2: Float) -> String {
        String(format: "%.1f m²", m2)
    }

    private static func percent(_ share: Float) -> String {
        String(format: "%.0f %%", 100 * share)
    }

    /// "45 s", "9 min 5 s" or "1 h 12 min".
    private static func duration(_ seconds: Double) -> String {
        guard seconds.isFinite else { return "?" }
        let total = max(0, Int(seconds.rounded()))
        if total < 60 {
            return "\(total) s"
        }
        let minutes = total / 60
        if minutes < 60 {
            return "\(minutes) min \(total % 60) s"
        }
        return "\(minutes / 60) h \(minutes % 60) min"
    }
}

/// Builds or reads the preview off the main thread and publishes its
/// progress.
@MainActor
final class SessionPreviewLoader: ObservableObject {
    @Published private(set) var preview: SessionPreview?
    @Published private(set) var fraction: Double = 0
    @Published private(set) var step = "Reading the session…"
    @Published private(set) var failed = false
    @Published private(set) var title = ""
    private var started = false

    func load(_ session: URL) async {
        title = SessionDirectory.name(of: session)
            ?? session.lastPathComponent
        guard !started else { return }
        started = true
        // The task keeps the loader until the preview is built, so a
        // preview started before leaving the screen is still saved.
        let result = await Task.detached(
            priority: .userInitiated
        ) { () -> SessionPreview? in
            SessionPreviewBuilder.preview(of: session) { fraction, step in
                Task { @MainActor in
                    self.fraction = fraction
                    self.step = step
                }
            }
        }.value
        preview = result
        failed = result == nil
    }
}

/// The point cloud in SceneKit, ARKit world coordinates (y up), first seen
/// from above the side where the session started. Drag to turn about the
/// cloud's centre, pinch to zoom, two fingers to move.
struct PointCloudSceneView: UIViewRepresentable {
    let cloud: SessionPreview.Cloud

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        view.backgroundColor = .black
        view.antialiasingMode = .multisampling2X
        view.rendersContinuously = false
        view.allowsCameraControl = true

        let scene = SCNScene()
        if let geometry = Self.geometry(cloud) {
            scene.rootNode.addChildNode(SCNNode(geometry: geometry))
        }
        let camera = SCNCamera()
        camera.fieldOfView = 60
        camera.automaticallyAdjustsZRange = true
        let eye = SCNNode()
        eye.camera = camera
        let centre: SIMD3<Float> = (cloud.lo + cloud.hi) / 2
        let radius = max(Float(1), simd_length(cloud.hi - cloud.lo) / 2)
        let direction = simd_normalize(SIMD3<Float>(0, 0.9, 1))
        eye.simdPosition = centre + direction * (1.8 * radius)
        eye.simdLook(
            at: centre, up: SIMD3<Float>(0, 1, 0),
            localFront: SIMD3<Float>(0, 0, -1))
        scene.rootNode.addChildNode(eye)

        view.scene = scene
        view.pointOfView = eye
        let controller = view.defaultCameraController
        controller.interactionMode = .orbitTurntable
        controller.target = SCNVector3(centre.x, centre.y, centre.z)
        controller.worldUp = SCNVector3(0, 1, 0)
        controller.inertiaEnabled = true
        return view
    }

    func updateUIView(_ uiView: SCNView, context: Context) {}

    /// Points the size of the cloud's cubes, at least 1 and at most 6
    /// screen points across (as ARCameraView draws the coverage).
    static func geometry(_ cloud: SessionPreview.Cloud) -> SCNGeometry? {
        let n = cloud.count
        guard n > 0, cloud.positions.count >= 12 * n,
              cloud.colors.count >= 12 * n
        else { return nil }
        let floatSize = MemoryLayout<Float>.size
        let vertices = SCNGeometrySource(
            data: cloud.positions, semantic: .vertex, vectorCount: n,
            usesFloatComponents: true, componentsPerVector: 3,
            bytesPerComponent: floatSize, dataOffset: 0,
            dataStride: 3 * floatSize)
        let colours = SCNGeometrySource(
            data: cloud.colors, semantic: .color, vectorCount: n,
            usesFloatComponents: true, componentsPerVector: 3,
            bytesPerComponent: floatSize, dataOffset: 0,
            dataStride: 3 * floatSize)
        var indices = [UInt32](repeating: 0, count: n)
        for i in 0..<n {
            indices[i] = UInt32(i)
        }
        let element = SCNGeometryElement(
            data: indices.withUnsafeBufferPointer { Data(buffer: $0) },
            primitiveType: .point, primitiveCount: n,
            bytesPerIndex: MemoryLayout<UInt32>.size)
        element.pointSize = CGFloat(cloud.cubeSize)
        element.minimumPointScreenSpaceRadius = 1
        element.maximumPointScreenSpaceRadius = 6

        let geometry = SCNGeometry(
            sources: [vertices, colours], elements: [element])
        let material = SCNMaterial()
        material.lightingModel = .constant
        material.diffuse.contents = UIColor.white
        geometry.materials = [material]
        return geometry
    }
}

/// The session's map from above (the capture screen's MiniMapCanvas):
/// pinch to zoom about the centre, drag to move, double-tap to fit. Also
/// the capture screen's full-screen map (MiniMapSheet).
struct FootprintView: View {
    let model: MiniMapModel
    @State private var zoom: CGFloat = 1
    @State private var pan: CGSize = .zero
    @GestureState private var pinch: CGFloat = 1
    @GestureState private var drag: CGSize = .zero

    static let maxZoom: CGFloat = 40

    /// Written out so other files can make one (the private state would
    /// limit the implicit initializer).
    init(model: MiniMapModel) {
        self.model = model
    }

    var body: some View {
        // A pinch scales the shift too, so the point in the middle stays.
        let shift = CGSize(
            width: (pan.width + drag.width) * pinch,
            height: (pan.height + drag.height) * pinch)
        MiniMapCanvas(
            model: model, showScale: true,
            zoom: zoom * pinch, pan: shift)
            .contentShape(Rectangle())
            .gesture(pinchGesture.simultaneously(with: dragGesture))
            .onTapGesture(count: 2) {
                withAnimation(.easeOut(duration: 0.2)) {
                    zoom = 1
                    pan = .zero
                }
            }
    }

    private var pinchGesture: some Gesture {
        MagnifyGesture()
            .updating($pinch) { value, state, _ in
                state = value.magnification
            }
            .onEnded { value in
                let next = min(
                    Self.maxZoom, max(1, zoom * value.magnification))
                let f = next / zoom
                zoom = next
                pan = CGSize(width: pan.width * f, height: pan.height * f)
            }
    }

    private var dragGesture: some Gesture {
        DragGesture()
            .updating($drag) { value, state, _ in
                state = value.translation
            }
            .onEnded { value in
                pan = CGSize(
                    width: pan.width + value.translation.width,
                    height: pan.height + value.translation.height)
            }
    }
}
