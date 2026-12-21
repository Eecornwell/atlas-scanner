import SceneKit
import SwiftUI
import simd

/// A saved session's coloured point cloud and coverage footprint, opened
/// from the session list and the export screen. The first view of a
/// session builds both from its files (SessionPreviewBuilder: a few
/// seconds); later views read the saved result.
struct SessionViewerView: View {
    let sessionDirectory: URL
    @StateObject private var loader = SessionPreviewLoader()
    @State private var mode: Mode = .cloud

    enum Mode: String, CaseIterable, Identifiable {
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
        .padding(.top, 8)
        .navigationTitle(loader.title)
        .navigationBarTitleDisplayMode(.inline)
        .task { await loader.load(sessionDirectory) }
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
            }
        }
    }

    private func scanText(_ n: Int) -> String {
        n == 1 ? "1 scan" : "\(n) scans"
    }

    private func cloudLine(_ p: SessionPreview) -> String {
        // 2 or 2.5 (cm).
        let tenths = Int((p.cloud.cubeSize * 1000).rounded())
        let cm = tenths % 10 == 0
            ? "\(tenths / 10)" : String(format: "%.1f", Double(tenths) / 10)
        var s = p.cloud.count.formatted()
        s += " points in \(cm) cm cubes, from " + scanText(p.scans)
        if p.lidarFrames > 0 {
            s += " and \(p.lidarFrames.formatted()) LiDAR frames"
        }
        return s + "."
    }

    private func footprintLine(_ p: SessionPreview) -> String {
        var s = String(format: "%.1f m² covered from above", p.area)
        if p.area > 0 {
            let share = 100 * p.sharpArea / p.area
            s += String(format: ", %.0f %% with a sharp photo", share)
        }
        s += ". " + scanText(p.scans)
        if p.blurryScans > 0 {
            s += " (\(p.blurryScans) blurry)"
        }
        if p.shots > 0 {
            s += ", \(p.shots) with a 360 photo"
        }
        return s + ". " + Self.footprintHelp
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
/// pinch to zoom about the centre, drag to move, double-tap to fit.
struct FootprintView: View {
    let model: MiniMapModel
    @State private var zoom: CGFloat = 1
    @State private var pan: CGSize = .zero
    @GestureState private var pinch: CGFloat = 1
    @GestureState private var drag: CGSize = .zero

    static let maxZoom: CGFloat = 40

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
