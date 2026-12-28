import SwiftUI
import ARKit

struct CaptureOverlayView: View {
    @EnvironmentObject var sessionManager: CaptureSessionManager
    @State private var showFlash = false
    @State private var showCalibration = false
    @State private var showConnectionLog = false
    @State private var showMiniMapSheet = false
    /// Set by End when part of the room has no ceiling LiDAR: the alert
    /// asks before the session ends.
    @State private var ceilingWarning: CeilingCoverage.Summary?
    @State private var checkingEnd = false
    @ObservedObject private var livePreview = Insta360LivePreview.shared

    var body: some View {
        ZStack {
            // Depth overlay (tap anywhere to dismiss)
            if sessionManager.showDepthOverlay,
               let depthImage = sessionManager.depthOverlayImage {
                GeometryReader { geo in
                    DepthOverlayUIView(image: depthImage)
                        .frame(
                            width: geo.size.width,
                            height: geo.size.height
                        )
                }
                .ignoresSafeArea()
                .allowsHitTesting(true)
                .onTapGesture { sessionManager.toggleDepthOverlay() }
            }

            // Capture flash
            if showFlash {
                Color.white
                    .ignoresSafeArea()
                    .allowsHitTesting(false)
                    .transition(.opacity)
            }

            VStack {
                VStack(spacing: 6) {
                    // ── Status row: tracking, disk, scan count ──
                    HStack(spacing: 6) {
                        TrackingStateBadge(
                            state: sessionManager.trackingState
                        )

                        Spacer()

                        DiskSpaceBadge(
                            freeGB: sessionManager.freeSpaceGB
                        )

                        Text("Scans: \(sessionManager.scanCount)")
                            .font(.system(
                                .headline,
                                design: .monospaced
                            ))
                            .padding(.horizontal, 12)
                            .padding(.vertical, 6)
                            .background(.ultraThinMaterial)
                            .cornerRadius(8)
                    }

                    // ── Warnings row: speed + motion side by side ──
                    let showSpeed =
                        sessionManager.speedMps > 0.5
                    let showMotion =
                        sessionManager.connectedCameraCount > 0
                    if showSpeed || showMotion {
                        HStack(spacing: 6) {
                            if showSpeed {
                                SpeedWarningBadge(
                                    speedMps: sessionManager
                                        .speedMps
                                )
                            }
                            if showMotion {
                                X5MotionBadge(
                                    angularRateDps: sessionManager
                                        .smoothedAngularRateDps,
                                    holdSteady: sessionManager
                                        .x5HoldSteady
                                )
                            }
                        }
                    }

                    // ── Next iPhone photo: blur and turn check ──
                    if PhotoQualityBadge.isShown(
                        turnRateDps: sessionManager.turnRateDps,
                        wait: sessionManager.scanWait
                    ) {
                        PhotoQualityBadge(
                            blurPx: sessionManager.blurPx,
                            turnRateDps: sessionManager.turnRateDps,
                            wait: sessionManager.scanWait,
                            auto: sessionManager.isAutoCapturing
                        )
                    }

                    // ── Large ARKit correction: stays until dismissed ──
                    if let warning = sessionManager.trackingWarning {
                        TrackingJumpBanner(
                            text: warning,
                            count: sessionManager.largeCorrectionCount
                        ) {
                            sessionManager.trackingWarning = nil
                        }
                    }

                    // ── 360 guide: where to go and what to shoot ──
                    if sessionManager.showPanoramaGuide {
                        TimelineView(.periodic(from: .now, by: 0.25)) { _ in
                            if let hint = sessionManager.panoramaHint() {
                                PanoramaHintBanner(hint: hint)
                            }
                        }
                    }

                    // ── Camera status row ──
                    if let status = sessionManager.cameraStatus {
                        HStack(spacing: 6) {
                            Label(
                                status,
                                systemImage: cameraIcon
                            )
                            .font(.caption.weight(.medium))
                            .foregroundColor(cameraStatusColor)
                            .padding(.horizontal, 10)
                            .padding(.vertical, 6)
                            .background(.ultraThinMaterial)
                            .cornerRadius(8)

                            if showRetryButton {
                                Button {
                                    sessionManager
                                        .retryInsta360Connection()
                                } label: {
                                    Label(
                                        "Retry",
                                        systemImage:
                                            "arrow.clockwise"
                                    )
                                    .font(
                                        .caption.weight(.medium)
                                    )
                                    .padding(.horizontal, 10)
                                    .padding(.vertical, 6)
                                    .background(
                                        .ultraThinMaterial
                                    )
                                    .cornerRadius(8)
                                }
                            }

                            if !sessionManager.isPipelineReady
                                && !sessionManager
                                    .connectedCamerasList
                                    .isEmpty
                            {
                                HStack(spacing: 4) {
                                    ProgressView()
                                        .scaleEffect(0.7)
                                    Text("Warming up\u{2026}")
                                        .font(
                                            .caption
                                                .weight(.medium)
                                        )
                                        .foregroundColor(.orange)
                                }
                                .padding(.horizontal, 10)
                                .padding(.vertical, 6)
                                .background(.ultraThinMaterial)
                                .cornerRadius(8)
                            }

                            Spacer()

                            if !sessionManager.connectionLog
                                .isEmpty
                            {
                                Button {
                                    showConnectionLog.toggle()
                                } label: {
                                    Image(
                                        systemName:
                                            "doc.text"
                                            + ".magnifyingglass"
                                    )
                                    .font(.caption)
                                    .foregroundColor(.white)
                                    .padding(6)
                                    .background(
                                        .ultraThinMaterial
                                    )
                                    .clipShape(Circle())
                                }
                            }
                        }
                    }

                    if showConnectionLog {
                        VStack(spacing: 4) {
                            HStack {
                                Text("Connection Log")
                                    .font(.system(
                                        size: 10,
                                        weight: .bold,
                                        design: .monospaced
                                    ))
                                    .foregroundColor(
                                        .white.opacity(0.7)
                                    )
                                Spacer()
                                Button {
                                    UIPasteboard
                                        .general.string =
                                        sessionManager
                                        .connectionLog
                                        .joined(
                                            separator: "\n"
                                        )
                                } label: {
                                    Label(
                                        "Copy",
                                        systemImage:
                                            "doc.on.doc"
                                    )
                                    .font(.system(
                                        size: 10,
                                        weight: .medium
                                    ))
                                    .foregroundColor(.white)
                                    .padding(
                                        .horizontal, 8
                                    )
                                    .padding(.vertical, 4)
                                    .background(
                                        .white.opacity(0.2)
                                    )
                                    .cornerRadius(4)
                                }
                            }
                            ScrollView {
                                VStack(
                                    alignment: .leading,
                                    spacing: 2
                                ) {
                                    ForEach(
                                        Array(
                                            sessionManager
                                                .connectionLog
                                                .suffix(50)
                                                .enumerated()
                                        ),
                                        id: \.offset
                                    ) { _, line in
                                        Text(line)
                                            .font(.system(
                                                size: 10,
                                                design:
                                                    .monospaced
                                            ))
                                            .foregroundColor(
                                                .white
                                            )
                                    }
                                }
                                .frame(
                                    maxWidth: .infinity,
                                    alignment: .leading
                                )
                            }
                        }
                        .frame(maxHeight: 200)
                        .padding(8)
                        .background(.black.opacity(0.7))
                        .cornerRadius(8)
                    }
                }
                .padding(.horizontal)
                .padding(.top, 8)

                Spacer()

                // Insta360 live preview, as on the SDK sample's
                // take-picture page. It runs for the X6 only.
                if livePreview.isActive,
                   !sessionManager.connectedCamerasList.isEmpty
                {
                    HStack {
                        Insta360PreviewTile(preview: livePreview)
                        Spacer()
                    }
                    .padding(.horizontal, 24)
                }

                // Bottom: thumbnails + capture button + controls
                HStack(alignment: .bottom) {
                    // Mini-map, its toggle, and the thumbnails. The column
                    // is as wide as a thumbnail; the wider map overhangs to
                    // the right, so it doesn't move the capture button.
                    VStack(alignment: .leading, spacing: 6) {
                        if sessionManager.showMiniMap {
                            MiniMapPanel(sessionManager: sessionManager)
                                .frame(width: 150, height: 150)
                                .onTapGesture { showMiniMapSheet = true }
                        }
                        VisToggle(icon: "map", active: sessionManager.showMiniMap) {
                            sessionManager.showMiniMap.toggle()
                        }
                        if let thumb = sessionManager.lastCapturedThumbnail {
                            ThumbnailView(image: thumb, label: "iPhone")
                                .id("iphone-\(sessionManager.thumbnailVersion)")
                        }
                        if let erp = sessionManager.lastInstaERP {
                            ThumbnailView(image: erp, label: "360")
                                .id("insta-\(sessionManager.thumbnailVersion)")
                        }
                        if sessionManager.lastCapturedThumbnail == nil
                            && sessionManager.lastInstaERP == nil {
                            Color.clear.frame(width: 80, height: 80)
                        }
                    }
                    .frame(width: 80, alignment: .leading)
                    // Full screen, so dragging moves the map rather than
                    // the sheet.
                    .fullScreenCover(isPresented: $showMiniMapSheet) {
                        MiniMapSheet(sessionManager: sessionManager)
                    }

                    Spacer()

                    // Capture button
                    if sessionManager.isAutoCapturing {
                        Button {
                            Task { await sessionManager.stopAutoCapture() }
                        } label: {
                            ZStack {
                                RoundedRectangle(cornerRadius: 8)
                                    .fill(.red)
                                    .frame(width: 40, height: 40)
                                Circle()
                                    .stroke(.white, lineWidth: 4)
                                    .frame(width: 82, height: 82)
                            }
                        }
                    } else {
                        Button {
                            Task { await sessionManager.captureScan() }
                        } label: {
                            ZStack {
                                Circle()
                                    .fill(.white)
                                    .frame(width: 72, height: 72)
                                Circle()
                                    .stroke(.white, lineWidth: 4)
                                    .frame(width: 82, height: 82)
                            }
                        }
                        .disabled(!sessionManager.isReadyToCapture)
                        .opacity(sessionManager.isReadyToCapture ? 1.0 : 0.5)
                    }

                    Spacer()

                    VStack(spacing: 8) {
                        // Auto/Manual capture toggle
                        Button {
                            if sessionManager.isAutoCapturing {
                                Task { await sessionManager.stopAutoCapture() }
                            } else {
                                sessionManager.startAutoCapture()
                            }
                        } label: {
                            Text(sessionManager.isAutoCapturing ? "AUTO" : "MAN")
                                .font(.caption2.weight(.bold))
                                .foregroundColor(sessionManager.isAutoCapturing ? .black : .white)
                                .frame(width: 44, height: 44)
                                .background(
                                    sessionManager.isAutoCapturing
                                        ? AnyShapeStyle(.green)
                                        : AnyShapeStyle(.ultraThinMaterial)
                                )
                                .clipShape(Circle())
                        }

                        ForEach(
                            sessionManager.connectedCamerasList
                        ) { cam in
                            let on = sessionManager
                                .isCameraEnabled(cam.id)
                            Button {
                                sessionManager
                                    .toggleCamera(cam.id)
                            } label: {
                                Text(cam.id)
                                    .font(
                                        .system(
                                            size: 9,
                                            weight: .bold,
                                            design: .monospaced
                                        )
                                    )
                                    .lineLimit(1)
                                    .minimumScaleFactor(0.6)
                                    .foregroundColor(
                                        on ? .black : .white
                                    )
                                    .frame(
                                        width: 44, height: 44
                                    )
                                    .background(
                                        on
                                            ? AnyShapeStyle(
                                                .green
                                            )
                                            : AnyShapeStyle(
                                                .ultraThinMaterial
                                            )
                                    )
                                    .clipShape(Circle())
                            }
                        }

                        // Visualization toggles
                        VisToggle(icon: "square.3.layers.3d", active: sessionManager.showMesh) {
                            sessionManager.toggleMesh()
                        }
                        VisToggle(
                            icon: sessionManager.showDepthOverlay ? "xmark" : "camera.filters",
                            active: sessionManager.showDepthOverlay
                        ) {
                            sessionManager.toggleDepthOverlay()
                        }
                        
                        // Coverage visualization toggle
                        VisToggle(icon: "square.dashed", active: sessionManager.showCoverage) {
                            sessionManager.toggleCoverage()
                        }
                        
                        // Panorama guide toggle
                        VisToggle(icon: "globe", active: sessionManager.showPanoramaGuide) {
                            sessionManager.togglePanoramaGuide()
                        }

                        // Quick calibration check
                        if sessionManager.connectedCameraCount > 0 {
                            Button {
                                Task {
                                    await sessionManager
                                        .quickCalibrationCheck()
                                }
                            } label: {
                                ZStack {
                                    Image(systemName: "eye.circle")
                                        .font(.title3)
                                        .foregroundColor(
                                            sessionManager.isCheckingCalib
                                                ? .yellow : .white
                                        )
                                        .frame(width: 44, height: 44)
                                        .background(.ultraThinMaterial)
                                        .clipShape(Circle())
                                    if sessionManager.isCheckingCalib {
                                        ProgressView()
                                            .tint(.white)
                                            .scaleEffect(0.6)
                                    }
                                }
                            }
                            .disabled(sessionManager.isCheckingCalib)
                        }

                        // Full calibration view
                        Button { showCalibration = true } label: {
                            Image(systemName: "scope")
                                .font(.title3)
                                .foregroundColor(.white)
                                .frame(width: 44, height: 44)
                                .background(.ultraThinMaterial)
                                .clipShape(Circle())
                        }

                        // End session, after the ceiling check
                        Button {
                            Task { await endTapped() }
                        } label: {
                            Text("End")
                                .font(.subheadline.weight(.semibold))
                                .foregroundColor(.white)
                                .frame(width: 60, height: 60)
                                .background(.red.opacity(0.8))
                                .clipShape(RoundedRectangle(cornerRadius: 8))
                        }
                        .disabled(checkingEnd)
                    }
                }
                .padding(.horizontal, 24)
                .padding(.bottom, 30)
            }
        }
        .overlay {
            if sessionManager.showCalibCheck,
               let calibImage = sessionManager.calibCheckImage {
                ZStack {
                    Color.black.ignoresSafeArea()
                    Image(uiImage: calibImage)
                        .resizable()
                        .scaledToFit()
                        .ignoresSafeArea()
                    VStack {
                        HStack {
                            Button {
                                sessionManager.dismissCalibCheck()
                            } label: {
                                Label("Close", systemImage: "xmark.circle.fill")
                                    .font(.headline)
                                    .foregroundColor(.white)
                                    .padding(.horizontal, 16)
                                    .padding(.vertical, 10)
                                    .background(.black.opacity(0.7))
                                    .cornerRadius(20)
                            }
                            Spacer()
                        }
                        .padding(.top, 60)
                        .padding(.leading, 20)
                        Spacer()
                    }
                }
                .onTapGesture { sessionManager.dismissCalibCheck() }
                .transition(.opacity)
            }
        }
        .sheet(isPresented: $showCalibration) {
            NavigationStack {
                CalibrationView()
            }
        }
        .alert(
            "Ceiling missing",
            isPresented: Binding(
                get: { ceilingWarning != nil },
                set: { if !$0 { ceilingWarning = nil } }),
            presenting: ceilingWarning
        ) { _ in
            // The map in the corner: no sheet to present while the alert
            // goes away.
            Button("Show Map") { sessionManager.showMiniMap = true }
            Button("End Session") {
                Task { await sessionManager.endSession() }
            }
            Button("Keep Capturing", role: .cancel) {}
        } message: { summary in
            Text(CeilingCoverage.endWarning(summary))
        }
        .onChange(of: sessionManager.captureFlash) { _, flashing in
            guard flashing else { return }
            withAnimation(.easeIn(duration: 0.05)) { showFlash = true }
            DispatchQueue.main.asyncAfter(deadline: .now() + 0.1) {
                withAnimation(.easeOut(duration: 0.2)) { showFlash = false }
                sessionManager.captureFlash = false
            }
        }
    }

    /// End: ends the session, or first asks (ceilingWarning) when part of
    /// the room has no ceiling LiDAR (CeilingCoverage.Summary.warns).
    @MainActor
    private func endTapped() async {
        guard !checkingEnd else { return }
        checkingEnd = true
        let ceiling = await sessionManager.ceilingSummary()
        checkingEnd = false
        if let ceiling, ceiling.warns {
            ceilingWarning = ceiling
        } else {
            await sessionManager.endSession()
        }
    }

    private var showRetryButton: Bool {
        guard let status = sessionManager.cameraStatus else { return false }
        return status.contains("No cameras") || status.contains("disconnected")
    }

    private var cameraIcon: String {
        guard let status = sessionManager.cameraStatus else { return "camera" }
        if status.contains("Connecting") || status.contains("Retrying") {
            return "antenna.radiowaves.left.and.right"
        }
        if status.contains("No cameras") || status.contains("disconnected") {
            return "exclamationmark.triangle"
        }
        return "camera.fill"
    }

    private var cameraStatusColor: Color {
        guard let status = sessionManager.cameraStatus else { return .white }
        if status.contains("Connecting") || status.contains("Retrying") { return .yellow }
        if status.contains("No cameras") || status.contains("disconnected") { return .red }
        if status.contains("/") { return .yellow }
        return .green
    }
}

private struct ThumbnailView: View {
    let image: UIImage
    let label: String

    var body: some View {
        ZStack(alignment: .bottomLeading) {
            Image(uiImage: image)
                .resizable()
                .aspectRatio(contentMode: .fill)
                .frame(width: 80, height: 80)
                .clipShape(RoundedRectangle(cornerRadius: 8))
                .overlay(
                    RoundedRectangle(cornerRadius: 8)
                        .stroke(.white, lineWidth: 2)
                )
                .shadow(radius: 4)

            Text(label)
                .font(.system(size: 9, weight: .bold))
                .foregroundColor(.white)
                .padding(.horizontal, 3)
                .padding(.vertical, 1)
                .background(.black.opacity(0.6))
                .cornerRadius(3)
                .padding(3)
        }
    }
}

private struct VisToggle: View {
    let icon: String
    let active: Bool
    let action: () -> Void

    var body: some View {
        Button(action: action) {
            Image(systemName: icon)
                .font(.callout)
                .foregroundColor(active ? .yellow : .white)
                .frame(width: 40, height: 40)
                .background(.ultraThinMaterial)
                .overlay(active ? Color.yellow.opacity(0.2) : Color.clear)
                .clipShape(Circle())
        }
    }
}

private struct TrackingStateBadge: View {
    let state: ARCamera.TrackingState

    var body: some View {
        HStack(spacing: 6) {
            Circle()
                .fill(color)
                .frame(width: 10, height: 10)
            Text(label)
                .font(.caption.weight(.medium))
        }
        .padding(.horizontal, 10)
        .padding(.vertical, 6)
        .background(.ultraThinMaterial)
        .cornerRadius(8)
    }

    private var color: Color {
        switch state {
        case .normal:
            return .green
        case .limited:
            return .yellow
        case .notAvailable:
            return .red
        @unknown default:
            return .gray
        }
    }

    private var label: String {
        switch state {
        case .normal:
            return "Tracking"
        case .limited(let reason):
            switch reason {
            case .initializing:
                return "Initializing"
            case .excessiveMotion:
                return "Too fast"
            case .insufficientFeatures:
                return "Low features"
            case .relocalizing:
                return "Relocalizing"
            @unknown default:
                return "Limited"
            }
        case .notAvailable:
            return "Not available"
        @unknown default:
            return "Unknown"
        }
    }
}

/// Warning after ARKit made a large correction to its world
/// (CaptureSessionManager.trackingCorrected).
private struct TrackingJumpBanner: View {
    let text: String
    let count: Int
    let dismiss: () -> Void

    var body: some View {
        HStack(alignment: .top, spacing: 8) {
            Image(systemName: "exclamationmark.triangle.fill")
                .font(.body)
            VStack(alignment: .leading, spacing: 2) {
                Text(count > 1 ? "Tracking jump (\(count) this session)" : "Tracking jump")
                    .font(.caption.weight(.bold))
                Text(text)
                    .font(.caption)
                    .fixedSize(horizontal: false, vertical: true)
            }
            Spacer(minLength: 4)
            Button(action: dismiss) {
                Image(systemName: "xmark.circle.fill")
                    .font(.title3)
            }
        }
        .foregroundColor(.red)
        .padding(10)
        .background(Color.red.opacity(0.15))
        .background(.ultraThinMaterial)
        .cornerRadius(8)
    }
}

private struct DiskSpaceBadge: View {
    let freeGB: Double

    var body: some View {
        let color: Color = freeGB < 1 ? .red
            : freeGB < 5 ? .yellow : .white
        Text(String(format: "%.1f GB", freeGB))
            .font(.system(.caption, design: .monospaced))
            .fontWeight(.medium)
            .foregroundColor(color)
            .padding(.horizontal, 8)
            .padding(.vertical, 6)
            .background(.ultraThinMaterial)
            .cornerRadius(8)
    }
}

private struct SpeedWarningBadge: View {
    let speedMps: Double

    var body: some View {
        let severity: Color = speedMps > 1.0 ? .red : .yellow
        HStack(spacing: 4) {
            Image(systemName: "exclamationmark.triangle.fill")
                .font(.caption2)
            Text("Slow down")
                .font(.caption.weight(.bold))
        }
        .foregroundColor(severity)
        .padding(.horizontal, 12)
        .padding(.vertical, 6)
        .background(severity.opacity(0.15))
        .background(.ultraThinMaterial)
        .cornerRadius(8)
    }
}

private struct X5MotionBadge: View {
    let angularRateDps: Double
    let holdSteady: Bool

    private var icon: String {
        holdSteady ? "hand.raised.fill"
            : angularRateDps < 2.0
                ? "checkmark.circle.fill"
                : "hand.raised.fill"
    }

    private var label: String {
        holdSteady ? "Hold still"
            : angularRateDps < 2.0
                ? "X5 ready" : "Hold steady"
    }

    private var color: Color {
        holdSteady ? .yellow
            : angularRateDps < 2.0 ? .green : .orange
    }

    var body: some View {
        HStack(spacing: 4) {
            Image(systemName: icon)
                .font(.caption2)
            Text(label)
                .font(.caption.weight(.bold))
        }
        .foregroundColor(color)
        .padding(.horizontal, 12)
        .padding(.vertical, 6)
        .background(color.opacity(0.15))
        .background(.ultraThinMaterial)
        .cornerRadius(8)
    }
}

/// The live check of the next iPhone photo (FrameQuality). Orange while a
/// scan waits for a sharp photo (CaptureSessionManager.scanWait), red while
/// the phone turns faster than FrameQuality.maxTurnRateDps. A blurry frame
/// alone shows nothing: while walking, most frames are.
private struct PhotoQualityBadge: View {
    let blurPx: Double?
    let turnRateDps: Double
    let wait: FrameQuality.Problem?
    /// Auto capture: the user is walking, so the advice is to slow down.
    let auto: Bool

    static func isShown(
        turnRateDps: Double, wait: FrameQuality.Problem?
    ) -> Bool {
        wait != nil || turnRateDps > FrameQuality.maxTurnRateDps
    }

    private var label: String {
        let blur = blurPx.map { String(format: " (%.0f px blur)", $0) } ?? ""
        switch wait {
        case .tracking:
            return "Photo waits for tracking"
        case .turning:
            return "Turn slower for a sharp photo"
        case .blur:
            return (auto ? "Slow down" : "Hold still")
                + " for a sharp photo" + blur
        case nil:
            return "Turn slower"
        }
    }

    private var color: Color {
        wait != nil ? .orange : .red
    }

    var body: some View {
        HStack(spacing: 4) {
            Image(systemName: wait != nil
                ? "hourglass" : "exclamationmark.triangle.fill")
                .font(.caption2)
            Text(label)
                .font(.caption.weight(.bold))
        }
        .foregroundColor(color)
        .padding(.horizontal, 12)
        .padding(.vertical, 6)
        .background(color.opacity(0.15))
        .background(.ultraThinMaterial)
        .cornerRadius(8)
    }
}

/// The 360 guide's directions (PanoramaGuide.hint) while the guide is on.
/// The arrow points from where the phone looks to the next spot.
private struct PanoramaHintBanner: View {
    let hint: PanoramaHint

    var body: some View {
        HStack(spacing: 10) {
            Image(systemName: hint.arrowDegrees == nil ? "globe" : "arrow.up")
                .font(.title3.weight(.bold))
                .rotationEffect(.degrees(hint.arrowDegrees ?? 0))
                .frame(width: 28, height: 28)
            VStack(alignment: .leading, spacing: 2) {
                Text(hint.instruction)
                    .font(.caption.weight(.bold))
                Text(hint.detail)
                    .font(.caption2)
                    .opacity(0.8)
            }
            Spacer(minLength: 0)
        }
        .foregroundColor(.white)
        .padding(.horizontal, 10)
        .padding(.vertical, 6)
        .background(Color(red: 0, green: 0.85, blue: 1).opacity(0.2))
        .background(.ultraThinMaterial)
        .cornerRadius(8)
    }
}

private struct DepthOverlayUIView: UIViewRepresentable {
    let image: UIImage

    func makeUIView(context: Context) -> UIImageView {
        let iv = UIImageView()
        iv.contentMode = .scaleAspectFill
        iv.clipsToBounds = true
        iv.alpha = 0.6
        return iv
    }

    func updateUIView(_ uiView: UIImageView, context: Context) {
        uiView.image = image
    }
}
