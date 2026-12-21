import ARKit
import AVFoundation
import Combine
import CoreMedia
import UIKit

/// Camera Settings' limit on the iPhone camera's exposure time. Auto
/// exposure then stays at or under it and raises ISO instead, so photos
/// taken while walking blur less but are noisier in dim rooms. Auto lets
/// ARKit use up to 1/60 s (2026-12-03: median 4.1 px of motion blur at
/// 1/60 s, 46 of 114 iPhone images over the export's 5 px limit).
enum IPhoneExposureLimit {
    static let key = "iphoneMaxExposure"
    /// Denominators offered (1/120 s, 1/250 s); 0 is auto.
    static let choices = [0, 120, 250]

    /// The chosen limit in seconds, nil for auto.
    static var seconds: Double? {
        let d = UserDefaults.standard.integer(forKey: key)
        guard d > 0, choices.contains(d) else { return nil }
        return 1 / Double(d)
    }
}

/// Manages the ARKit session for LiDAR depth, RGB frames, and 6DoF pose tracking.
final class ARKitCapture: NSObject, ObservableObject {
    private(set) var session: ARSession?
    private var configuration: ARWorldTrackingConfiguration?

    @Published var isRunning = false
    @Published var trackingState: ARCamera.TrackingState = .notAvailable
    @Published var depthOverlayImage: UIImage?
    @Published var speedMps: Double = 0
    @Published var angularRateDps: Double = 0
    @Published var smoothedAngularRateDps: Double = 0
    /// The latest correction ARKit made to its world (a jump of the camera
    /// pose), about 0.2 s after it happened.
    @Published var lastCorrection: TrackingCorrection?
    /// The live check of the next photo (FrameQuality), about 5 times a
    /// second: the most predicted blur and the fastest turn of the last
    /// 0.2 s.
    @Published var blurPx: Double?
    @Published var turnRateDps: Double = 0

    var showDepthOverlay = false
    var showMesh = false {
        didSet { updateSceneReconstruction() }
    }

    /// Injected by CaptureSessionManager so continuous poses feed the shared recorder.
    weak var trajectoryRecorder: TrajectoryRecorder?
    /// Injected by CaptureSessionManager for LiDAR frame recording between photos.
    weak var lidarFrameRecorder: LiDARFrameRecorder?
    /// Injected by CaptureSessionManager for coverage visualization.
    weak var coverageMap: CoverageMap?
    /// Gets lines for the capture log (the exposure limit), on the
    /// thread of the ARSession delegate.
    var onLog: ((String) -> Void)?

    /// IPhoneExposureLimit.seconds when the session started.
    private var exposureLimit: Double?
    /// Frame time of the last check that frames keep to the limit.
    private var exposureCheckTime: TimeInterval = 0
    /// Times the limit was set again because frames went over it (ARKit
    /// can reset the camera's settings when it reconfigures it).
    private var exposureRetries = 0
    private var exposureReported = false
    private static let maxExposureRetries = 5

    private var lastDepthUpdate: TimeInterval = 0
    private var lastSpeedPose: simd_float4x4?
    private var lastSpeedTimestamp: TimeInterval = 0
    private var angularRateHistory: [(time: TimeInterval, dps: Double)] = []
    private var correctionDetector = TrackingCorrectionDetector()
    private var qualityEstimator = FrameQualityEstimator()
    private let qualityLock = NSLock()
    /// Guarded by qualityLock.
    private var latestQuality: FrameQuality?
    /// The most blur and the fastest turn since blurPx and turnRateDps
    /// were last published.
    private var intervalBlurPx: Double?
    private var intervalTurnDps: Double = 0

    /// The FrameQuality of the latest frame, nil before the first. Safe on
    /// any thread.
    var frameQuality: FrameQuality? {
        qualityLock.lock()
        defer { qualityLock.unlock() }
        return latestQuality
    }

    func start() {
        correctionDetector = TrackingCorrectionDetector()
        lastCorrection = nil
        qualityEstimator = FrameQualityEstimator()
        qualityLock.lock()
        latestQuality = nil
        qualityLock.unlock()
        intervalBlurPx = nil
        intervalTurnDps = 0
        blurPx = nil
        turnRateDps = 0
        let config = ARWorldTrackingConfiguration()
        config.frameSemantics = [.sceneDepth, .smoothedSceneDepth]
        if showMesh && ARWorldTrackingConfiguration.supportsSceneReconstruction(.mesh) {
            config.sceneReconstruction = .mesh
        }

        let session = ARSession()
        session.delegate = self
        session.run(config)

        self.session = session
        self.configuration = config
        self.isRunning = true

        exposureLimit = IPhoneExposureLimit.seconds
        exposureCheckTime = 0
        exposureRetries = 0
        exposureReported = false
        if let line = applyExposureLimit() {
            onLog?(line)
        }
    }

    /// Whether a limit was set on the camera since the app started.
    private static var limitApplied = false

    /// Sets the camera's longest auto-exposure time to exposureLimit
    /// (AVCaptureDevice.activeMaxExposureDuration, kept within the active
    /// format's range, as it must be). Without a limit the camera is left
    /// as ARKit set it, or put back to its default if a limit was set
    /// earlier in this run of the app. Returns a line for the log, nil
    /// when there is nothing to report.
    private func applyExposureLimit() -> String? {
        if exposureLimit == nil, !Self.limitApplied { return nil }
        guard let device = ARWorldTrackingConfiguration
            .configurableCaptureDeviceForPrimaryCamera
        else {
            return "iPhone exposure limit: camera not configurable"
        }
        do {
            try device.lockForConfiguration()
        } catch {
            return "iPhone exposure limit: "
                + error.localizedDescription
        }
        defer { device.unlockForConfiguration() }
        guard let limit = exposureLimit else {
            device.activeMaxExposureDuration = .invalid
            Self.limitApplied = false
            return "iPhone exposure limit: off (auto)"
        }
        guard device.exposureMode == .continuousAutoExposure
            || device.exposureMode == .autoExpose
        else {
            return "iPhone exposure limit: camera not in auto exposure"
        }
        let format = device.activeFormat
        let wanted = CMTime(seconds: limit, preferredTimescale: 1_000_000)
        let shortest = format.minExposureDuration
        let longest = format.maxExposureDuration
        let duration = CMTimeMaximum(
            shortest, CMTimeMinimum(longest, wanted))
        device.activeMaxExposureDuration = duration
        Self.limitApplied = true
        return String(
            format: "iPhone exposure limit: 1/%.0f s, ISO up to %.0f",
            1 / duration.seconds, format.maxISO)
    }

    /// Once a second, whether frames keep to the exposure limit; sets it
    /// again if ARKit has reset it (up to maxExposureRetries times), and
    /// logs the first frame's exposure under the limit.
    private func checkExposureLimit(_ frame: ARFrame) {
        guard let limit = exposureLimit,
              frame.timestamp - exposureCheckTime >= 1.0
        else { return }
        exposureCheckTime = frame.timestamp
        let t = frame.camera.exposureDuration
        guard t > 0 else { return }
        if t <= limit * 1.1 {
            if !exposureReported {
                exposureReported = true
                onLog?(String(
                    format: "iPhone exposure now 1/%.0f s", 1 / t))
            }
            return
        }
        guard exposureRetries < Self.maxExposureRetries else { return }
        exposureRetries += 1
        let line = applyExposureLimit() ?? "iPhone exposure limit reset"
        if exposureRetries == Self.maxExposureRetries {
            onLog?(String(
                format: "iPhone exposure still 1/%.0f s after %ld tries;"
                    + " the limit may not apply",
                1 / t, exposureRetries))
        } else {
            onLog?(String(
                format: "iPhone exposure 1/%.0f s over the limit, set"
                    + " again: ", 1 / t) + line)
        }
    }

    func stop() {
        session?.pause()
        session = nil
        isRunning = false
        depthOverlayImage = nil
    }

    private func updateSceneReconstruction() {
        guard let config = configuration, let session = session else { return }
        if showMesh && ARWorldTrackingConfiguration.supportsSceneReconstruction(.mesh) {
            config.sceneReconstruction = .mesh
        } else {
            config.sceneReconstruction = []
        }
        session.run(config)
        // Running the session again can reset the camera's settings.
        if exposureLimit != nil {
            exposureRetries = 0
            _ = applyExposureLimit()
        }
    }

    /// Captures the current ARFrame with all sensor data.
    func captureCurrentFrame() -> ARKitFrameData? {
        guard let frame = session?.currentFrame else { return nil }

        let pose = frame.camera.transform
        let intrinsics = frame.camera.intrinsics
        let timestamp = frame.timestamp

        guard let depthMap = frame.sceneDepth?.depthMap,
              let confidenceMap = frame.sceneDepth?.confidenceMap else {
            return nil
        }

        let smoothedDepth = frame.smoothedSceneDepth?.depthMap

        return ARKitFrameData(
            timestamp: timestamp,
            pose: pose,
            intrinsics: intrinsics,
            imageResolution: frame.camera.imageResolution,
            capturedImage: frame.capturedImage,
            depthMap: depthMap,
            confidenceMap: confidenceMap,
            smoothedDepthMap: smoothedDepth,
            trackingState: Self.trackingLabel(
                frame.camera.trackingState),
            exif: ExposureMetadata.subset(frame.exifData)
        )
    }

    /// Tracking state as saved in pose.json.
    static func trackingLabel(
        _ state: ARCamera.TrackingState
    ) -> String {
        switch state {
        case .normal:
            return "normal"
        case .notAvailable:
            return "notAvailable"
        case .limited(let reason):
            switch reason {
            case .initializing:
                return "limited:initializing"
            case .excessiveMotion:
                return "limited:excessiveMotion"
            case .insufficientFeatures:
                return "limited:insufficientFeatures"
            case .relocalizing:
                return "limited:relocalizing"
            @unknown default:
                return "limited:unknown"
            }
        @unknown default:
            return "unknown"
        }
    }
}

extension ARKitCapture: ARSessionDelegate {
    func session(_ session: ARSession, cameraDidChangeTrackingState camera: ARCamera) {
        DispatchQueue.main.async {
            self.trackingState = camera.trackingState
        }
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        trajectoryRecorder?.recordPose(
            timestamp: frame.timestamp,
            pose: frame.camera.transform
        )
        if let correction = correctionDetector.add(
            time: frame.timestamp, pose: frame.camera.transform)
        {
            DispatchQueue.main.async { self.lastCorrection = correction }
        }
        checkExposureLimit(frame)
        let quality = qualityEstimator.add(frame)
        qualityLock.lock()
        latestQuality = quality
        qualityLock.unlock()
        if let b = quality.blurPx {
            intervalBlurPx = max(intervalBlurPx ?? 0, b)
        }
        intervalTurnDps = max(intervalTurnDps, quality.turnRateDps)
        
        // Record LiDAR frames between photos for denser coverage
        lidarFrameRecorder?.consider(frame)

        let dt = frame.timestamp - lastSpeedTimestamp
        if dt >= 0.2 {
            // Published with the speed, so the overlay redraws once.
            let blur = intervalBlurPx
            let turn = intervalTurnDps
            intervalBlurPx = nil
            intervalTurnDps = 0
            if let prev = lastSpeedPose {
                let cur = frame.camera.transform
                let dx = cur.columns.3 - prev.columns.3
                let dist = sqrt(dx.x * dx.x + dx.y * dx.y + dx.z * dx.z)
                let speed = Double(dist) / dt

                let R_prev = simd_float3x3(
                    SIMD3(prev.columns.0.x, prev.columns.0.y, prev.columns.0.z),
                    SIMD3(prev.columns.1.x, prev.columns.1.y, prev.columns.1.z),
                    SIMD3(prev.columns.2.x, prev.columns.2.y, prev.columns.2.z)
                )
                let R_cur = simd_float3x3(
                    SIMD3(cur.columns.0.x, cur.columns.0.y, cur.columns.0.z),
                    SIMD3(cur.columns.1.x, cur.columns.1.y, cur.columns.1.z),
                    SIMD3(cur.columns.2.x, cur.columns.2.y, cur.columns.2.z)
                )
                let R_delta = R_cur * R_prev.transpose
                let q = simd_quatf(R_delta)
                let angleRad = 2.0 * acos(min(abs(q.real), 1.0))
                let rateDps = Double(angleRad) * 180.0
                    / (.pi * dt)
                let now = frame.timestamp
                angularRateHistory.append(
                    (time: now, dps: rateDps)
                )
                let cutoff = now - 0.5
                angularRateHistory.removeAll {
                    $0.time < cutoff
                }
                let smoothed = angularRateHistory
                    .map(\.dps)
                    .reduce(0, +)
                    / Double(
                        max(angularRateHistory.count, 1)
                    )

                DispatchQueue.main.async {
                    self.speedMps = speed
                    self.angularRateDps = rateDps
                    self.smoothedAngularRateDps = smoothed
                    self.blurPx = blur
                    self.turnRateDps = turn
                }
            }
            lastSpeedPose = frame.camera.transform
            lastSpeedTimestamp = frame.timestamp
        }

        let wantsOverlay = showDepthOverlay
        if wantsOverlay, frame.timestamp - lastDepthUpdate > 0.033 {
            lastDepthUpdate = frame.timestamp
            if let depth = frame.sceneDepth?.depthMap {
                let image = colorizeDepthMap(depth, orientation: .portrait)
                DispatchQueue.main.async { self.depthOverlayImage = image }
            }
        } else if !wantsOverlay {
            DispatchQueue.main.async {
                if self.depthOverlayImage != nil {
                    self.depthOverlayImage = nil
                }
            }
        }
    }

    private func colorizeDepthMap(
        _ depthMap: CVPixelBuffer,
        orientation: UIInterfaceOrientation
    ) -> UIImage? {
        CVPixelBufferLockBaseAddress(depthMap, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(depthMap, .readOnly) }

        let w = CVPixelBufferGetWidth(depthMap)
        let h = CVPixelBufferGetHeight(depthMap)
        guard let base = CVPixelBufferGetBaseAddress(depthMap) else { return nil }
        let floats = base.assumingMemoryBound(to: Float.self)

        var pixels = [UInt8](repeating: 0, count: w * h * 4)
        let maxDepth: Float = 5.0

        for i in 0..<(w * h) {
            let t = min(max(floats[i] / maxDepth, 0), 1)
            let (r, g, b) = Self.jetColor(t)
            pixels[i * 4] = r
            pixels[i * 4 + 1] = g
            pixels[i * 4 + 2] = b
            pixels[i * 4 + 3] = 160
        }

        let colorSpace = CGColorSpaceCreateDeviceRGB()
        guard let ctx = CGContext(
            data: &pixels, width: w, height: h,
            bitsPerComponent: 8, bytesPerRow: w * 4,
            space: colorSpace,
            bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue
        ), let cgImage = ctx.makeImage() else { return nil }

        let imageOrientation: UIImage.Orientation
        switch orientation {
        case .portrait:
            imageOrientation = .right
        case .portraitUpsideDown:
            imageOrientation = .left
        case .landscapeLeft:
            imageOrientation = .up
        case .landscapeRight:
            imageOrientation = .down
        default:
            imageOrientation = .right
        }
        return UIImage(cgImage: cgImage, scale: 1.0, orientation: imageOrientation)
    }

    private static func jetColor(_ t: Float) -> (UInt8, UInt8, UInt8) {
        let r: Float, g: Float, b: Float
        if t < 0.25 {
            r = 0; g = 4 * t; b = 1
        } else if t < 0.5 {
            r = 0; g = 1; b = 1 - 4 * (t - 0.25)
        } else if t < 0.75 {
            r = 4 * (t - 0.5); g = 1; b = 0
        } else {
            r = 1; g = 1 - 4 * (t - 0.75); b = 0
        }
        return (UInt8(r * 255), UInt8(g * 255), UInt8(b * 255))
    }
}
