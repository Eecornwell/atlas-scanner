import ARKit
import simd

/// How sharp an iPhone photo taken now would be, for the scan gate and the
/// blur warning of the capture screen (CaptureSessionManager,
/// CaptureOverlayView).
///
/// Motion blur is predicted with the formula of the export's blur filter
/// (COLMAPExporter.predictedBlurPx): f (w + v / z) t, with the camera's turn
/// rate w and speed v, the exposure time t, the focal length f in pixels and
/// the median high-confidence LiDAR depth z. The export measures w and v
/// over the 0.1 s around the frame; live there is only the past, so they
/// come from the last 0.05 s. Replayed on the trajectories of sessions
/// 2026-12-03 and 2026-12-01, the live and the export's estimate put 89% and
/// 93% of the recorded scans on the same side of 5 px (median difference
/// 0.5 and 0.25 px).
struct FrameQuality {
    /// Why a photo taken now wouldn't be sharp.
    enum Problem: Equatable {
        /// The photo would blur by more than maxBlurPx.
        case blur
        /// The phone turns faster than maxTurnRateDps.
        case turning
        /// ARKit's tracking isn't normal, so the pose may be off.
        case tracking
    }

    /// ARKit time of the frame (systemUptime).
    let timestamp: TimeInterval
    /// Predicted motion blur in pixels of the saved photo. Nil without an
    /// exposure time or a pose from 0.05 to 0.2 s before.
    let blurPx: Double?
    /// Turn rate over the same window; 0 without such a pose.
    let turnRateDps: Double
    let trackingNormal: Bool

    /// Scans wait for a photo with at most this much blur. The export drops
    /// photos over COLMAPExporter.iphoneMaxBlurPx (5 px) by its own
    /// estimate, which the live one misses by about half a pixel. In the
    /// replays with movement-triggered scans, a 4 px gate left 5 of 132
    /// scans (12-03) and 0 of 99 (12-01) over 5 px; a 5 px gate left 29 of
    /// 161 and 3 of 118 over. While walking at 1/60 s, more than half of
    /// the frames are over 4 px; scans are taken in the steadier moments
    /// between steps.
    static let maxBlurPx: Double = 4.0
    /// Over this the overlay asks to turn slower and no scan is taken. At
    /// 1/60 s it's about 20 px of blur.
    static let maxTurnRateDps: Double = 50

    /// Nil when a photo taken now would be sharp enough: tracking normal, a
    /// turn rate up to maxTurnRateDps and blur up to maxBlurPx. A frame
    /// without a blur estimate counts as sharp, as in the export.
    var problem: Problem? {
        if !trackingNormal { return .tracking }
        if turnRateDps > Self.maxTurnRateDps { return .turning }
        if let b = blurPx, b > Self.maxBlurPx { return .blur }
        return nil
    }
}

/// Makes the FrameQuality of each ARFrame (ARKitCapture's delegate).
struct FrameQualityEstimator {
    /// Motion is measured from the newest pose at least this old.
    static let window: TimeInterval = 0.05
    /// No estimate across a longer gap between frames.
    static let maxSpan: TimeInterval = 0.2
    /// The LiDAR depth z is updated this often.
    static let depthInterval: TimeInterval = 0.2
    /// z before the first LiDAR depth, as in the export.
    static let defaultDepth: Float = 2

    private var poses: [(time: TimeInterval, pose: simd_float4x4)] = []
    private var depth = FrameQualityEstimator.defaultDepth
    private var depthTime = -TimeInterval.infinity

    mutating func add(_ frame: ARFrame) -> FrameQuality {
        let now = frame.timestamp
        let pose = frame.camera.transform
        if poses.last.map({ now - $0.time > 1e-6 }) ?? true {
            poses.append((time: now, pose: pose))
        }
        // Keep the newest pose at least `window` old, and those after it.
        if let base = poses.lastIndex(where: { now - $0.time >= Self.window }),
           base > 0
        {
            poses.removeFirst(base)
        }
        if now - depthTime >= Self.depthInterval {
            depthTime = now
            if let z = Self.medianDepth(frame) {
                depth = z
            }
        }
        var tracking = false
        if case .normal = frame.camera.trackingState {
            tracking = true
        }
        guard let base = poses.first,
              now - base.time >= Self.window,
              now - base.time <= Self.maxSpan
        else {
            return FrameQuality(
                timestamp: now, blurPx: nil, turnRateDps: 0,
                trackingNormal: tracking)
        }
        let span = now - base.time
        let turn = Double(Self.rotationAngle(from: base.pose, to: pose))
        let move = Double(simd_distance(
            Self.position(base.pose), Self.position(pose)))
        let exposure = frame.camera.exposureDuration
        // The intrinsics are for imageResolution; rgb.jpg is the
        // capturedImage buffer, whose pixels the export's blur is in.
        let resolutionWidth = Double(frame.camera.imageResolution.width)
        let bufferWidth = Double(CVPixelBufferGetWidth(frame.capturedImage))
        let f = resolutionWidth > 0
            ? Double(frame.camera.intrinsics.columns.0.x) * bufferWidth
                / resolutionWidth
            : 0
        var blur: Double?
        if exposure > 0, exposure < 1, f > 0 {
            blur = f * (turn + move / Double(depth)) / span * exposure
        }
        return FrameQuality(
            timestamp: now, blurPx: blur,
            turnRateDps: turn * 180 / Double.pi / span,
            trackingNormal: tracking)
    }

    /// Angle in radians (0...pi) of the turn from pose a to pose b.
    static func rotationAngle(
        from a: simd_float4x4, to b: simd_float4x4
    ) -> Float {
        var angle = simd_quatf(rotation(a).transpose * rotation(b)).angle
        if angle > .pi {
            angle = 2 * .pi - angle
        }
        return angle
    }

    static func position(_ m: simd_float4x4) -> SIMD3<Float> {
        SIMD3(m.columns.3.x, m.columns.3.y, m.columns.3.z)
    }

    private static func rotation(_ m: simd_float4x4) -> simd_float3x3 {
        simd_float3x3(
            SIMD3(m.columns.0.x, m.columns.0.y, m.columns.0.z),
            SIMD3(m.columns.1.x, m.columns.1.y, m.columns.1.z),
            SIMD3(m.columns.2.x, m.columns.2.y, m.columns.2.z))
    }

    /// Median of the frame's high-confidence LiDAR depths beyond 0.2 m (as
    /// COLMAPExporter's medianHighConfidenceDepth), on every 2nd row and
    /// column. Nil without any.
    private static func medianDepth(_ frame: ARFrame) -> Float? {
        guard let sceneDepth = frame.sceneDepth,
              let confidence = sceneDepth.confidenceMap
        else { return nil }
        let depthMap = sceneDepth.depthMap
        CVPixelBufferLockBaseAddress(depthMap, .readOnly)
        CVPixelBufferLockBaseAddress(confidence, .readOnly)
        defer {
            CVPixelBufferUnlockBaseAddress(confidence, .readOnly)
            CVPixelBufferUnlockBaseAddress(depthMap, .readOnly)
        }
        let w = CVPixelBufferGetWidth(depthMap)
        let h = CVPixelBufferGetHeight(depthMap)
        guard w > 0, h > 0,
              CVPixelBufferGetWidth(confidence) == w,
              CVPixelBufferGetHeight(confidence) == h,
              let depthBase = CVPixelBufferGetBaseAddress(depthMap),
              let confidenceBase = CVPixelBufferGetBaseAddress(confidence)
        else { return nil }
        let depthRow = CVPixelBufferGetBytesPerRow(depthMap)
        let confidenceRow = CVPixelBufferGetBytesPerRow(confidence)
        var values: [Float] = []
        values.reserveCapacity((w / 2 + 1) * (h / 2 + 1))
        for row in stride(from: 0, to: h, by: 2) {
            let d = (depthBase + row * depthRow)
                .assumingMemoryBound(to: Float32.self)
            let c = (confidenceBase + row * confidenceRow)
                .assumingMemoryBound(to: UInt8.self)
            for col in stride(from: 0, to: w, by: 2) {
                let z = d[col]
                // 2: ARConfidenceLevel.high.
                if c[col] == 2, z > 0.2, z.isFinite {
                    values.append(z)
                }
            }
        }
        guard !values.isEmpty else { return nil }
        values.sort()
        return values[values.count / 2]
    }
}
