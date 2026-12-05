import Foundation
import simd

/// A correction ARKit made to its world between two camera poses. Apple
/// describes these jumps as world tracking correcting its drift, often when
/// it recognises a place it has seen before. Walking corrections are a few cm
/// and well under a degree. In session 2026-12-03_09-44-33 ARKit moved its
/// world by 51 cm and 3.4° at once after a 5-minute loop, and the scans on
/// the two sides of it did not line up: bundle adjustment could not tie them
/// together, and undoing the jump did not either.
///
/// The processing pipeline (bundle_adjust_model.py, arkit_corrections and
/// relocalised_frames) finds corrections in raw/trajectory.json with the same
/// rules and sizes, cuts the session at each large one and keeps only the
/// part with the most images.
struct TrackingCorrection: Codable {
    /// ARKit times of the last pose before and the first pose after it.
    let start: Double
    let end: Double
    /// How far it moved the camera, against the path the camera was on.
    let shiftM: Float
    /// How far it turned the camera about gravity (ARKit's y axis).
    let yawDeg: Float

    static let largeShiftM: Float = 0.20
    static let largeYawDeg: Float = 1.5

    /// Large enough that the scans before and after it don't line up.
    var isLarge: Bool {
        shiftM >= Self.largeShiftM || abs(yawDeg) >= Self.largeYawDeg
    }
}

/// Finds TrackingCorrections in ARKit's camera poses, fed one at a time in
/// time order (each ARFrame live, or a recorded trajectory at export).
///
/// A jump is a step between consecutive poses that moves more than 3 cm at
/// over 1.5 m/s (walking moves about 0.3 cm per 60 Hz frame), or (60 Hz poses
/// only) turns more than 0.5° beyond the median turn of the 10 steps on
/// either side, since a correction about a point near the camera barely
/// moves it. Jumps less than 0.1 s apart form one correction. Its size is
/// measured against the path the camera would have taken through it at the
/// velocity and turn rate of the 10 poses on either side. A correction is
/// reported 10 poses after its last jump (about 0.2 s), when those poses
/// are in.
struct TrackingCorrectionDetector {
    static let minStepM: Float = 0.03
    static let minSpeed: Float = 1.5
    static let minTurnDeg: Float = 0.5
    static let mergeSeconds = 0.1
    static let context = 10

    private var times: [Double] = []
    private var poses: [simd_float4x4] = []
    /// Step i goes from pose i to pose i + 1.
    private var moves: [Float] = []
    private var turns: [Float] = []
    /// Steps before this one are classified.
    private var nextStep = 0
    /// Pose before the first and pose after the last jump of the open
    /// correction.
    private var runStart: Int?
    private var runEnd: Int?

    /// Adds the next pose. Returns a correction once the poses after it are
    /// in.
    mutating func add(
        time: Double, pose: simd_float4x4
    ) -> TrackingCorrection? {
        if let last = times.last, time - last <= 1e-6 { return nil }
        times.append(time)
        poses.append(pose)
        let n = times.count
        if n >= 2 {
            moves.append(simd_length(
                Self.position(poses[n - 1]) - Self.position(poses[n - 2])))
            turns.append(Self.degrees(simd_length(Self.rotationVector(
                Self.rotation(poses[n - 2]).transpose
                    * Self.rotation(poses[n - 1])))))
        }
        var found: TrackingCorrection?
        // A step is classified once the `context` steps after it are in.
        while nextStep + Self.context < moves.count {
            let j = nextStep
            nextStep += 1
            if let end = runEnd, times[j] - times[end] >= Self.mergeSeconds,
               let start = runStart
            {
                found = measure(start: start, end: end)
                runStart = nil
                runEnd = nil
            }
            if isJump(j) {
                if runStart == nil { runStart = j }
                runEnd = j + 1
            }
        }
        trim()
        return found
    }

    /// After the last pose: classifies the steps still waiting for poses
    /// after them and returns the corrections that were still open.
    mutating func finish() -> [TrackingCorrection] {
        var found: [TrackingCorrection] = []
        while nextStep < moves.count {
            let j = nextStep
            nextStep += 1
            if let end = runEnd, times[j] - times[end] >= Self.mergeSeconds,
               let start = runStart
            {
                found.append(measure(start: start, end: end))
                runStart = nil
                runEnd = nil
            }
            if isJump(j) {
                if runStart == nil { runStart = j }
                runEnd = j + 1
            }
        }
        if let start = runStart, let end = runEnd {
            found.append(measure(start: start, end: end))
            runStart = nil
            runEnd = nil
        }
        return found
    }

    /// Every correction in a recorded trajectory, in time order.
    static func corrections(
        in trajectory: [(timestamp: Double, pose: simd_float4x4)]
    ) -> [TrackingCorrection] {
        var detector = TrackingCorrectionDetector()
        var found: [TrackingCorrection] = []
        for sample in trajectory {
            if let c = detector.add(time: sample.timestamp, pose: sample.pose) {
                found.append(c)
            }
        }
        return found + detector.finish()
    }

    private func isJump(_ j: Int) -> Bool {
        let dt = Float(times[j + 1] - times[j])
        if moves[j] > Self.minStepM, moves[j] > Self.minSpeed * dt {
            return true
        }
        // At 10 Hz (older sessions) a fast turn changes by degrees per pose.
        guard dt <= 1.0 / 30 else { return false }
        let lo = max(j - Self.context, 0)
        let hi = min(j + Self.context, turns.count - 1)
        let window = turns[lo...hi].sorted()
        return turns[j] - window[window.count / 2] > Self.minTurnDeg
    }

    private func measure(start a: Int, end b: Int) -> TrackingCorrection {
        let lo = max(a - Self.context, 0)
        let hi = min(b + Self.context, times.count - 1)
        var v = SIMD3<Float>(repeating: 0)
        var w = SIMD3<Float>(repeating: 0)
        var k: Float = 0
        if a > lo {
            let dt = Float(times[a] - times[lo])
            v += (Self.position(poses[a]) - Self.position(poses[lo])) / dt
            w += Self.rotationVector(Self.rotation(poses[lo]).transpose
                * Self.rotation(poses[a])) / dt
            k += 1
        }
        if hi > b {
            let dt = Float(times[hi] - times[b])
            v += (Self.position(poses[hi]) - Self.position(poses[b])) / dt
            w += Self.rotationVector(Self.rotation(poses[b]).transpose
                * Self.rotation(poses[hi])) / dt
            k += 1
        }
        if k > 0 {
            v /= k
            w /= k
        }
        let span = Float(times[b] - times[a])
        let rotationA = Self.rotation(poses[a])
        let predictedR = rotationA * Self.rotationMatrix(w * span)
        let predictedC = Self.position(poses[a]) + v * span
        let turn = Self.rotationVector(
            Self.rotation(poses[b]) * predictedR.transpose)
        return TrackingCorrection(
            start: times[a], end: times[b],
            shiftM: simd_length(Self.position(poses[b]) - predictedC),
            yawDeg: Self.degrees(turn.y))
    }

    /// Drops poses no open correction or later classification needs.
    private mutating func trim() {
        let keepFrom = (runStart ?? nextStep) - Self.context
        let drop = min(keepFrom, nextStep) - 1
        guard drop > 2 * Self.context else { return }
        times.removeFirst(drop)
        poses.removeFirst(drop)
        moves.removeFirst(drop)
        turns.removeFirst(drop)
        nextStep -= drop
        if let s = runStart { runStart = s - drop }
        if let e = runEnd { runEnd = e - drop }
    }

    private static func position(_ m: simd_float4x4) -> SIMD3<Float> {
        SIMD3(m.columns.3.x, m.columns.3.y, m.columns.3.z)
    }

    private static func rotation(_ m: simd_float4x4) -> simd_float3x3 {
        simd_float3x3(
            SIMD3(m.columns.0.x, m.columns.0.y, m.columns.0.z),
            SIMD3(m.columns.1.x, m.columns.1.y, m.columns.1.z),
            SIMD3(m.columns.2.x, m.columns.2.y, m.columns.2.z))
    }

    /// Axis times angle (radians, at most pi) of a rotation matrix.
    private static func rotationVector(_ m: simd_float3x3) -> SIMD3<Float> {
        var q = simd_quatf(m)
        if q.real < 0 { q = simd_quatf(real: -q.real, imag: -q.imag) }
        let s = simd_length(q.imag)
        guard s > 1e-7 else { return 2 * q.imag }
        return q.imag / s * (2 * atan2(s, q.real))
    }

    private static func rotationMatrix(_ v: SIMD3<Float>) -> simd_float3x3 {
        let angle = simd_length(v)
        guard angle > 1e-7 else { return matrix_identity_float3x3 }
        return simd_float3x3(simd_quatf(angle: angle, axis: v / angle))
    }

    private static func degrees(_ radians: Float) -> Float {
        radians * 180 / .pi
    }
}
