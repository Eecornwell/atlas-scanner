import Foundation
import simd

/// The numbers of a saved session for the session viewer's Summary: its
/// photos, its finished export (images and points3D), and how ARKit's
/// tracking went (corrections, jumps, limited tracking) over its path.
/// Coverage and the viewer's point cloud come from SessionPreview.
struct SessionReport: Sendable {
    struct Export: Sendable {
        let date: Date
        /// ExportTrace.Finished.details, e.g. "tiles 3072 px, 2,009,507
        /// LiDAR points".
        let details: String
        let iphoneImages: Int
        /// 360 tiles, or fisheye images.
        let images360: Int
        /// The 360 photos went out as fisheye images (fisheye_front and
        /// fisheye_back), not tiles.
        let fisheye: Bool
        /// points3D.bin's point count.
        let points: Int?

        /// "LiDAR" or "SfM", as the trace names points3D's source.
        var pointSource: String? {
            if details.contains("SfM points") { return "SfM" }
            if details.contains("LiDAR points") { return "LiDAR" }
            return nil
        }
    }

    var scans = 0
    /// Scans with an iPhone photo.
    var iphoneImages = 0
    /// Scans with a 360 photo, and the 360 photo files.
    var shots360 = 0
    var photos360 = 0
    var export: Export?

    /// First to last trajectory pose, seconds.
    var duration: Double?
    /// Length of the phone's path, metres (steps of at least 5 cm).
    var pathLength: Double?

    /// ARKit's corrections of its world between the first and the last
    /// scan (ARKitTrackingCheck), the large ones that split the session,
    /// the largest, and all their shifts added up.
    var corrections = 0
    var largeCorrections = 0
    var largestShiftCm: Float = 0
    var largestYawDeg: Float = 0
    var totalShiftCm: Float = 0
    /// Steps over 5 cm between consecutive poses.
    var jumps = 0
    var limitedScans = 0
    var trackingSummary = ""

    /// Corrections added up per 10 m of path, cm.
    var shiftPer10m: Double? {
        guard let path = pathLength, path >= 1 else { return nil }
        return Double(totalShiftCm) / path * 10
    }

    /// Reads the session's files: call it off the main thread.
    static func make(session: URL) -> SessionReport {
        var r = SessionReport()
        let fm = FileManager.default
        let scans = DataRecorder(sessionDirectory: session)
            .buildExportData(sessionDirectory: session)
        r.scans = scans.count
        for scan in scans {
            if let url = scan.iphoneImageURL, fm.fileExists(atPath: url.path) {
                r.iphoneImages += 1
            }
            if !scan.insta360ImageURLs.isEmpty {
                r.shots360 += 1
            }
            r.photos360 += scan.insta360ImageURLs.count
        }

        if let done = ExportTrace.finished(sessionDirectory: session) {
            let images = session.appendingPathComponent("colmap/images")
            let iphone = fileCount(
                images.appendingPathComponent("face_iphone"))
            var others = 0
            var fisheye = false
            let dirs = (try? fm.contentsOfDirectory(
                at: images, includingPropertiesForKeys: nil)) ?? []
            for dir in dirs where dir.lastPathComponent != "face_iphone" {
                let n = fileCount(dir)
                others += n
                if n > 0, dir.lastPathComponent.hasPrefix("fisheye_") {
                    fisheye = true
                }
            }
            r.export = Export(
                date: done.date, details: done.details,
                iphoneImages: iphone, images360: others, fisheye: fisheye,
                points: pointCount(session))
        }

        let trajectory = COLMAPExporter.loadTrajectory(
            sessionDirectory: session)
        if let traj = trajectory, let first = traj.first,
           let last = traj.last
        {
            r.duration = last.timestamp - first.timestamp
            r.pathLength = pathLength(traj)
        }
        let check = ARKitTrackingCheck.run(
            sessionDirectory: session, trajectory: trajectory)
        r.corrections = check.corrections.count
        r.largeCorrections = check.corrections.filter { $0.large }.count
        if let top = check.corrections.max(by: { $0.shiftCm < $1.shiftCm }) {
            r.largestShiftCm = top.shiftCm
            r.largestYawDeg = abs(top.yawDeg)
        }
        r.totalShiftCm = check.corrections.reduce(0) { $0 + $1.shiftCm }
        r.jumps = check.jumps.count
        r.limitedScans = check.limitedScans.count
        r.trackingSummary = check.summary
        return r
    }

    /// Visible files in `dir` (not in its subfolders).
    private static func fileCount(_ dir: URL) -> Int {
        let names = (try? FileManager.default.contentsOfDirectory(
            atPath: dir.path)) ?? []
        return names.filter { !$0.hasPrefix(".") }.count
    }

    /// The point count at the start of points3D.bin (UInt64,
    /// little-endian).
    private static func pointCount(_ session: URL) -> Int? {
        let url = session.appendingPathComponent(
            "colmap/sparse/0/points3D.bin")
        guard let handle = try? FileHandle(forReadingFrom: url) else {
            return nil
        }
        defer { try? handle.close() }
        guard let head = try? handle.read(upToCount: 8), head.count == 8
        else { return nil }
        var n: UInt64 = 0
        for (i, byte) in head.enumerated() {
            n |= UInt64(byte) << (8 * UInt64(i))
        }
        return n < UInt64(Int.max) ? Int(n) : nil
    }

    private static func pathLength(
        _ traj: [(timestamp: Double, pose: simd_float4x4)]
    ) -> Double {
        guard let first = traj.first else { return 0 }
        var anchor = SIMD3<Float>(
            first.pose.columns.3.x, first.pose.columns.3.y,
            first.pose.columns.3.z)
        var total = 0.0
        for p in traj {
            let q = SIMD3<Float>(
                p.pose.columns.3.x, p.pose.columns.3.y, p.pose.columns.3.z)
            let d = simd_distance(anchor, q)
            if d >= 0.05 {
                total += Double(d)
                anchor = q
            }
        }
        return total
    }
}

/// Makes the SessionReport off the main thread.
@MainActor
final class SessionReportLoader: ObservableObject {
    @Published private(set) var report: SessionReport?
    private var started = false

    func load(_ session: URL) async {
        guard !started else { return }
        started = true
        report = await Task.detached(priority: .userInitiated) {
            SessionReport.make(session: session)
        }.value
    }
}
