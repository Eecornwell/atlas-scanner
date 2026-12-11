import Foundation
import simd

/// Rig calibration results of earlier sessions, kept per 360 camera in
/// Documents/atlas_sessions/rig_calibration_history.json, next to the
/// Camera Settings (multi_camera.json).
///
/// Each applied RigCalibrator result is stored as the mount the export
/// used (COLMAPExporter.mount): the rotation with the correction folded
/// in, and the 360 camera's centre in the rig frame. A mount doesn't
/// depend on the Mount Position it was measured against, so results from
/// before and after a Camera Settings change average together.
///
/// The average is the tile-weighted mean of the newest `maxAveraged`
/// results that agree with each other. A result more than `resetDeg` from
/// the average is held aside. If the next result agrees with it, the
/// average starts again from those two (the camera moved on its mount);
/// if not, it stays left out. The centre is the mean of the results whose
/// tiles agreed on the centre move (RigCalibrator applied it), nil if
/// none did.
///
/// With "Calibrate rig before export" on, the export uses the average
/// when the session can't be calibrated (plan(for:...)). Camera Settings
/// can write it into the Mount Position (Estimate.mountPosition).
enum RigCalibrationHistory {
    /// 2026-12-01 and 12-03, same X5 and mount: 0.77 deg apart.
    static let resetDeg: Float = 1.0
    static let maxAveraged = 10
    static let maxStored = 200
    /// The average isn't used if it is further than this from the Mount
    /// Position (RigCalibrator's limits for one session).
    static let maxCorrectionDeg: Float = 30
    static let maxShiftCm: Float = 25

    static let fileName = "rig_calibration_history.json"

    static var fileURL: URL {
        SessionDirectory.legacySessionsDirectory
            .appendingPathComponent(fileName)
    }

    struct Entry: Codable {
        /// When the session was captured (captureDate(of:)).
        let date: Date
        /// Session folder name. A new export of the session replaces
        /// its entry.
        let session: String
        /// The camera the result belongs to (cameraKey(photo:camera:)).
        let cameraKey: String
        /// Camera Settings entry the export used.
        let cameraId: String
        /// Camera Settings values the calibration measured against.
        let mountPosition: RigidTransform
        /// Mount rotation as a quaternion (w, x, y, z): the camera matrix
        /// rotation with the correction folded in.
        let rotation: [Double]
        /// 360 camera centre in the rig frame (x right, y down,
        /// z forward), metres: the Mount Position's plus the measured
        /// move.
        let centre: [Double]
        /// Whether the tiles agreed on the centre move (it was applied).
        let centreMeasured: Bool
        let correctionDeg: Double
        let tilesSolved: Int
        let tilesTotal: Int
        let errorBeforeDeg: Double
        let errorAfterDeg: Double

        var quaternion: simd_quatf? {
            guard rotation.count == 4 else { return nil }
            let q = simd_quatf(
                ix: Float(rotation[1]), iy: Float(rotation[2]),
                iz: Float(rotation[3]), r: Float(rotation[0]))
            let n = simd_length(q.vector)
            guard n.isFinite, n > 0.5 else { return nil }
            return q.normalized
        }

        var centreVector: SIMD3<Float>? {
            guard centre.count == 3 else { return nil }
            let c = SIMD3<Float>(
                Float(centre[0]), Float(centre[1]), Float(centre[2]))
            guard c.x.isFinite, c.y.isFinite, c.z.isFinite
            else { return nil }
            return c
        }

        /// Results with more tiles count more in the average.
        var weight: Float { Float(max(1, tilesSolved)) }
    }

    private struct File: Codable {
        var version: Int
        var entries: [Entry]
    }

    // MARK: - Storage

    /// All stored results, oldest first.
    static func load() -> [Entry] {
        let url = fileURL
        guard let data = try? Data(contentsOf: url) else { return [] }
        let decoder = JSONDecoder()
        decoder.dateDecodingStrategy = .iso8601
        if let file = try? decoder.decode(File.self, from: data) {
            return file.entries.sorted { $0.date < $1.date }
        }
        // Keep an unreadable file aside rather than write over it.
        let aside = url.deletingPathExtension()
            .appendingPathExtension("unreadable.json")
        try? FileManager.default.removeItem(at: aside)
        try? FileManager.default.moveItem(at: url, to: aside)
        print("[RigHistory] \(fileName) unreadable, moved aside")
        return []
    }

    private static func save(_ entries: [Entry]) {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        encoder.dateEncodingStrategy = .iso8601
        do {
            try FileManager.default.createDirectory(
                at: fileURL.deletingLastPathComponent(),
                withIntermediateDirectories: true)
            let data = try encoder.encode(
                File(version: 1, entries: entries))
            try data.write(to: fileURL, options: .atomic)
        } catch {
            print("[RigHistory] save failed: \(error.localizedDescription)")
        }
    }

    /// Stores an applied result, replacing an earlier export of the same
    /// session with the same camera.
    @discardableResult
    static func record(
        _ result: RigCalibrator.Result,
        session: URL, cameraKey: String, camera: CameraConfig
    ) -> Entry? {
        guard result.status == .applied else { return nil }
        let m = COLMAPExporter.mount(
            camera.extrinsic,
            correction: result.rigCorrectionForExport,
            shift: result.correctionD)
        let q = simd_quatf(m.rotation).normalized
        let entry = Entry(
            date: captureDate(of: session),
            session: session.lastPathComponent,
            cameraKey: cameraKey,
            cameraId: camera.id,
            mountPosition: camera.extrinsic,
            rotation: [Double(q.real), Double(q.imag.x),
                       Double(q.imag.y), Double(q.imag.z)],
            centre: [Double(m.centre.x), Double(m.centre.y),
                     Double(m.centre.z)],
            centreMeasured: simd_length(result.rigShiftForExport) > 0,
            correctionDeg: Double(result.correctionAngleDeg),
            tilesSolved: result.facesUsed,
            tilesTotal: result.facesTotal,
            errorBeforeDeg: Double(result.errorBeforeDeg),
            errorAfterDeg: Double(result.errorAfterDeg))
        // JSONEncoder can't write NaN or infinity: one such entry would
        // stop the file from being saved again.
        let mp = camera.extrinsic
        var numbers: [Double] = entry.rotation + entry.centre
        numbers += [entry.correctionDeg, entry.errorBeforeDeg,
                    entry.errorAfterDeg]
        numbers += [mp.roll, mp.pitch, mp.yaw, mp.x, mp.y, mp.z]
        guard numbers.allSatisfy({ $0.isFinite }) else {
            print("[RigHistory] result not stored: not finite")
            return nil
        }
        var entries = load().filter {
            !($0.session == entry.session && $0.cameraKey == cameraKey)
        }
        entries.append(entry)
        entries.sort { $0.date < $1.date }
        if entries.count > maxStored {
            entries.removeFirst(entries.count - maxStored)
        }
        save(entries)
        return entry
    }

    /// Removes a camera's results (after it was remounted).
    static func clear(cameraKey: String) {
        save(load().filter { $0.cameraKey != cameraKey })
    }

    /// When a session was captured: its folder name
    /// (session_yyyy-MM-dd_HH-mm-ss), else the folder's creation date.
    /// Results are ordered by this, so a new export of an old session
    /// doesn't count as the newest result.
    static func captureDate(of session: URL) -> Date {
        let fmt = DateFormatter()
        fmt.locale = Locale(identifier: "en_US_POSIX")
        fmt.timeZone = .current
        fmt.dateFormat = "'session_'yyyy-MM-dd_HH-mm-ss"
        if let d = fmt.date(from: session.lastPathComponent) { return d }
        let created = try? session.resourceValues(
            forKeys: [.creationDateKey]).creationDate
        return created ?? Date()
    }

    // MARK: - Camera keys

    /// The key a camera's results are kept under: the serial in its
    /// photos' factory calibration, else the Camera Settings serial,
    /// else the Camera Settings id.
    static func cameraKey(photo: URL?, camera: CameraConfig) -> String {
        if let photo,
           let serial = InstaLensCalibration.load(url: photo)?.serial,
           !serial.isEmpty
        {
            return serial
        }
        return settingsKey(camera)
    }

    private static func settingsKey(_ camera: CameraConfig) -> String {
        let s = camera.serial.trimmingCharacters(
            in: .whitespacesAndNewlines)
        return s.isEmpty ? camera.id : s
    }

    /// The key of a Camera Settings entry's results: its serial if
    /// results are stored under it, else the key of the newest result
    /// exported with this entry. Nil if there are none.
    static func cameraKey(
        forSettings camera: CameraConfig, in entries: [Entry]
    ) -> String? {
        let s = settingsKey(camera)
        if entries.contains(where: { $0.cameraKey == s }) { return s }
        let own = entries.filter { $0.cameraId == camera.id }
        return own.max { $0.date < $1.date }?.cameraKey
    }

    // MARK: - Average

    struct Estimate {
        /// Results in the average, oldest first.
        let used: [Entry]
        /// Results stored for this camera.
        let stored: Int
        /// Newer results left out: more than resetDeg from the average,
        /// with no later result agreeing with them yet.
        let heldAside: Int
        /// Mean mount rotation (camera matrix, as COLMAPExporter.mount).
        let rotation: simd_float3x3
        /// Mean centre (rig frame, metres) of the results that measured
        /// it; nil if none did.
        let centre: SIMD3<Float>?
        let centreCount: Int
        /// Largest angle between a result in the average and the mean.
        let spreadDeg: Float

        var first: Date { used.first?.date ?? Date() }
        var last: Date { used.last?.date ?? Date() }

        /// setRigCorrection's arguments for an export with the Camera
        /// Settings values `ext`.
        func correction(
            for ext: RigidTransform
        ) -> (correction: simd_float3x3, shift: SIMD3<Float>) {
            COLMAPExporter.correctionToMount(
                rotation: rotation, centre: centre, from: ext)
        }

        /// How far the Camera Settings values `ext` are from the average:
        /// rotation in degrees and, if the average has a centre, centre
        /// in cm.
        func difference(
            from ext: RigidTransform
        ) -> (deg: Float, cm: Float?) {
            let m = COLMAPExporter.mount(ext)
            let deg = RigCalibrationHistory.angleDeg(m.rotation, rotation)
            var cm: Float?
            if let centre { cm = simd_length(centre - m.centre) * 100 }
            return (deg, cm)
        }

        /// Camera Settings values with the average's rotation and, if
        /// `withCentre` and the average has one, its centre; otherwise
        /// the 360 camera stays where `ext` puts it. Roll and yaw are
        /// taken within 180 deg of `ext`'s; values are rounded to
        /// 0.01 deg and 0.1 mm.
        func mountPosition(
            keeping ext: RigidTransform, withCentre: Bool
        ) -> RigidTransform {
            let current = COLMAPExporter.mount(ext)
            var c = current.centre
            if withCentre, let centre { c = centre }
            let v = COLMAPExporter.mountPosition(
                rotation: rotation, centre: c)
            typealias H = RigCalibrationHistory
            return RigidTransform(
                roll: H.rounded(H.near(v.roll, ext.roll), 0.01),
                pitch: H.rounded(v.pitch, 0.01),
                yaw: H.rounded(H.near(v.yaw, ext.yaw), 0.01),
                x: H.rounded(v.x, 0.0001),
                y: H.rounded(v.y, 0.0001),
                z: H.rounded(v.z, 0.0001))
        }
    }

    static func estimate(
        cameraKey: String, excludingSession: String? = nil
    ) -> Estimate? {
        estimate(load().filter {
            $0.cameraKey == cameraKey && $0.session != excludingSession
        })
    }

    /// The average of one camera's results (see the type's comment).
    static func estimate(_ entries: [Entry]) -> Estimate? {
        let sorted = entries
            .filter { $0.quaternion != nil }
            .sorted { $0.date < $1.date }
        var group: [Entry] = []
        var held: [Entry] = []
        for e in sorted {
            guard let q = e.quaternion else { continue }
            guard let mean = meanRotation(Array(group.suffix(maxAveraged)))
            else {
                group = [e]
                continue
            }
            if angleDeg(q, mean) <= resetDeg {
                group.append(e)
                held.removeAll()
            } else if let h = meanRotation(held),
                      angleDeg(q, h) <= resetDeg
            {
                // Two results agree away from the average: the camera
                // moved on its mount. Start again from them.
                group = held + [e]
                held.removeAll()
            } else {
                held = [e]
            }
        }
        let used = Array(group.suffix(maxAveraged))
        guard let mean = meanRotation(used) else { return nil }

        var centreSum = SIMD3<Float>(0, 0, 0)
        var weightSum: Float = 0
        var centreCount = 0
        for e in used where e.centreMeasured {
            guard let c = e.centreVector else { continue }
            centreSum += e.weight * c
            weightSum += e.weight
            centreCount += 1
        }
        let centre: SIMD3<Float>? = weightSum > 0
            ? centreSum / weightSum : nil
        let spread = used.compactMap { $0.quaternion }
            .map { angleDeg($0, mean) }.max() ?? 0
        return Estimate(
            used: used, stored: sorted.count, heldAside: held.count,
            rotation: simd_float3x3(mean), centre: centre,
            centreCount: centreCount, spreadDeg: spread)
    }

    /// Tile-weighted mean of the results' rotations, signs aligned to
    /// the first. Nil without results.
    static func meanRotation(_ entries: [Entry]) -> simd_quatf? {
        var sum = SIMD4<Float>(0, 0, 0, 0)
        var ref: SIMD4<Float>?
        for e in entries {
            guard let q = e.quaternion else { continue }
            let v = q.vector
            let r = ref ?? v
            ref = r
            let sign: Float = simd_dot(v, r) < 0 ? -1 : 1
            sum += (sign * e.weight) * v
        }
        let n = simd_length(sum)
        guard n.isFinite, n > 0 else { return nil }
        return simd_quatf(vector: sum / n)
    }

    static func angleDeg(_ a: simd_quatf, _ b: simd_quatf) -> Float {
        let d: simd_quatf = a.inverse * b
        let s: Float = simd_length(d.imag)
        let rad: Float = 2 * atan2(s, abs(d.real))
        return rad * 180 / Float.pi
    }

    static func angleDeg(
        _ a: simd_float3x3, _ b: simd_float3x3
    ) -> Float {
        angleDeg(simd_quatf(a), simd_quatf(b))
    }

    /// `deg` plus a multiple of 360, within 180 of `ref`.
    static func near(_ deg: Double, _ ref: Double) -> Double {
        deg + 360 * ((ref - deg) / 360).rounded()
    }

    static func rounded(_ v: Double, _ step: Double) -> Double {
        let r = (v / step).rounded() * step
        return r == 0 ? 0 : r
    }

    // MARK: - Export

    /// What the export applies to the 360 camera's mount
    /// (COLMAPExporter.setRigCorrection).
    struct ExportPlan {
        let correction: simd_float3x3
        let shift: SIMD3<Float>
        /// For the export screen and export_trace.log; nil if there is
        /// nothing to add to the calibration result.
        let note: String?

        static let unchanged = ExportPlan(
            correction: matrix_identity_float3x3,
            shift: SIMD3<Float>(0, 0, 0), note: nil)
    }

    /// The session's own result when it was applied (and stored in the
    /// history). Otherwise, with calibration on, the average of the
    /// camera's earlier results; with calibration off, the Mount
    /// Position as it is.
    static func plan(
        for result: RigCalibrator.Result,
        calibrationOn: Bool,
        sessionDirectory: URL,
        scans: [ScanExportData],
        camera: CameraConfig?
    ) -> ExportPlan {
        let own = ExportPlan(
            correction: result.rigCorrectionForExport,
            shift: result.rigShiftForExport, note: nil)
        guard let camera else {
            return result.status == .applied ? own : .unchanged
        }
        let photo = scans.lazy.compactMap {
            $0.insta360ImageURLs.values.first
        }.first
        let key = cameraKey(photo: photo, camera: camera)

        if result.status == .applied {
            let before = estimate(
                cameraKey: key,
                excludingSession: sessionDirectory.lastPathComponent)
            let entry = record(
                result, session: sessionDirectory,
                cameraKey: key, camera: camera)
            var note = "Saved to the calibration history of \(key)."
            if let before, let entry, let q = entry.quaternion {
                let deg = angleDeg(q, simd_quatf(before.rotation))
                note += String(
                    format: " %.2f° from the average of", deg)
                note += " " + resultCount(before.used.count)
                if entry.centreMeasured, let c = before.centre,
                   let ec = entry.centreVector
                {
                    note += String(
                        format: ", centre %.1f cm from it",
                        simd_length(ec - c) * 100)
                }
                note += "."
            }
            log(note)
            return ExportPlan(
                correction: own.correction, shift: own.shift, note: note)
        }

        guard calibrationOn else { return .unchanged }
        guard let est = estimate(cameraKey: key) else {
            let note = "No earlier results for \(key), so the export"
                + " uses the Mount Position as it is."
            log(note)
            return ExportPlan(
                correction: matrix_identity_float3x3,
                shift: SIMD3<Float>(0, 0, 0), note: note)
        }
        let fix = est.correction(for: camera.extrinsic)
        let deg = angleDeg(fix.correction, matrix_identity_float3x3)
        let cm = simd_length(fix.shift) * 100
        if deg > maxCorrectionDeg || cm > maxShiftCm {
            let note = String(
                format: "Average of earlier results not used: %.1f° /"
                    + " %.1f cm from the Mount Position.", deg, cm)
            log(note)
            return ExportPlan(
                correction: matrix_identity_float3x3,
                shift: SIMD3<Float>(0, 0, 0), note: note)
        }
        var note = "Used the average of " + resultCount(est.used.count)
        note += " (" + dayRange(est.first, est.last) + "): "
        note += String(
            format: "%.2f° / %.1f cm from the Mount Position", deg, cm)
        if est.centre == nil {
            note += "; centre as in Camera Settings (no result measured it)"
        }
        note += "."
        log(note)
        return ExportPlan(
            correction: fix.correction, shift: fix.shift, note: note)
    }

    static func resultCount(_ n: Int) -> String {
        n == 1 ? "1 earlier result" : "\(n) earlier results"
    }

    /// "Dec 1" or "Dec 1 – Dec 3".
    static func dayRange(_ a: Date, _ b: Date) -> String {
        let fmt = DateFormatter()
        fmt.setLocalizedDateFormatFromTemplate("MMMd")
        let s = fmt.string(from: a)
        let e = fmt.string(from: b)
        return s == e ? s : s + " – " + e
    }

    private static func log(_ msg: String) {
        print("[RigHistory] \(msg)")
        ExportTrace.note("rig calibration history: \(msg)")
    }
}
