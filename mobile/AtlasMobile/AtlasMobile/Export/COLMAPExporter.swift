import Accelerate
import Foundation
import ImageIO
import os
import simd
import ARKit
import UIKit

/// Where the export's points3D come from (export screen, "Point cloud").
enum ExportPointSource: String, CaseIterable {
    /// The scans' LiDAR depth, 1.5 cm cubes (unprojectDepth).
    case lidar
    /// Image features triangulated with the images' poses (SfMPointCloud).
    case sfm
}

/// How to export Insta360 images in the COLMAP model.
enum CameraExportMode: String, CaseIterable {
    /// Dual fisheye → perspective tiles of InstaTileLayout (SIMPLE_PINHOLE),
    /// each from one lens. Works with all pipelines.
    case pinholeTiles
    /// Dual fisheye → 2 equidistant fisheye lens images (OPENCV_FISHEYE). Native FOV, needs 3DGUT.
    case nativeFisheye
}

/// Exports a captured session to COLMAP binary format on-device.
/// Mirrors assemble_colmap.py — produces cameras.bin, images.bin, points3D.bin.
/// ERP tile slicing and depth image generation are deferred to the offline pipeline.
final class COLMAPExporter {

    // COLMAP camera model IDs
    private enum CameraModel: Int32 {
        case simplePinhole = 0  // f, cx, cy — Insta360 face tiles
        case pinhole = 1        // fx, fy, cx, cy — iPhone
        case opencvFisheye = 5  // fx, fy, cx, cy, k1, k2, k3, k4
    }

    // The ideal equidistant fisheye the nativeFisheye images are rendered
    // as (DualFisheyeStitcher.reprojectToFisheye) and declared with.
    private static let fisheyeSize = 2048
    private static let fisheyeHalfFovRad: Float = 100 * .pi / 180
    private static let fisheyeRadiusFrac: Float = 0.47

    // 180° rotation around Y — front lens → back lens orientation
    private static let R_y_pi = simd_float3x3(rows: [
        SIMD3<Float>(-1,  0,  0),
        SIMD3<Float>( 0,  1,  0),
        SIMD3<Float>( 0,  0, -1),
    ])

    // ARKit Y-up → COLMAP Y-down: flip Y and Z
    // Matches R_ARKIT2COLMAP = diag(1,-1,-1) in assemble_colmap.py
    static let arkitToColmap = simd_float3x3(rows: [
        SIMD3(1,  0,  0),
        SIMD3(0, -1,  0),
        SIMD3(0,  0, -1),
    ])

    // Landscape COLMAP camera frame → portrait COLMAP camera frame.
    // Applied because the saved iPhone JPEG is rotated 90° CW from
    // the landscape sensor buffer.
    static let portraitRotation = simd_float3x3(rows: [
        SIMD3( 0, -1, 0),
        SIMD3( 1,  0, 0),
        SIMD3( 0,  0, 1),
    ])

    // COLMAP camera frame (X=right,Y=down,Z=forward) from
    // ARKit camera frame (X=right,Y=up,Z=backward).
    private static let cameraFromARKit = simd_float3x3(rows: [
        SIMD3<Float>(1,  0,  0),
        SIMD3<Float>(0, -1,  0),
        SIMD3<Float>(0,  0, -1),
    ])

    /// Rig rotation correction from on-device RigCalibrator.
    /// Set before export via `setRigCorrection(_:shift:)`.
    private static var rigCorrection = matrix_identity_float3x3
    /// Move of the 360 camera's centre from RigCalibrator, in the rig
    /// frame (portrait iPhone camera: x right, y down, z forward), metres.
    private static var rigShift = SIMD3<Float>(0, 0, 0)

    static func setRigCorrection(
        _ correction: simd_float3x3,
        shift: SIMD3<Float> = .zero
    ) {
        rigCorrection = correction
        rigShift = shift
    }

    static func resetRigCorrection() {
        rigCorrection = matrix_identity_float3x3
        rigShift = .zero
    }

    /// Sides of the 360 tiles offered on the export screen, the first the
    /// default. A 90 deg tile of 2048 px has 17.9 px/deg at its centre,
    /// 3072 px has 26.8, about the 27.7 px/deg of the X5's full-size
    /// 72 MP photo on its lens axis.
    static let tileSizes = [2048, 3072]
    /// UserDefaults key of the chosen side (SessionExportView).
    static let tileSizeKey = "x5TileSize"
    /// The side chosen on the export screen.
    static var configuredTileSize: Int {
        let v = UserDefaults.standard.integer(forKey: tileSizeKey)
        return tileSizes.contains(v) ? v : tileSizes[0]
    }
    /// UserDefaults keys of the export screen's point cloud source
    /// (ExportPointSource raw value) and of its LiDAR depth maps switch.
    static let pointSourceKey = "exportPointSource"
    static let depthMapsKey = "exportLidarDepthMaps"
    static var configuredPointSource: ExportPointSource {
        let raw = UserDefaults.standard.string(forKey: pointSourceKey) ?? ""
        return ExportPointSource(rawValue: raw) ?? .lidar
    }
    /// On unless switched off on the export screen.
    static var configuredDepthMaps: Bool {
        UserDefaults.standard.object(forKey: depthMapsKey) as? Bool ?? true
    }
    static let tileFovDeg: Float = InstaTileLayout.fovDeg
    /// Memory a full-size 360 photo decode must leave, beyond the decode
    /// itself (fullSizeDecodeFits).
    static let fullDecodeReserveMB = 600
    static let blurThreshold: Float = 300.0
    /// X5 shots scoring below min(x5BlurThreshold, x5BlurMedianFraction
    /// x session median) are dropped. 1000 dropped 9 of 13 sharp shots
    /// of an open field (scores 560-820).
    static let x5BlurThreshold: Float = 350.0
    static let x5BlurMedianFraction: Float = 0.5
    /// X5 shots whose recorded mean angular rate (over the 1.5 s after
    /// the shutter command) exceeds this are dropped: their pose,
    /// interpolated at command + x5ShutterDelay, is unreliable. Shots
    /// in a 9-minute walk were mostly 0.6-2 deg/s; bad ones 3.2-7.7.
    static let x5MaxMeanDps: Double = 3.0
    static let x5ShutterDelay: Double = 1.0
    /// iPhone images whose expected motion blur (predictedBlurPx) is over
    /// max(this, the session median) are left out. Session
    /// 2026-11-17_14-36-17 (1/60 s, walking): median 3.5 px, 29 of 99
    /// frames over 5 px.
    static let iphoneMaxBlurPx: Float = 5.0

    // LiDAR points3D: ARKit depth maps are 256 x 192; every lidarStep-th
    // pixel, merged in cubes of lidarVoxelSize (453k points from the 99
    // frames of 2026-11-17_14-36-17).
    static let lidarW = 256
    static let lidarH = 192
    static let lidarStep = 2
    static let lidarVoxelSize: Float = 0.015
    static let lidarMinDepth: Float = 0.1
    static let lidarMaxDepth: Float = 5.0

    /// Seed extrinsic → ERP-from-ARKit 4x4 for composing with T_wc.inverse.
    static func erpFromARKit(_ ext: RigidTransform) -> simd_float4x4 {
        let T = ExtrinsicOptimizer.seedToCameraMatrix(ext)
        let R = simd_float3x3(
            SIMD3(T.columns.0.x, T.columns.0.y, T.columns.0.z),
            SIMD3(T.columns.1.x, T.columns.1.y, T.columns.1.z),
            SIMD3(T.columns.2.x, T.columns.2.y, T.columns.2.z)
        )
        let Rc = R * rigCorrection * cameraFromARKit
        // The correction turns the 360 camera about its own centre and
        // then moves that centre by rigShift, as RigCalibrator measured
        // both against the seed. In the rig frame the centre is
        // c = -P R^T t + shift, and t = -R_pano_rig c with
        // R_pano_rig = R rigCorrection P^T = Rc A P^T. Keeping t made the
        // rotation also swing the centre about the iPhone, by the mount
        // distance times the correction angle.
        let t = SIMD3<Float>(T.columns.3.x, T.columns.3.y, T.columns.3.z)
        let turn: simd_float3x3 = R * rigCorrection * R.transpose
        let landscapeFromRig = portraitRotation.transpose
        let rigToCamera: simd_float3x3 = arkitToColmap * landscapeFromRig
        let panoFromRig: simd_float3x3 = Rc * rigToCamera
        let tc: SIMD3<Float> = turn * t - panoFromRig * rigShift
        var M = simd_float4x4(1)
        M.columns.0 = SIMD4(Rc.columns.0, 0)
        M.columns.1 = SIMD4(Rc.columns.1, 0)
        M.columns.2 = SIMD4(Rc.columns.2, 0)
        M.columns.3 = SIMD4(tc, 1)
        return M
    }

    /// The 360 camera's mount as erpFromARKit uses it: the rotation of
    /// the camera matrix (ExtrinsicOptimizer.seedToCameraMatrix) with
    /// the rig correction folded in, and the 360 camera's centre in the
    /// rig frame (portrait iPhone camera: x right, y down, z forward),
    /// metres. A mount doesn't depend on the Mount Position it was
    /// measured against, so RigCalibrationHistory keeps these.
    static func mount(
        _ ext: RigidTransform,
        correction: simd_float3x3 = matrix_identity_float3x3,
        shift: SIMD3<Float> = .zero
    ) -> (rotation: simd_float3x3, centre: SIMD3<Float>) {
        let T = ExtrinsicOptimizer.seedToCameraMatrix(ext)
        let R = simd_float3x3(
            SIMD3(T.columns.0.x, T.columns.0.y, T.columns.0.z),
            SIMD3(T.columns.1.x, T.columns.1.y, T.columns.1.z),
            SIMD3(T.columns.2.x, T.columns.2.y, T.columns.2.z)
        )
        let t = SIMD3<Float>(T.columns.3.x, T.columns.3.y, T.columns.3.z)
        // As in erpFromARKit: c = -P R^T t + shift.
        let rt: SIMD3<Float> = R.transpose * t
        let centre: SIMD3<Float> = shift - portraitRotation * rt
        let rotation: simd_float3x3 = R * correction
        return (rotation, centre)
    }

    /// The Camera Settings values of a mount: erpFromARKit with these
    /// values and no correction gives that mount (inverse of mount(_:)).
    static func mountPosition(
        rotation: simd_float3x3, centre: SIMD3<Float>
    ) -> RigidTransform {
        // t = -R_pano_rig c with R_pano_rig = R P^T.
        let pc: SIMD3<Float> = portraitRotation.transpose * centre
        let t: SIMD3<Float> = -(rotation * pc)
        return ExtrinsicOptimizer.cameraMatrixToSeed(
            rotation: rotation, translation: t)
    }

    /// setRigCorrection's arguments that make the export use this mount
    /// rotation and, if given, this centre, with the Camera Settings
    /// values `ext`. Without a centre the 360 camera stays where `ext`
    /// puts it.
    static func correctionToMount(
        rotation: simd_float3x3,
        centre: SIMD3<Float>?,
        from ext: RigidTransform
    ) -> (correction: simd_float3x3, shift: SIMD3<Float>) {
        let seed = mount(ext)
        let correction: simd_float3x3 =
            seed.rotation.transpose * rotation
        var shift = SIMD3<Float>(0, 0, 0)
        if let centre { shift = centre - seed.centre }
        return (correction, shift)
    }

    /// Centre of the rear lens in the panorama frame the tiles' cam_from_pano
    /// is stated in, metres: the factory value (InstaLensCalibration), turned
    /// by the model's roll. Zero without a factory calibration, so rear
    /// images keep the front lens's centre as before.
    static func rearLensCentreInPano(
        _ calib: InstaLensCalibration?, model: String
    ) -> SIMD3<Float> {
        guard let b = calib?.rearCentreInFront else { return .zero }
        // The stitcher samples the lenses at Roll p for a panorama ray p,
        // so pano = Roll^T lens.
        let r = DualFisheyeStitcher.rollCorrection(forModel: model)
            * .pi / 180
        let c = cos(r), s = sin(r)
        return SIMD3(c * b.x + s * b.y, -s * b.x + c * b.y, b.z)
    }

    private let sessionDirectory: URL
    private let sparseDir: URL
    private let imagesDir: URL
    private let depthsDir: URL
    /// Side of this export's 360 tiles (configuredTileSize when made).
    private let tileSize: Int
    /// Where points3D come from, and whether the iPhone images' LiDAR
    /// depth maps are exported (configuredPointSource and
    /// configuredDepthMaps when made).
    private let pointSource: ExportPointSource
    private let depthMaps: Bool

    init(sessionDirectory: URL) {
        self.sessionDirectory = sessionDirectory
        self.tileSize = Self.configuredTileSize
        self.pointSource = Self.configuredPointSource
        self.depthMaps = Self.configuredDepthMaps
        self.sparseDir = sessionDirectory
            .appendingPathComponent("colmap/sparse/0")
        self.imagesDir = sessionDirectory
            .appendingPathComponent("colmap/images")
        self.depthsDir = sessionDirectory
            .appendingPathComponent("colmap/depths")
    }

    // MARK: - Public

    /// The export holds one Insta360 camera: image names such as
    /// face_00/scan_001.jpg, the tile camera ids and the rig carry no
    /// camera id. Keeps the camera entry with the most 360 images in the
    /// session and leaves out other cameras' images. With two entries in
    /// Camera Settings the export wrote every 360 image name twice (a
    /// crash in writeFramesBin), and rig calibration used the first
    /// entry's mount position whichever camera took the photos.
    static func singleInsta360Camera(
        scans: [ScanExportData],
        config: MultiCameraConfig
    ) -> (scans: [ScanExportData],
          config: MultiCameraConfig,
          note: String) {
        var counts: [String: Int] = [:]
        for scan in scans {
            for id in scan.insta360ImageURLs.keys {
                counts[id, default: 0] += 1
            }
        }
        // Most images first; ties go to the earlier entry.
        let order = config.cameras.map(\.id)
        let keepId = counts.keys.min { a, b in
            let na = counts[a] ?? 0
            let nb = counts[b] ?? 0
            if na != nb { return na > nb }
            let ia = order.firstIndex(of: a) ?? Int.max
            let ib = order.firstIndex(of: b) ?? Int.max
            return ia != ib ? ia < ib : a < b
        }
        guard var entry = config.cameras.first(where: {
            $0.id == keepId
        }) ?? config.cameras.first(where: \.enabled)
            ?? config.cameras.first
        else {
            return (scans, config, "no camera entries")
        }
        // The shots exist, so export and calibrate them even if the
        // entry was switched off after the session.
        entry.enabled = true

        var leftOut = 0
        let kept = scans.map { scan -> ScanExportData in
            let urls = scan.insta360ImageURLs.filter {
                $0.key == keepId
            }
            guard urls.count != scan.insta360ImageURLs.count
            else { return scan }
            leftOut += scan.insta360ImageURLs.count - urls.count
            var reduced = scan
            reduced.insta360ImageURLs = urls
            return reduced
        }
        var note = "360 camera: \(entry.id) (\(entry.model))"
        if let keepId {
            note += ", \(counts[keepId] ?? 0) images"
            if keepId != entry.id { note += " in raw/\(keepId)" }
        }
        if leftOut > 0 {
            note += "; left out \(leftOut) images of other cameras"
        }
        return (kept,
                MultiCameraConfig(cameras: [entry],
                                  iphone: config.iphone),
                note)
    }

    /// Writes cameras.bin, images.bin, points3D.bin, rigs.bin, and frames.bin.
    /// `onStage` receives a short description of each step, called on
    /// the exporting thread. `onProgress` gets the share of the export
    /// done (0...1, ExportProgressMeter), on the exporting threads.
    func export(
        scans: [ScanExportData],
        cameraConfig: MultiCameraConfig,
        cameraExportMode: CameraExportMode = .pinholeTiles,
        onStage: ((String) -> Void)? = nil,
        onProgress: ((Double) -> Void)? = nil
    ) throws {
        let meter = ExportProgressMeter(
            sfm: pointSource == .sfm, report: onProgress)
        let rcQ = simd_quatf(Self.rigCorrection)
        let rcDeg = 2 * acos(min(abs(rcQ.real), 1.0))
            * 180.0 / Float.pi
        let s = 2.0 * 180.0 / Float.pi
        print(String(
            format: "[Export] rigCorrection: %.2f°"
                + " rv=[%.3f, %.3f, %.3f]°"
                + " q=[%.6f, %.6f, %.6f, %.6f]",
            rcDeg,
            rcQ.imag.x * s, rcQ.imag.y * s,
            rcQ.imag.z * s,
            rcQ.real, rcQ.imag.x,
            rcQ.imag.y, rcQ.imag.z
        ))
        let shiftCm = Self.rigShift * 100
        let rigLine = String(
            format: "360 rig correction in the export: turn %.2f°,"
                + " centre move (%.1f, %.1f, %.1f) cm (iPhone camera"
                + " x right, y down, z forward)",
            rcDeg, shiftCm.x, shiftCm.y, shiftCm.z)
        print("[Export] \(rigLine)")
        ExportTrace.note(rigLine)
        try FileManager.default.createDirectory(
            at: sparseDir, withIntermediateDirectories: true)

        guard let first = scans.first else { return }

        let tileSize = self.tileSize
        let tileFovDeg = Self.tileFovDeg
        let f_tile = Float(tileSize) / (2.0 * tan(tileFovDeg * .pi / 360.0))
        let c_tile = Float(tileSize) / 2.0

        let iphoneCameraId: UInt32 = 1
        let faceCount = InstaTileLayout.count
        let fm = FileManager.default

        let trajectory = loadTrajectory()
        if let traj = trajectory {
            print(
                "[Export] trajectory loaded:"
                + " \(traj.count) poses"
            )
        } else {
            print("[Export] no trajectory — using"
                + " scan poses for X5")
        }

        // Landscape values from pose.json (sensor native frame).
        // imageResolution may differ from capturedImage buffer;
        // read the saved JPEG to get actual pixel dimensions.
        var imgW_l = first.imageWidth
        var imgH_l = first.imageHeight
        if let url = first.iphoneImageURL,
           let jpegSize = Self.imageDimensions(url) {
            // JPEG is portrait (rotated .right from landscape buffer)
            let actualW_l = jpegSize.height
            let actualH_l = jpegSize.width
            if actualW_l != first.imageWidth
                || actualH_l != first.imageHeight {
                print(
                    "[Export] imageRes=\(first.imageWidth)"
                    + "×\(first.imageHeight)"
                    + " actual=\(actualW_l)×\(actualH_l)"
                    + " — scaling intrinsics"
                )
                imgW_l = actualW_l
                imgH_l = actualH_l
            }
        }

        onStage?("checking sharpness (\(Self.memorySummary()))")

        // Score every image first, so the X5 limit can follow the
        // session's median.
        var iphoneScores: [Float?] = []
        var iphoneBlurPx: [Float?] = []
        var x5Scores: [[String: Float]] = []
        var x5Rates: [[String: Double]] = []
        for (scored, scan) in scans.enumerated() {
            meter.set(.sharpness, Double(scored) / Double(scans.count))
            autoreleasepool {
                iphoneScores.append(scan.iphoneImageURL.flatMap {
                    Self.blurScore(imageURL: $0)
                })
                iphoneBlurPx.append(Self.predictedBlurPx(
                    scan: scan, trajectory: trajectory,
                    imgW: imgW_l))
                var shots: [String: Float] = [:]
                for (camId, url) in scan.insta360ImageURLs {
                    shots[camId] = Self.blurScore(imageURL: url)
                }
                x5Scores.append(shots)
                x5Rates.append(
                    scan.insta360ImageURLs.isEmpty
                        ? [:]
                        : x5MeanRates(scanName: scan.scanName))
            }
        }
        // The score (Laplacian variance) measures fine texture, so it
        // is low for sharp X5 shots of sky and grass as well as for
        // blurred ones. Use a low fixed limit, lowered further for
        // sessions whose shots all score low.
        let allX5 = x5Scores.flatMap { $0.values }.sorted()
        let x5Median = allX5.isEmpty ? 0 : allX5[allX5.count / 2]
        let x5Limit = min(Self.x5BlurThreshold,
                          Self.x5BlurMedianFraction * x5Median)
        print(String(
            format: "[Export] X5 blur limit %.0f"
                + " (median %.0f over %ld shots)",
            x5Limit, x5Median, allX5.count))

        // Expected motion blur (predictedBlurPx). The limit is at least
        // the session median, so at most about half the images go.
        let blurs = iphoneBlurPx.compactMap { $0 }.sorted()
        let (blurLimit, blurMedian) = Self.iphoneBlurLimit(iphoneBlurPx)
        let blurLine = blurs.isEmpty
            ? "iPhone motion blur: no estimate (needs frame times,"
                + " the trajectory and EXIF exposure times)"
            : String(
                format: "iPhone motion blur: median %.1f px, 90th"
                    + " percentile %.1f px over %ld frames; limit %.1f px",
                blurMedian, blurs[blurs.count * 9 / 10], blurs.count,
                blurLimit)
        print("[Export] \(blurLine)")
        ExportTrace.note(blurLine)

        // A blurred iPhone image is left out with its depth map; the
        // scan's 360 shots and LiDAR points stay. The motion-blur
        // estimate decides when there is one. The sharpness score
        // (Laplacian variance) decides only for images without an
        // estimate: it measures fine texture, so it is low for sharp
        // photos of plain walls too. In 2026-12-01_22-17-58 it left out
        // 40 of 126 iPhone images, 24 of them with no more than 5 px of
        // predicted blur. A low-scoring X5 shot drops only that shot
        // and keeps the scan's iPhone frame.
        var filteredScans: [ScanExportData] = []
        var droppedX5: [String] = []
        var scoreOnly = 0  // images without a motion-blur estimate
        var lowScoreKept = 0  // low score, little predicted blur
        for (i, scan) in scans.enumerated() {
            var kept = scan
            if let url = scan.iphoneImageURL,
               fm.fileExists(atPath: url.path)
            {
                kept.iphoneDropReason = Self.iphoneBlurReason(
                    score: iphoneScores[i], blurPx: iphoneBlurPx[i],
                    limit: blurLimit)
                let lowScore = iphoneScores[i].map {
                    $0 < Self.blurThreshold
                } ?? false
                if iphoneBlurPx[i] == nil {
                    scoreOnly += 1
                } else if lowScore, kept.iphoneDropReason == nil {
                    lowScoreKept += 1
                }
            } else {
                kept.iphoneDropReason = "no image"
            }
            var keptX5 = scan.insta360ImageURLs
            for (camId, score) in x5Scores[i]
            where score < x5Limit {
                keptX5[camId] = nil
                let tag = String(format: "%.1f", score)
                droppedX5.append(
                    "\(scan.scanName) x5-\(camId)(\(tag))")
            }
            for (camId, rate) in x5Rates[i]
            where rate > Self.x5MaxMeanDps && keptX5[camId] != nil {
                keptX5[camId] = nil
                let tag = String(format: "%.1f deg/s", rate)
                droppedX5.append(
                    "\(scan.scanName) x5-\(camId)(\(tag))")
            }
            kept.insta360ImageURLs = keptX5
            filteredScans.append(kept)
        }
        if !droppedX5.isEmpty {
            print(
                "[Export] dropped \(droppedX5.count) X5 shots,"
                + " kept their iPhone frames: "
                + droppedX5.joined(separator: ", "))
        }
        if scoreOnly > 0 || lowScoreKept > 0 {
            let line = String(
                format: "iPhone sharpness check (score < %.0f) used for"
                    + " the %ld images without a motion-blur estimate;"
                    + " kept %ld images that score below it but have"
                    + " at most %.1f px of predicted blur (little"
                    + " texture, e.g. plain walls)",
                Self.blurThreshold, scoreOnly, lowScoreKept, blurLimit)
            print("[Export] \(line)")
            ExportTrace.note(line)
        }
        // The choices made in the photo review (PhotoReviewView): a photo
        // kept there goes in whatever its blur, one left out there
        // doesn't. As before, no photo at all becomes all of them.
        let review = PhotoReview.load(sessionDirectory: sessionDirectory)
        if !review.decisions.isEmpty {
            var keptFlagged = 0
            var leftOutKept = 0
            for j in filteredScans.indices
            where filteredScans[j].iphoneDropReason != "no image" {
                switch review.decisions[filteredScans[j].scanName] {
                case .keep?:
                    if filteredScans[j].iphoneDropReason != nil {
                        keptFlagged += 1
                    }
                    filteredScans[j].iphoneDropReason = nil
                case .drop?:
                    if filteredScans[j].iphoneDropReason == nil {
                        leftOutKept += 1
                    }
                    filteredScans[j].iphoneDropReason =
                        Self.reviewDropReason
                case nil:
                    break
                }
            }
            let line = "photo review: \(review.decisions.count) choices;"
                + " kept \(keptFlagged) photos the blur check leaves out,"
                + " left out \(leftOutKept) it keeps"
            print("[Export] \(line)")
            ExportTrace.note(line)
        }
        if !filteredScans.contains(where: \.exportsIphoneImage) {
            // Blurred images rather than none.
            print("[Export] all iPhone images below the blur"
                + " limits — keeping them")
            for j in filteredScans.indices
            where filteredScans[j].iphoneDropReason != "no image" {
                filteredScans[j].iphoneDropReason = nil
            }
        }
        let droppedIphone = filteredScans.compactMap { s in
            s.iphoneDropReason.map { "\(s.scanName) (\($0))" }
        }
        if !droppedIphone.isEmpty {
            let line = "left out \(droppedIphone.count) of"
                + " \(filteredScans.count) iPhone images (their 360"
                + " shots and LiDAR points stay): "
                + droppedIphone.joined(separator: ", ")
            print("[Export] \(line)")
            ExportTrace.note(line)
        }

        let hasInsta360 = filteredScans.contains { !$0.insta360ImageURLs.isEmpty }

        // Portrait size for cameras.bin — saved JPEG is rotated 90° CW.
        let imgW_p = imgH_l
        let imgH_p = imgW_l

        // One camera for all iPhone images (IphoneCommonCamera). ARKit's
        // focal length follows the autofocus, and giving every image the
        // first frame's put edge pixels up to 13 px off, so each image
        // and depth map is resampled from its frame's intrinsics.
        var frameK: [String: IphoneCommonCamera.Intrinsics] = [:]
        for scan in filteredScans where scan.exportsIphoneImage {
            frameK[scan.scanName] = IphoneCommonCamera.portrait(
                scan, landscapeW: imgW_l, landscapeH: imgH_l)
        }
        let common = IphoneCommonCamera.make(
            Array(frameK.values), width: imgW_p, height: imgH_p)
        let iphoneK: IphoneCommonCamera.Intrinsics
        var iphoneMaps: [String: IphoneCommonCamera.Map] = [:]
        if let common {
            iphoneK = common.k
            iphoneMaps = frameK.mapValues { common.map(for: $0) }
            let fs = frameK.values.map(\.fx)
            let scales = iphoneMaps.values.map(\.ax)
            let line = String(
                format: "iPhone camera: f %.1f px, c (%.1f, %.1f) for"
                    + " %ld images; frame focal lengths %.1f-%.1f px,"
                    + " resampled at scale %.4f-%.4f",
                iphoneK.fx, iphoneK.cx, iphoneK.cy, frameK.count,
                fs.min() ?? 0, fs.max() ?? 0,
                scales.min() ?? 1, scales.max() ?? 1)
            print("[Export] \(line)")
            ExportTrace.note(line)
        } else {
            // No usable intrinsics: the first frame's matrix as stored,
            // images copied unchanged (the old behaviour).
            let m = first.intrinsics
            let sx = Float(imgW_l) / Float(max(1, first.imageWidth))
            let sy = Float(imgH_l) / Float(max(1, first.imageHeight))
            let ok = m.count >= 2 && m[0].count >= 3 && m[1].count >= 3
            iphoneK = IphoneCommonCamera.Intrinsics(
                fx: ok ? m[1][1] * sy : Float(imgW_p),
                fy: ok ? m[0][0] * sx : Float(imgW_p),
                cx: ok ? Float(imgH_l - 1) - m[1][2] * sy
                    : Float(imgW_p - 1) / 2,
                cy: ok ? m[0][2] * sx : Float(imgH_p - 1) / 2)
            let line = "iPhone camera: no usable frame intrinsics,"
                + " images copied unchanged"
            print("[Export] \(line)")
            ExportTrace.note(line)
        }
        let fx_p = iphoneK.fx
        let fy_p = iphoneK.fy
        let cx_p = iphoneK.cx
        let cy_p = iphoneK.cy

        // Rear-lens images see the world from the rear lens's centre,
        // 3.2 cm behind the front lens on the X5 (factory calibration,
        // the same in every photo of a camera).
        let x5Model = cameraConfig.cameras.first?.model ?? ""
        let firstX5 = filteredScans.lazy.compactMap {
            $0.insta360ImageURLs.values.first
        }.first
        let rearCentre = Self.rearLensCentreInPano(
            firstX5.flatMap { InstaLensCalibration.load(url: $0) },
            model: x5Model)
        if let firstX5 {
            let mm = rearCentre * 1000
            let line = rearCentre == .zero
                ? "360 rear lens centre: unknown (no factory calibration"
                    + " in \(firstX5.lastPathComponent)), rear images at"
                    + " the front lens centre"
                : String(
                    format: "360 rear lens centre: (%.1f, %.1f, %.1f) mm"
                        + " from the front lens (panorama frame)",
                    mm.x, mm.y, mm.z)
            print("[Export] \(line)")
            ExportTrace.note(line)
        }

        let useFisheye = cameraExportMode == .nativeFisheye && hasInsta360

        // Camera IDs for Insta360 sensors
        let tileCameraIds: [Int: UInt32]
        let fisheyeCameraIds: [(front: UInt32, back: UInt32)]

        if useFisheye {
            tileCameraIds = [:]
            fisheyeCameraIds = cameraConfig.cameras.enumerated().map { (i, _) in
                (front: UInt32(2 + i * 2), back: UInt32(3 + i * 2))
            }
            let feSize = Self.fisheyeSize
            let feRadius = Float(feSize) * Self.fisheyeRadiusFrac
            let feFocal = feRadius / Self.fisheyeHalfFovRad
            let feCenter = Float(feSize) / 2.0

            try writeCamerasBin(
                iphoneCameraId: iphoneCameraId,
                imgW: imgW_p, imgH: imgH_p,
                fx: fx_p, fy: fy_p, cx: cx_p, cy: cy_p,
                tileCameraIds: [:],
                tileSize: tileSize,
                f_tile: f_tile, c_tile: c_tile,
                fisheyeCameraIds: fisheyeCameraIds,
                fisheyeSize: feSize,
                fisheyeFocal: feFocal, fisheyeCenter: feCenter
            )
        } else {
            tileCameraIds = hasInsta360
                ? Dictionary(uniqueKeysWithValues: (0..<faceCount).map { ($0, UInt32($0 + 2)) })
                : [:]
            fisheyeCameraIds = []

            try writeCamerasBin(
                iphoneCameraId: iphoneCameraId,
                imgW: imgW_p, imgH: imgH_p,
                fx: fx_p, fy: fy_p, cx: cx_p, cy: cy_p,
                tileCameraIds: tileCameraIds,
                tileSize: tileSize,
                f_tile: f_tile, c_tile: c_tile,
                fisheyeCameraIds: [],
                fisheyeSize: 0, fisheyeFocal: 0, fisheyeCenter: 0
            )
        }

        meter.set(.sharpness, 1)
        onStage?("writing sparse model (\(Self.memorySummary()))")
        do {
            let useSfM = pointSource == .sfm
            // With SfM the LiDAR points are only made if SfM finds too
            // few points (below).
            let (imageEntries, lidarPoints) =
                buildImageEntriesAndPoints(
                    scans: filteredScans,
                    cameraConfig: cameraConfig,
                    iphoneCameraId: iphoneCameraId,
                    tileCameraIds: tileCameraIds,
                    fisheyeCameraIds: fisheyeCameraIds,
                    trajectory: trajectory,
                    imgW: imgW_l, imgH: imgH_l,
                    rearCentre: rearCentre,
                    lidar: !useSfM,
                    progress: { f in
                        meter.set(.points, useSfM ? 0.02 * f : f)
                    }
                )

            try writeImagesBin(entries: imageEntries)
            var allPoints = lidarPoints
            if useSfM {
                onStage?("SfM points (\(Self.memorySummary()))")
                let sfm = sfmPoints(
                    scans: filteredScans, frameK: frameK,
                    fallbackK: iphoneK,
                    progress: { f in
                        meter.set(.points, 0.02 + 0.98 * f)
                    })
                if sfm.count >= Self.minSfMPoints {
                    allPoints = sfm
                } else {
                    let line = "SfM found \(sfm.count) points, fewer than"
                        + " \(Self.minSfMPoints): LiDAR points instead"
                    print("[Export] \(line)")
                    ExportTrace.note(line)
                    allPoints = buildImageEntriesAndPoints(
                        scans: filteredScans,
                        cameraConfig: cameraConfig,
                        iphoneCameraId: iphoneCameraId,
                        tileCameraIds: tileCameraIds,
                        fisheyeCameraIds: fisheyeCameraIds,
                        trajectory: trajectory,
                        imgW: imgW_l, imgH: imgH_l,
                        rearCentre: rearCentre,
                        lidar: true, progress: nil
                    ).points
                }
            }
            try writePoints3DBin(points: allPoints)
            meter.set(.points, 1)

            if hasInsta360 {
                try writeRigsBin(
                    cameraConfig: cameraConfig,
                    tileCameraIds: tileCameraIds,
                    fisheyeCameraIds: fisheyeCameraIds,
                    iphoneCameraId: iphoneCameraId,
                    rearCentre: rearCentre
                )
                try writeFramesBin(
                    scans: filteredScans,
                    imageEntries: imageEntries,
                    cameraConfig: cameraConfig,
                    iphoneCameraId: iphoneCameraId,
                    tileCameraIds: tileCameraIds,
                    fisheyeCameraIds: fisheyeCameraIds,
                    trajectory: trajectory
                )
            }
        }
        try copyImagesAndDepths(
            scans: filteredScans,
            cameraConfig: cameraConfig,
            useFisheye: useFisheye,
            iphoneW: imgW_p,
            iphoneH: imgH_p,
            iphoneMaps: iphoneMaps,
            meter: meter,
            onStage: onStage
        )
        meter.set(.images, 1)
    }

    /// SfM finding fewer points than this falls back to LiDAR.
    static let minSfMPoints = 500

    /// points3D from the exported iPhone images' features (SfMPointCloud),
    /// with each image's own camera: the raw JPEG with its frame's
    /// intrinsics (`frameK`, else `fallbackK`) and the pose images.bin
    /// gives it. Notes the result in the trace.
    private func sfmPoints(
        scans: [ScanExportData],
        frameK: [String: IphoneCommonCamera.Intrinsics],
        fallbackK: IphoneCommonCamera.Intrinsics,
        progress: ((Double) -> Void)?
    ) -> [ColoredPoint] {
        var views: [SfMPointCloud.View] = []
        for scan in scans where scan.exportsIphoneImage {
            guard let url = scan.iphoneImageURL,
                  FileManager.default.fileExists(atPath: url.path)
            else { continue }
            // As buildImageEntriesAndPoints poses the iPhone image.
            let (rLand, tMat) = Self.arkitToColmapW2C(scan.arkitPose)
            let tLand = SIMD3(tMat.columns.3.x, tMat.columns.3.y,
                              tMat.columns.3.z)
            let r = Self.portraitRotation * rLand
            let t = Self.portraitRotation * tLand
            let k = frameK[scan.scanName] ?? fallbackK
            views.append(SfMPointCloud.View(
                url: url,
                fx: Double(k.fx), fy: Double(k.fy),
                cx: Double(k.cx), cy: Double(k.cy),
                R: SfMPointCloud.double(r),
                t: SIMD3<Double>(Double(t.x), Double(t.y), Double(t.z))))
        }
        let result = SfMPointCloud.build(views: views, progress: progress)
        let line = "points3D: " + result.summary
        print("[Export] \(line)")
        ExportTrace.note(line)
        return result.points.map {
            ColoredPoint(position: $0.position, r: $0.r, g: $0.g, b: $0.b)
        }
    }

    // MARK: - cameras.bin

    private func writeCamerasBin(
        iphoneCameraId: UInt32,
        imgW: Int, imgH: Int,
        fx: Float, fy: Float, cx: Float, cy: Float,
        tileCameraIds: [Int: UInt32],
        tileSize: Int,
        f_tile: Float, c_tile: Float,
        fisheyeCameraIds: [(front: UInt32, back: UInt32)],
        fisheyeSize: Int,
        fisheyeFocal: Float, fisheyeCenter: Float
    ) throws {
        var data = Data()
        let total = UInt64(
            1 + tileCameraIds.count + fisheyeCameraIds.count * 2
        )
        data.appendLE(total)

        // iPhone — PINHOLE: fx, fy, cx, cy
        data.appendLE(iphoneCameraId)
        data.appendLE(CameraModel.pinhole.rawValue)
        data.appendLE(UInt64(imgW))
        data.appendLE(UInt64(imgH))
        for v in [fx, fy, cx, cy] { data.appendLE(Double(v)) }

        // Face tiles — SIMPLE_PINHOLE: f, cx, cy
        for (_, camId) in tileCameraIds.sorted(by: { $0.key < $1.key }) {
            data.appendLE(camId)
            data.appendLE(CameraModel.simplePinhole.rawValue)
            data.appendLE(UInt64(tileSize))
            data.appendLE(UInt64(tileSize))
            for v in [f_tile, c_tile, c_tile] { data.appendLE(Double(v)) }
        }

        // Fisheye lenses — OPENCV_FISHEYE: fx, fy, cx, cy, k1, k2, k3, k4
        for ids in fisheyeCameraIds {
            for camId in [ids.front, ids.back] {
                data.appendLE(camId)
                data.appendLE(CameraModel.opencvFisheye.rawValue)
                data.appendLE(UInt64(fisheyeSize))
                data.appendLE(UInt64(fisheyeSize))
                let params: [Float] = [
                    fisheyeFocal, fisheyeFocal,
                    fisheyeCenter, fisheyeCenter,
                    0, 0, 0, 0,
                ]
                for v in params { data.appendLE(Double(v)) }
            }
        }

        try data.write(to: sparseDir.appendingPathComponent("cameras.bin"))
    }

    // MARK: - images.bin + points

    private func buildImageEntriesAndPoints(
        scans: [ScanExportData],
        cameraConfig: MultiCameraConfig,
        iphoneCameraId: UInt32,
        tileCameraIds: [Int: UInt32],
        fisheyeCameraIds: [(front: UInt32, back: UInt32)],
        trajectory: [(timestamp: Double, pose: simd_float4x4)]?,
        imgW: Int, imgH: Int,
        rearCentre: SIMD3<Float>,
        lidar: Bool = true,
        progress: ((Double) -> Void)? = nil
    ) -> (entries: [ImageEntry], points: [ColoredPoint]) {
        var entries: [ImageEntry] = []
        var imageId: UInt32 = 1
        var grid = LidarVoxelGrid(size: Self.lidarVoxelSize)
        var tested = 0
        var framesWithPoints = 0
        var scansDone = 0

        let faceRotations = Self.computeFaceRotations()

        for scan in scans {
            scansDone += 1
            progress?(Double(scansDone) / Double(max(1, scans.count)))
            let T_wc = scan.arkitPose  // ARKit camera-to-world (4x4)
            let (R_w2c_landscape, t_w2c_mat) = Self.arkitToColmapW2C(T_wc)
            let t_w2c_landscape = SIMD3(
                t_w2c_mat.columns.3.x,
                t_w2c_mat.columns.3.y,
                t_w2c_mat.columns.3.z
            )

            // iPhone image entry — portrait rotation (saved JPEG is 90° CW)
            let R_w2c_portrait = Self.portraitRotation * R_w2c_landscape
            let t_w2c_portrait = Self.portraitRotation * t_w2c_landscape

            if scan.exportsIphoneImage {
                entries.append(ImageEntry(
                    imageId: imageId,
                    quatWXYZ: Self.rotationToQuatWXYZ(R_w2c_portrait),
                    tvec: t_w2c_portrait,
                    cameraId: iphoneCameraId,
                    name: "face_iphone/\(scan.scanName).jpg",
                    observations: []
                ))
                imageId += 1
            }

            // Insta360 entries — only for scans that have ERP images
            if !scan.insta360ImageURLs.isEmpty {
                let x5Pose: simd_float4x4
                if let cmdTs = scan.insta360CommandTimestamp,
                   let traj = trajectory,
                   let interpolated = Self.interpolateTrajectory(
                       traj, at: cmdTs + Self.x5ShutterDelay
                   )
                {
                    x5Pose = interpolated
                } else {
                    x5Pose = T_wc
                }

                for (camIdx, camCfg) in cameraConfig.cameras.enumerated() {
                    let T_insta_arkit = Self.erpFromARKit(camCfg.extrinsic)
                    let T_iphone_world = x5Pose.inverse
                    let T_insta_world = T_insta_arkit * T_iphone_world

                    let R_insta_w2c = simd_float3x3(
                        SIMD3(T_insta_world.columns.0.x, T_insta_world.columns.0.y, T_insta_world.columns.0.z),
                        SIMD3(T_insta_world.columns.1.x, T_insta_world.columns.1.y, T_insta_world.columns.1.z),
                        SIMD3(T_insta_world.columns.2.x, T_insta_world.columns.2.y, T_insta_world.columns.2.z)
                    )
                    let t_insta = SIMD3(T_insta_world.columns.3.x,
                                        T_insta_world.columns.3.y,
                                        T_insta_world.columns.3.z)
                    let C_insta = -R_insta_w2c.transpose * t_insta
                    let C_insta_col = Self.arkitToColmap * C_insta
                    let R_insta_col = R_insta_w2c * Self.arkitToColmap
                    // Rear-lens images are seen from the rear lens.
                    let C_rear_col = C_insta_col
                        + R_insta_col.transpose * rearCentre

                    if !fisheyeCameraIds.isEmpty {
                        // Fisheye mode — 2 images per camera (front + back lens)
                        let ids = fisheyeCameraIds[camIdx]

                        let R_front = R_insta_col
                        let t_front = -(R_front * C_insta_col)
                        entries.append(ImageEntry(
                            imageId: imageId,
                            quatWXYZ: Self.rotationToQuatWXYZ(R_front),
                            tvec: t_front,
                            cameraId: ids.front,
                            name: "fisheye_front/\(scan.scanName).jpg",
                            observations: []
                        ))
                        imageId += 1

                        let R_back = Self.R_y_pi * R_insta_col
                        let t_back = -(R_back * C_rear_col)
                        entries.append(ImageEntry(
                            imageId: imageId,
                            quatWXYZ: Self.rotationToQuatWXYZ(R_back),
                            tvec: t_back,
                            cameraId: ids.back,
                            name: "fisheye_back/\(scan.scanName).jpg",
                            observations: []
                        ))
                        imageId += 1
                    } else {
                        // Tile mode — 8 perspective tiles per camera
                        for (faceIdx, camFromPano) in faceRotations.enumerated() {
                            guard let camId = tileCameraIds[faceIdx] else { continue }
                            let R_tile = camFromPano * R_insta_col
                            let C_tile = InstaTileLayout.views[faceIdx]
                                .rearLens ? C_rear_col : C_insta_col
                            let t_tile = -(R_tile * C_tile)
                            entries.append(ImageEntry(
                                imageId: imageId,
                                quatWXYZ: Self.rotationToQuatWXYZ(R_tile),
                                tvec: t_tile,
                                cameraId: camId,
                                name: "face_\(String(format: "%02d", faceIdx))/\(scan.scanName).jpg",
                                observations: []
                            ))
                            imageId += 1
                        }
                    }
                }
            }

            if lidar {
                autoreleasepool {
                    let before = grid.samples
                    tested += unprojectDepth(
                        scan: scan, imgW: imgW, imgH: imgH, into: &grid)
                    if grid.samples > before { framesWithPoints += 1 }
                }
            }
        }

        guard lidar else { return (entries, []) }
        let points = grid.points()
        let line = String(
            format: "points3D: %ld LiDAR points (%.1f cm cubes) from"
                + " %ld of %ld depth pixels in %ld frames (every %ld,"
                + " high confidence, %.1f-%.0f m, no depth edges)",
            points.count, Self.lidarVoxelSize * 100, grid.samples,
            tested, framesWithPoints, Self.lidarStep,
            Self.lidarMinDepth, Self.lidarMaxDepth)
        print("[Export] \(line)")
        ExportTrace.note(line)
        return (entries, points)
    }

    // MARK: - LiDAR unprojection

    /// Adds a scan's LiDAR points to `grid` and returns the number of
    /// depth pixels tested. Every lidarStep-th pixel is used if its
    /// confidence is high, its depth is within lidarMinDepth-MaxDepth and
    /// its 3x3 neighbourhood spans at most 5 % of its depth (larger spans
    /// are flying pixels between a near and a far surface). Each point is
    /// unprojected through its pixel's centre with the frame's own
    /// intrinsics and coloured from the frame's image.
    ///
    /// The old points used the first frame's intrinsics for all frames,
    /// pixel corners, every confidence (27 % of the points were low or
    /// medium) and a colour lookup with the axes swapped (mean error
    /// 56/255 in 2026-11-17_14-36-17; 13/255 now).
    private func unprojectDepth(
        scan: ScanExportData, imgW: Int, imgH: Int,
        into grid: inout LidarVoxelGrid
    ) -> Int {
        let w = Self.lidarW, h = Self.lidarH
        guard let depthURL = scan.depthBinURL,
              let depths = Self.readFloats(depthURL, count: w * h),
              let confURL = scan.confidenceBinURL,
              let conf = Self.readBytes(confURL, count: w * h),
              let k = IphoneCommonCamera.portrait(
                  scan, landscapeW: imgW, landscapeH: imgH)
        else { return 0 }
        // Landscape intrinsics in JPEG pixels (portrait() turned them).
        let fx = k.fy, fy = k.fx
        let cx = k.cy, cy = Float(imgH - 1) - k.cx
        let sx = Float(imgW) / Float(w), sy = Float(imgH) / Float(h)
        let T_wc = scan.arkitPose

        let pixels = Self.loadImageRGBA(
            url: scan.iphoneImageURL, maxWidth: 640)
        var tested = 0
        for row in Swift.stride(from: 0, to: h, by: Self.lidarStep) {
            for col in Swift.stride(from: 0, to: w, by: Self.lidarStep) {
                tested += 1
                let i = row * w + col
                let z = depths[i]
                guard conf[i] == 2, z > Self.lidarMinDepth,
                      z < Self.lidarMaxDepth
                else { continue }
                var lo = z, hi = z
                for r in max(0, row - 1)...min(h - 1, row + 1) {
                    for c in max(0, col - 1)...min(w - 1, col + 1) {
                        let d = depths[r * w + c]
                        lo = min(lo, d)
                        hi = max(hi, d)
                    }
                }
                guard hi - lo <= 0.05 * z else { continue }
                // Landscape JPEG pixel of the depth pixel's centre.
                let u = (Float(col) + 0.5) * sx - 0.5
                let v = (Float(row) + 0.5) * sy - 0.5
                let p_cam = SIMD4<Float>(
                    (u - cx) / fx * z, -(v - cy) / fy * z, -z, 1)
                let p_arkit = T_wc * p_cam
                let p_col = Self.arkitToColmap * SIMD3(
                    p_arkit.x, p_arkit.y, p_arkit.z)
                let rgb = Self.sampleColor(
                    pixels: pixels, u: u, v: v,
                    landscapeW: imgW, landscapeH: imgH)
                grid.add(p_col, rgb.0, rgb.1, rgb.2)
            }
        }
        return tested
    }

    /// The whole file as Float32 values, or nil unless it holds `count`.
    private static func readFloats(_ url: URL, count: Int) -> [Float]? {
        guard let data = try? Data(contentsOf: url),
              data.count >= count * 4
        else { return nil }
        var out = [Float](repeating: 0, count: count)
        _ = out.withUnsafeMutableBytes {
            data.copyBytes(to: $0, count: count * 4)
        }
        return out
    }

    /// The first `count` bytes of a file, or nil if it's shorter.
    private static func readBytes(_ url: URL, count: Int) -> [UInt8]? {
        guard let data = try? Data(contentsOf: url),
              data.count >= count
        else { return nil }
        return [UInt8](data.prefix(count))
    }

    /// An image as RGBX bytes, decoded with its long side at most
    /// maxWidth (0: full size). Also used by SessionPreview for the
    /// scans' colours.
    static func loadImageRGBA(
        url: URL?,
        maxWidth: Int = 0
    ) -> (data: [UInt8], w: Int, h: Int)? {
        autoreleasepool {
            guard let url,
                  let source =
                      CGImageSourceCreateWithURL(
                          url as CFURL, nil)
            else { return nil }

            let cg: CGImage
            if maxWidth > 0 {
                var opts: [CFString: Any] = [
                    kCGImageSourceThumbnailMaxPixelSize:
                        maxWidth,
                    kCGImageSourceCreateThumbnailFromImageAlways:
                        true,
                    kCGImageSourceShouldCacheImmediately:
                        true,
                    kCGImageSourceShouldCache:
                        false,
                ]
                if maxWidth < 1024 {
                    opts[kCGImageSourceSubsampleFactor]
                        = 4
                } else if let props =
                    CGImageSourceCopyPropertiesAtIndex(
                        source, 0, nil
                    ) as? [CFString: Any],
                    let srcW = props[
                        kCGImagePropertyPixelWidth
                    ] as? Int,
                    srcW > 8000
                {
                    opts[kCGImageSourceSubsampleFactor]
                        = 2
                }
                guard let thumb =
                    CGImageSourceCreateThumbnailAtIndex(
                        source, 0,
                        opts as CFDictionary)
                else { return nil }
                cg = thumb
            } else {
                guard let full =
                    CGImageSourceCreateImageAtIndex(
                        source, 0, [
                            kCGImageSourceShouldCacheImmediately:
                                true,
                            kCGImageSourceShouldCache:
                                false,
                        ] as CFDictionary)
                else { return nil }
                cg = full
            }

            let w = cg.width, h = cg.height
            guard w > 0, h > 0 else { return nil }
            var buf = [UInt8](
                repeating: 0, count: w * h * 4
            )
            guard let ctx = CGContext(
                data: &buf, width: w, height: h,
                bitsPerComponent: 8,
                bytesPerRow: w * 4,
                space: CGColorSpaceCreateDeviceRGB(),
                bitmapInfo: CGImageAlphaInfo
                    .noneSkipLast.rawValue
            ) else { return nil }
            ctx.draw(
                cg,
                in: CGRect(
                    x: 0, y: 0,
                    width: w, height: h
                )
            )
            return (buf, w, h)
        }
    }

    /// Colour at landscape JPEG pixel (u, v), from `pixels`, the saved
    /// portrait JPEG decoded at any size (nearest pixel). The JPEG is the
    /// landscape buffer turned 90° CW: portrait x = (H_L - 1) - v,
    /// y = u. Grey without an image.
    static func sampleColor(
        pixels: (data: [UInt8], w: Int, h: Int)?,
        u: Float, v: Float,
        landscapeW: Int, landscapeH: Int
    ) -> (UInt8, UInt8, UInt8) {
        guard let px = pixels, landscapeW > 0, landscapeH > 0 else {
            return (128, 128, 128)
        }
        let xp = Float(landscapeH - 1) - v
        let yp = u
        let xt = ((xp + 0.5) * Float(px.w) / Float(landscapeH) - 0.5)
            .rounded()
        let yt = ((yp + 0.5) * Float(px.h) / Float(landscapeW) - 0.5)
            .rounded()
        guard xt.isFinite, yt.isFinite else { return (128, 128, 128) }
        let x = min(max(Int(xt), 0), px.w - 1)
        let y = min(max(Int(yt), 0), px.h - 1)
        let idx = (y * px.w + x) * 4
        return (px.data[idx], px.data[idx + 1],
                px.data[idx + 2])
    }

    // MARK: - images.bin

    private func writeImagesBin(entries: [ImageEntry]) throws {
        var data = Data()
        data.appendLE(UInt64(entries.count))
        for e in entries {
            data.appendLE(e.imageId)
            for v in e.quatWXYZ { data.appendLE(Double(v)) }
            data.appendLE(Double(e.tvec.x))
            data.appendLE(Double(e.tvec.y))
            data.appendLE(Double(e.tvec.z))
            data.appendLE(e.cameraId)
            data.append(e.name.data(using: .utf8)!)
            data.append(0)       // null terminator
            data.appendLE(UInt64(0))  // no 2D points
        }
        try data.write(to: sparseDir.appendingPathComponent("images.bin"))
    }

    // MARK: - points3D.bin

    private func writePoints3DBin(
        points: [ColoredPoint]
    ) throws {
        let url = sparseDir.appendingPathComponent(
            "points3D.bin"
        )
        FileManager.default.createFile(
            atPath: url.path, contents: nil
        )
        let handle = try FileHandle(forWritingTo: url)
        defer { try? handle.close() }

        var header = Data()
        header.appendLE(UInt64(points.count))
        // write(contentsOf:) throws on I/O errors such as a full disk.
        // The older write(_:) raises an Objective-C exception instead,
        // which ends the app.
        try handle.write(contentsOf: header)

        let batchSize = 1024
        for batchStart in Swift.stride(
            from: 0, to: points.count, by: batchSize
        ) {
            var chunk = Data(
                capacity: batchSize * 51
            )
            let end = min(
                batchStart + batchSize,
                points.count
            )
            for i in batchStart..<end {
                let p = points[i]
                chunk.appendLE(UInt64(i + 1))
                chunk.appendLE(Double(p.position.x))
                chunk.appendLE(Double(p.position.y))
                chunk.appendLE(Double(p.position.z))
                chunk.append(
                    contentsOf: [p.r, p.g, p.b]
                )
                chunk.appendLE(Double(0))
                chunk.appendLE(UInt64(0))
            }
            try handle.write(contentsOf: chunk)
        }
    }

    // MARK: - rigs.bin

    /// Writes rigs.bin: one rig with iPhone as ref sensor + one non-ref per Insta360 camera.
    /// Sensor type 0 = camera (COLMAP convention).
    /// Mirrors panorama_sfm_colmap.py write_rig_bin().
    private func writeRigsBin(
        cameraConfig: MultiCameraConfig,
        tileCameraIds: [Int: UInt32],
        fisheyeCameraIds: [(front: UInt32, back: UInt32)],
        iphoneCameraId: UInt32,
        rearCentre: SIMD3<Float>
    ) throws {
        guard !cameraConfig.cameras.isEmpty else { return }

        let rigId: UInt32 = 1
        let sensorTypeCamera: Int32 = 0
        let faceRotations = Self.computeFaceRotations()
        let rRotT = Self.portraitRotation.transpose

        let nonRefCount: Int
        if !fisheyeCameraIds.isEmpty {
            nonRefCount = cameraConfig.cameras.count * 2
        } else {
            nonRefCount = cameraConfig.cameras.count * tileCameraIds.count
        }
        let numSensors = UInt32(1 + nonRefCount)

        var data = Data()
        data.appendLE(UInt64(1))          // num_rigs
        data.appendLE(rigId)
        data.appendLE(numSensors)
        data.appendLE(sensorTypeCamera)
        data.appendLE(iphoneCameraId)

        for (camIdx, camCfg) in cameraConfig.cameras.enumerated() {
            let T_erp = Self.erpFromARKit(camCfg.extrinsic)
            let R_insta = simd_float3x3(
                SIMD3(T_erp.columns.0.x, T_erp.columns.0.y, T_erp.columns.0.z),
                SIMD3(T_erp.columns.1.x, T_erp.columns.1.y, T_erp.columns.1.z),
                SIMD3(T_erp.columns.2.x, T_erp.columns.2.y, T_erp.columns.2.z)
            )
            let t_insta = SIMD3(T_erp.columns.3.x,
                                T_erp.columns.3.y,
                                T_erp.columns.3.z)

            if camIdx == 0 {
                let T_raw = ExtrinsicOptimizer
                    .seedToCameraMatrix(camCfg.extrinsic)
                let R_raw = simd_float3x3(
                    SIMD3(T_raw.columns.0.x, T_raw.columns.0.y, T_raw.columns.0.z),
                    SIMD3(T_raw.columns.1.x, T_raw.columns.1.y, T_raw.columns.1.z),
                    SIMD3(T_raw.columns.2.x, T_raw.columns.2.y, T_raw.columns.2.z)
                )
                let Rc_uncorr = R_raw * Self.cameraFromARKit
                let S_old = Rc_uncorr * Self.arkitToColmap * rRotT
                let S_new = R_insta * Self.arkitToColmap * rRotT
                let delta = S_old.transpose * S_new
                let dq = simd_quatf(delta)
                print(String(
                    format: "[Export] rigDelta:"
                        + " %.2f° axis=[%.3f, %.3f, %.3f]",
                    dq.angle * 180.0 / Float.pi,
                    dq.axis.x, dq.axis.y, dq.axis.z
                ))
            }

            if !fisheyeCameraIds.isEmpty {
                let ids = fisheyeCameraIds[camIdx]

                let Rc = R_insta * Self.arkitToColmap * rRotT
                let t_front = t_insta
                let qF = Self.rotationToQuatWXYZ(Rc)
                data.appendLE(sensorTypeCamera)
                data.appendLE(ids.front)
                data.appendLE(UInt8(1))
                for v in qF { data.appendLE(Double(v)) }
                data.appendLE(Double(t_front.x))
                data.appendLE(Double(t_front.y))
                data.appendLE(Double(t_front.z))

                // The back image is seen from the rear lens's centre.
                let R_back = Self.R_y_pi * Rc
                let t_back = Self.R_y_pi * (t_insta - rearCentre)
                let qB = Self.rotationToQuatWXYZ(R_back)
                data.appendLE(sensorTypeCamera)
                data.appendLE(ids.back)
                data.appendLE(UInt8(1))
                for v in qB { data.appendLE(Double(v)) }
                data.appendLE(Double(t_back.x))
                data.appendLE(Double(t_back.y))
                data.appendLE(Double(t_back.z))
            } else {
                for (faceIdx, camId) in tileCameraIds.sorted(by: { $0.key < $1.key }) {
                    let camFromPano = faceRotations[faceIdx]
                    let R_tile = camFromPano * R_insta * Self.arkitToColmap * rRotT
                    // Rear-lens tiles are seen from the rear lens's centre.
                    let lensCentre = InstaTileLayout.views[faceIdx].rearLens
                        ? rearCentre : SIMD3<Float>(0, 0, 0)
                    let t_tile = camFromPano * (t_insta - lensCentre)
                    let q = Self.rotationToQuatWXYZ(R_tile)
                    data.appendLE(sensorTypeCamera)
                    data.appendLE(camId)
                    data.appendLE(UInt8(1))
                    for v in q { data.appendLE(Double(v)) }
                    data.appendLE(Double(t_tile.x))
                    data.appendLE(Double(t_tile.y))
                    data.appendLE(Double(t_tile.z))
                }
            }
        }

        try data.write(to: sparseDir.appendingPathComponent("rigs.bin"))
    }

    // MARK: - frames.bin

    /// Writes frames.bin with separate frames for iPhone and X5.
    /// The iPhone frame uses the scan-time pose; the X5 frame uses
    /// the trajectory-interpolated pose at command + shutter delay,
    /// so tools reading rig files get the corrected X5 position.
    private func writeFramesBin(
        scans: [ScanExportData],
        imageEntries: [ImageEntry],
        cameraConfig: MultiCameraConfig,
        iphoneCameraId: UInt32,
        tileCameraIds: [Int: UInt32],
        fisheyeCameraIds: [(front: UInt32, back: UInt32)],
        trajectory: [(timestamp: Double, pose: simd_float4x4)]?
    ) throws {
        let rigId: UInt32 = 1
        let sensorTypeCamera: Int32 = 0

        let entryByName = Dictionary(
            uniqueKeysWithValues: imageEntries.map {
                ($0.name, $0)
            }
        )

        var data = Data()
        let countOffset = data.count
        data.appendLE(UInt64(0))
        var frameCount: UInt64 = 0

        for scan in scans {
            // iPhone frame at scan time
            let iphoneName =
                "face_iphone/\(scan.scanName).jpg"
            if let e = entryByName[iphoneName] {
                let (R_l, t_mat) = Self.arkitToColmapW2C(
                    scan.arkitPose
                )
                let t_l = SIMD3(
                    t_mat.columns.3.x,
                    t_mat.columns.3.y,
                    t_mat.columns.3.z
                )
                let R = Self.portraitRotation * R_l
                let t = Self.portraitRotation * t_l
                let q = Self.rotationToQuatWXYZ(R)

                frameCount += 1
                data.appendLE(UInt32(frameCount))
                data.appendLE(rigId)
                for v in q { data.appendLE(Double(v)) }
                data.appendLE(Double(t.x))
                data.appendLE(Double(t.y))
                data.appendLE(Double(t.z))
                data.appendLE(UInt32(1))
                data.appendLE(sensorTypeCamera)
                data.appendLE(iphoneCameraId)
                data.appendLE(UInt64(e.imageId))
            }

            // X5 frame at corrected pose
            guard !scan.insta360ImageURLs.isEmpty
            else { continue }

            let x5Pose: simd_float4x4
            if let cmdTs = scan.insta360CommandTimestamp,
               let traj = trajectory,
               let interp = Self.interpolateTrajectory(
                   traj, at: cmdTs + Self.x5ShutterDelay
               )
            {
                x5Pose = interp
            } else {
                x5Pose = scan.arkitPose
            }

            let (R_x5_l, t_x5_mat) =
                Self.arkitToColmapW2C(x5Pose)
            let t_x5_l = SIMD3(
                t_x5_mat.columns.3.x,
                t_x5_mat.columns.3.y,
                t_x5_mat.columns.3.z
            )
            let R_x5 = Self.portraitRotation * R_x5_l
            let t_x5 = Self.portraitRotation * t_x5_l
            let q_x5 = Self.rotationToQuatWXYZ(R_x5)

            var x5Obs: [(Int32, UInt32, UInt64)] = []
            if !fisheyeCameraIds.isEmpty {
                for ids in fisheyeCameraIds {
                    let fn = "fisheye_front/"
                        + "\(scan.scanName).jpg"
                    if let e = entryByName[fn] {
                        x5Obs.append((
                            sensorTypeCamera, ids.front,
                            UInt64(e.imageId)
                        ))
                    }
                    let bn = "fisheye_back/"
                        + "\(scan.scanName).jpg"
                    if let e = entryByName[bn] {
                        x5Obs.append((
                            sensorTypeCamera, ids.back,
                            UInt64(e.imageId)
                        ))
                    }
                }
            } else {
                for _ in cameraConfig.cameras {
                    for (faceIdx, camId) in tileCameraIds
                        .sorted(by: {
                            $0.key < $1.key
                        })
                    {
                        let tn = "face_"
                            + "\(String(format: "%02d", faceIdx))"
                            + "/\(scan.scanName).jpg"
                        if let e = entryByName[tn] {
                            x5Obs.append((
                                sensorTypeCamera, camId,
                                UInt64(e.imageId)
                            ))
                        }
                    }
                }
            }

            guard !x5Obs.isEmpty else { continue }

            frameCount += 1
            data.appendLE(UInt32(frameCount))
            data.appendLE(rigId)
            for v in q_x5 { data.appendLE(Double(v)) }
            data.appendLE(Double(t_x5.x))
            data.appendLE(Double(t_x5.y))
            data.appendLE(Double(t_x5.z))
            data.appendLE(UInt32(x5Obs.count))
            for (sType, camId, imgId) in x5Obs {
                data.appendLE(sType)
                data.appendLE(camId)
                data.appendLE(imgId)
            }
        }

        var countBytes = Data()
        countBytes.appendLE(frameCount)
        data.replaceSubrange(
            countOffset..<countOffset + 8, with: countBytes
        )

        try data.write(
            to: sparseDir.appendingPathComponent(
                "frames.bin"
            )
        )
    }

    // MARK: - Copy images & depths

    private func copyImagesAndDepths(
        scans: [ScanExportData],
        cameraConfig: MultiCameraConfig,
        useFisheye: Bool,
        iphoneW: Int,
        iphoneH: Int,
        iphoneMaps: [String: IphoneCommonCamera.Map],
        meter: ExportProgressMeter,
        onStage: ((String) -> Void)? = nil
    ) throws {
        let fm = FileManager.default
        let iphoneFaceDir = imagesDir.appendingPathComponent("face_iphone")
        let masksDir = sessionDirectory.appendingPathComponent("colmap/masks")
        try fm.createDirectory(at: iphoneFaceDir, withIntermediateDirectories: true)
        // No depths folder without depth maps: tools take an empty one
        // for missing files.
        if depthMaps {
            try fm.createDirectory(
                at: depthsDir, withIntermediateDirectories: true)
        }
        try fm.createDirectory(at: masksDir, withIntermediateDirectories: true)

        let slicer = ERPTileSlicer(
            tileSize: tileSize,
            tileFovDeg: Self.tileFovDeg
        )
        let colorProfile = ColorProfileCalibrator.load()
        if let cp = colorProfile {
            print("[Export] color profile: L×\(cp.lGain) a\(cp.aOffset) b\(cp.bOffset)")
        } else {
            print("[Export] no color profile — exporting uncorrected")
        }

        print("[Export] mem before masks: "
            + "\(Self.memoryMB())MB")
        onStage?("loading masks (\(Self.memorySummary()))")

        // Build precomputed mask tiles. Load each mask
        // one at a time to cap peak memory, and
        // downsample if wider than 4096.
        var precomputedMaskTiles: [String: [Int: Data]] = [:]
        for (camId, maskURL) in loadAllCameraMaskURLs() {
            autoreleasepool {
                let mPx: (px: [UInt8], w: Int, h: Int)?
                    = Self.loadMaskPixels(url: maskURL,
                                          maxWidth: 4096)
                guard let mp = mPx else { return }

                var tiles: [Int: Data] = [:]
                if useFisheye {
                    let feSize = Self.fisheyeSize
                    for isFront in [true, false] {
                        autoreleasepool {
                            // The saved mask is result.maskPx: the
                            // image circle combined with maskPx.
                            // erpPx only feeds result.imagePx,
                            // which is unused here.
                            guard var result =
                                Self.reprojectERPtoFisheye(
                                    erpPx: mp.px,
                                    erpW: mp.w,
                                    erpH: mp.h,
                                    maskPx: mp.px,
                                    fisheyeSize: feSize,
                                    isFrontLens: isFront
                                ),
                                let png =
                                    Self.pngDataFromPixels(
                                        &result.maskPx,
                                        width: feSize,
                                        height: feSize
                                    )
                            else { return }
                            tiles[isFront ? 0 : 1] = png
                        }
                    }
                } else {
                    for faceIdx in 0..<InstaTileLayout.count {
                        autoreleasepool {
                            if let tile = slicer.sliceTile(
                                at: faceIdx,
                                srcPx: mp.px,
                                srcW: mp.w,
                                srcH: mp.h
                            ),
                                let png = tile.pngData()
                            {
                                tiles[faceIdx] = png
                            }
                        }
                    }
                }
                precomputedMaskTiles[camId] = tiles
            }
        }
        slicer.clearCaches()
        meter.set(.masks, 1)

        print("[Export] mem after masks: "
            + "\(Self.memoryMB())MB")

        let hasInsta360 = scans.contains {
            !$0.insta360ImageURLs.isEmpty
        }
        let iphoneMaskDir = masksDir
            .appendingPathComponent("face_iphone")
        if hasInsta360 {
            try fm.createDirectory(
                at: iphoneMaskDir,
                withIntermediateDirectories: true)
        }

        if useFisheye {
            let frontDir = imagesDir.appendingPathComponent("fisheye_front")
            let backDir = imagesDir.appendingPathComponent("fisheye_back")
            let frontMaskDir = masksDir.appendingPathComponent("fisheye_front")
            let backMaskDir = masksDir.appendingPathComponent("fisheye_back")
            try fm.createDirectory(at: frontDir, withIntermediateDirectories: true)
            try fm.createDirectory(at: backDir, withIntermediateDirectories: true)
            try fm.createDirectory(at: frontMaskDir, withIntermediateDirectories: true)
            try fm.createDirectory(at: backMaskDir, withIntermediateDirectories: true)
        }

        // The factory lens calibration of each 360 photo, from its INSP
        // trailer. The trace records the first one, so an export shows
        // which lens model its 360 images were rendered with.
        var lensNoted = false
        func lensCalibration(_ url: URL) -> InstaLensCalibration? {
            let calib = InstaLensCalibration.load(url: url)
            if !lensNoted {
                lensNoted = true
                let line = "360 lens model: " + (calib?.summary
                    ?? "no factory calibration in"
                    + " \(url.lastPathComponent), nominal model")
                print("[Export] \(line)")
                ExportTrace.note(line)
            }
            return calib
        }

        // Every image keeps the exposure EXIF of the photo it comes from
        // (ExposureMetadata), for PPISP. The trace records the first
        // iPhone and 360 values, so an export shows whether they're there.
        var insta360ExposureNoted = false
        func noteExposure(_ what: String, _ exif: [String: Any],
                          _ scanName: String) {
            let line = "\(what) exposure EXIF: "
                + ExposureMetadata.summary(exif) + " (\(scanName))"
            print("[Export] \(line)")
            ExportTrace.note(line)
        }

        // How the dual-fisheye 360 photos were decoded for the tiles, for
        // the trace.
        var fullDecodes = 0
        var reducedDecodes = 0
        var fullDecodeSize = (0, 0)
        var reducedDecodeSize = (0, 0)

        // All-white masks (white = valid), encoded once per size.
        let iphoneWhiteMask = hasInsta360
            ? Self.whiteMaskPNG(width: iphoneW, height: iphoneH) : nil
        let tileWhiteMask = hasInsta360 && !useFisheye
            ? Self.whiteMaskPNG(width: tileSize, height: tileSize) : nil
        if hasInsta360 && !useFisheye {
            for faceIdx in 0..<InstaTileLayout.count {
                let face = String(format: "face_%02d", faceIdx)
                try? fm.createDirectory(
                    at: imagesDir.appendingPathComponent(face),
                    withIntermediateDirectories: true)
                try? fm.createDirectory(
                    at: masksDir.appendingPathComponent(face),
                    withIntermediateDirectories: true)
            }
        }

        // iPhone images, their masks and depth maps: several scans at a
        // time, as many as there are CPU cores and memory allows (build
        // 12t; before, one scan at a time on one core).
        for scan in scans where scan.exportsIphoneImage {
            guard let src = scan.iphoneImageURL,
                  fm.fileExists(atPath: src.path)
            else { continue }
            noteExposure(
                "iPhone", ExposureMetadata.subset(fileAt: src),
                scan.scanName)
            break
        }
        // The progress bar's share of each image: an iPhone image counts
        // 1, a 360 photo its decode (2) and its tiles (2 each at 2048 px,
        // by pixel count at other sizes) or its 2 fisheye images.
        let photoCount = scans.filter { !$0.insta360ImageURLs.isEmpty }.count
        let tileScale = Double(tileSize * tileSize) / Double(2048 * 2048)
        let photoUnits = useFisheye
            ? 6.0 : 2.0 + Double(InstaTileLayout.count) * 2.0 * tileScale
        let iphoneUnits = Double(scans.filter(\.exportsIphoneImage).count)
        meter.beginImages(
            totalUnits: iphoneUnits + Double(photoCount) * photoUnits)

        if !depthMaps {
            let line = "LiDAR depth maps left out (export setting)"
            print("[Export] \(line)")
            ExportTrace.note(line)
        }
        let iphoneStart = Date()
        let iphoneWorkers = Self.workerCount(
            bytesEach: Self.iphoneWorkBytes(width: iphoneW, height: iphoneH),
            limit: scans.count)
        onStage?("iPhone images: \(scans.count) scans, \(iphoneWorkers)"
            + " at a time (\(Self.memorySummary()))")
        let iphoneDone = ExportWorkCounter(total: scans.count, every: 50)
        ExportWork.run(count: scans.count, workers: iphoneWorkers) { i in
            let scan = scans[i]
            exportIphoneFrame(
                scan, map: iphoneMaps[scan.scanName],
                width: iphoneW, height: iphoneH,
                imageDir: iphoneFaceDir,
                maskDir: hasInsta360 ? iphoneMaskDir : nil,
                whiteMask: iphoneWhiteMask,
                depthMaps: depthMaps)
            if scan.exportsIphoneImage {
                meter.addImageWork(1)
            }
            if let done = iphoneDone.finish() {
                onStage?("iPhone images: \(done) of \(scans.count)"
                    + " (\(Self.memorySummary()))")
            }
        }
        let iphoneSeconds = Date().timeIntervalSince(iphoneStart)

        // 360 photos one at a time; each photo's tiles several at a time.
        let photoScans = scans.filter { !$0.insta360ImageURLs.isEmpty }
        let photoStart = Date()
        var mostTileWorkers = 0
        var photoIdx = 0
        for scan in photoScans { autoreleasepool {
            photoIdx += 1
            let mode = useFisheye ? "fisheye" : "tiles"
            print("[Export] 360 photo \(photoIdx)/\(photoScans.count)"
                + " \(scan.scanName) mem=\(Self.memoryMB())MB \(mode)")
            onStage?("360 photo \(photoIdx)/\(photoScans.count)"
                + " \(scan.scanName) (\(Self.memorySummary()))")

            // Do not post didReceiveMemoryWarningNotification here.
            // NotificationCenter runs observers on the posting thread,
            // so UIKit, SwiftUI and SDK observers would run on this
            // background export thread. Real memory warnings come
            // from the system on the main thread.
            if photoIdx % 10 == 0 {
                URLCache.shared.removeAllCachedResponses()
            }

            for (camId, erpURL) in scan.insta360ImageURLs {
                let camTiles = precomputedMaskTiles[camId]
                // Written into every tile and fisheye image of this photo.
                let exposureExif = ExposureMetadata.subset(fileAt: erpURL)
                if !insta360ExposureNoted {
                    insta360ExposureNoted = true
                    noteExposure("360", exposureExif, scan.scanName)
                }

                // Stitch to raw pixels — never creates a
                // UIImage for the ERP, saving ~134 MB peak.
                let buildERPPixels = {
                    [self]
                    () -> (px: [UInt8], w: Int, h: Int)? in
                    guard let source =
                        CGImageSourceCreateWithURL(
                            erpURL as CFURL, nil
                        ),
                        let props =
                            CGImageSourceCopyPropertiesAtIndex(
                                source, 0, nil
                            ) as? [CFString: Any],
                        let imgW = props[
                            kCGImagePropertyPixelWidth
                        ] as? Int,
                        let imgH = props[
                            kCGImagePropertyPixelHeight
                        ] as? Int
                    else { return nil }

                    let ratio = Float(imgW) / Float(imgH)
                    let isDual = ratio > 1.8
                        && ratio < 2.2

                    var pixels: (px: [UInt8],
                                 w: Int, h: Int)?
                    if isDual {
                        let erpW = useFisheye
                            ? min(5120, imgW)
                            : min(8192, imgW)
                        let model = cameraConfig.cameras
                            .first { $0.id == camId }?
                            .model ?? ""
                        let roll = DualFisheyeStitcher
                            .rollCorrection(forModel: model)
                        pixels = DualFisheyeStitcher
                            .stitchToPixels(
                                url: erpURL,
                                outputWidth: erpW,
                                rollDeg: roll,
                                allowSubsample: useFisheye
                            )
                    } else {
                        let img = autoreleasepool {
                            () -> UIImage? in
                            guard let data = try? Data(
                                contentsOf: erpURL
                            ) else { return nil }
                            return UIImage(data: data)
                        }
                        if let img {
                            pixels = Self.extractERPPixels(
                                img
                            )
                        }
                    }
                    guard var px = pixels
                    else { return nil }

                    if isDual {
                        print(
                            "[Export] ERP \(px.w)"
                            + "×\(px.h)"
                            + " from \(imgW)×\(imgH) src"
                        )
                    }

                    if let cp = colorProfile {
                        ColorProfileCalibrator.applyInPlace(
                            cp, pixels: &px.px
                        )
                    }
                    return px
                }

                if useFisheye {
                    let feSize = Self.fisheyeSize
                    let model = cameraConfig.cameras
                        .first { $0.id == camId }?
                        .model ?? ""
                    let roll = DualFisheyeStitcher
                        .rollCorrection(forModel: model)

                    // Check if source is dual-fisheye
                    let isDual: Bool = autoreleasepool {
                        guard let source =
                            CGImageSourceCreateWithURL(
                                erpURL as CFURL, nil),
                            let props =
                                CGImageSourceCopyPropertiesAtIndex(
                                    source, 0, nil
                                ) as? [CFString: Any],
                            let w = props[
                                kCGImagePropertyPixelWidth
                            ] as? Int,
                            let h = props[
                                kCGImagePropertyPixelHeight
                            ] as? Int
                        else { return false }
                        let ratio = Float(w) / Float(h)
                        return ratio > 1.8 && ratio < 2.2
                    }

                    if isDual {
                        // Direct dual-fisheye → fisheye
                        // skips ~52 MB ERP intermediate
                        let srcPx: (px: [UInt8],
                                     w: Int, h: Int)? =
                            autoreleasepool {
                                DualFisheyeStitcher
                                    .loadPixels(
                                        url: erpURL,
                                        maxWidth: 4096)
                            }
                        guard let src = srcPx
                        else { continue }
                        let calib = lensCalibration(erpURL)

                        for isFront in [true, false] {
                            autoreleasepool {
                                let subdir = isFront
                                    ? "fisheye_front"
                                    : "fisheye_back"
                                guard var fisheyePx =
                                    DualFisheyeStitcher
                                        .reprojectToFisheye(
                                            srcPx: src.px,
                                            srcW: src.w,
                                            srcH: src.h,
                                            fisheyeSize: feSize,
                                            fisheyeHalfFovRad:
                                                Self.fisheyeHalfFovRad,
                                            fisheyeRadiusFrac:
                                                Self.fisheyeRadiusFrac,
                                            isFrontLens: isFront,
                                            rollDeg: roll,
                                            calibration: calib)
                                else { return }

                                if let cp = colorProfile {
                                    ColorProfileCalibrator
                                        .applyInPlace(
                                            cp,
                                            pixels:
                                                &fisheyePx)
                                }

                                let imgDst = imagesDir
                                    .appendingPathComponent(
                                        subdir)
                                    .appendingPathComponent(
                                        "\(scan.scanName)"
                                        + ".jpg")
                                Self.writeJPEGFromPixels(
                                    &fisheyePx,
                                    width: feSize,
                                    height: feSize,
                                    quality: ExposureMetadata.jpegQuality,
                                    exif: exposureExif,
                                    to: imgDst)

                                let mskDst = masksDir
                                    .appendingPathComponent(
                                        subdir)
                                    .appendingPathComponent(
                                        "\(scan.scanName)"
                                        + ".png")
                                if let png = camTiles?[
                                    isFront ? 0 : 1]
                                {
                                    try? png.write(
                                        to: mskDst)
                                }
                            }
                        }
                    } else {
                        // Pre-stitched ERP fallback
                        guard let erp = buildERPPixels()
                        else { continue }
                        for isFront in [true, false] {
                            autoreleasepool {
                                let subdir = isFront
                                    ? "fisheye_front"
                                    : "fisheye_back"
                                guard var result =
                                    Self.reprojectERPtoFisheye(
                                        erpPx: erp.px,
                                        erpW: erp.w,
                                        erpH: erp.h,
                                        maskPx: nil,
                                        fisheyeSize: feSize,
                                        isFrontLens: isFront
                                    ) else { return }

                                let imgDst = imagesDir
                                    .appendingPathComponent(
                                        subdir)
                                    .appendingPathComponent(
                                        "\(scan.scanName)"
                                        + ".jpg")
                                Self.writeJPEGFromPixels(
                                    &result.imagePx,
                                    width: feSize,
                                    height: feSize,
                                    quality: ExposureMetadata.jpegQuality,
                                    exif: exposureExif,
                                    to: imgDst)

                                let mskDst = masksDir
                                    .appendingPathComponent(
                                        subdir)
                                    .appendingPathComponent(
                                        "\(scan.scanName)"
                                        + ".png")
                                if let png = camTiles?[
                                    isFront ? 0 : 1]
                                {
                                    try? png.write(
                                        to: mskDst)
                                } else if let png =
                                    Self.pngDataFromPixels(
                                        &result.maskPx,
                                        width: feSize,
                                        height: feSize)
                                {
                                    try? png.write(
                                        to: mskDst)
                                }
                            }
                        }
                    }
                } else {
                    // Detect dual-fisheye vs pre-stitched
                    let srcInfo: (isDual: Bool,
                                  w: Int, h: Int)? =
                        autoreleasepool {
                            guard let source =
                                CGImageSourceCreateWithURL(
                                    erpURL as CFURL, nil),
                                let props =
                                    CGImageSourceCopyPropertiesAtIndex(
                                        source, 0, nil
                                    ) as? [CFString: Any],
                                let w = props[
                                    kCGImagePropertyPixelWidth
                                ] as? Int,
                                let h = props[
                                    kCGImagePropertyPixelHeight
                                ] as? Int
                            else { return nil }
                            let ratio = Float(w) / Float(h)
                            let isDual = ratio > 1.8
                                && ratio < 2.2
                            return (isDual, w, h)
                        }
                    guard let info = srcInfo
                    else { continue }

                    if info.isDual {
                        // Direct tile from dual-fisheye —
                        // no 134 MB ERP intermediate.
                        // The whole photo when it fits in memory
                        // (283 MB for the X5's 11904 x 5952), else
                        // half size (71 MB), as before build 12o.
                        let fullSize = Self.fullSizeDecodeFits(
                            width: info.w, height: info.h)
                        let srcMax = fullSize
                            ? max(info.w, info.h)
                            : max(3072, tileSize * 4 + 1024)
                        let srcPx: (px: [UInt8],
                                    w: Int, h: Int)? =
                            autoreleasepool {
                                DualFisheyeStitcher
                                    .loadPixels(
                                        url: erpURL,
                                        maxWidth: srcMax,
                                        subsample: !fullSize)
                            }
                        guard let src = srcPx
                        else { continue }
                        if src.w >= info.w {
                            fullDecodes += 1
                            fullDecodeSize = (info.w, info.h)
                        } else {
                            reducedDecodes += 1
                            reducedDecodeSize = (src.w, src.h)
                        }

                        let model = cameraConfig.cameras
                            .first { $0.id == camId }?
                            .model ?? ""
                        let roll = DualFisheyeStitcher
                            .rollCorrection(
                                forModel: model)
                        let faceRots =
                            ERPTileSlicer
                                .computeFaceRotations()
                        let ts = slicer.tileSize
                        let fov = slicer.tileFovDeg
                        // Each tile from its layout lens, through the
                        // photo's factory calibration.
                        let calib = lensCalibration(erpURL)

                        // Several tiles at a time (build 12t), as many as
                        // there are CPU cores and memory allows; the
                        // photo's pixels are shared, read only.
                        let tileWorkers = Self.workerCount(
                            bytesEach: Self.tileWorkBytes(tileSize: ts),
                            limit: InstaTileLayout.count)
                        mostTileWorkers = max(mostTileWorkers, tileWorkers)
                        let name = scan.scanName
                        ExportWork.run(
                            count: InstaTileLayout.count,
                            workers: tileWorkers
                        ) { faceIdx in
                            let face = String(format: "face_%02d", faceIdx)
                            let dst = imagesDir
                                .appendingPathComponent(face)
                                .appendingPathComponent(name + ".jpg")
                            let mskDst = masksDir
                                .appendingPathComponent(face)
                                .appendingPathComponent(name + ".png")
                            Self.writeDualFisheyeTile(
                                face: faceIdx, source: src,
                                tileSize: ts, tileFovDeg: fov,
                                faceRotation: faceRots[faceIdx],
                                rollDeg: roll, calibration: calib,
                                colorProfile: colorProfile,
                                exif: exposureExif, to: dst,
                                mask: camTiles?[faceIdx] ?? tileWhiteMask,
                                maskURL: mskDst)
                        }
                    } else {
                        // Pre-stitched ERP — use remap
                        guard let erp = buildERPPixels()
                        else { continue }
                        for faceIdx in 0..<InstaTileLayout.count {
                            autoreleasepool {
                                let faceDir = imagesDir
                                    .appendingPathComponent(
                                        String(
                                            format:
                                                "face_%02d",
                                            faceIdx))
                                try? fm.createDirectory(
                                    at: faceDir,
                                    withIntermediateDirectories:
                                        true)
                                let dst = faceDir
                                    .appendingPathComponent(
                                        "\(scan.scanName)"
                                        + ".jpg")
                                if let tile =
                                    slicer.sliceTile(
                                        at: faceIdx,
                                        srcPx: erp.px,
                                        srcW: erp.w,
                                        srcH: erp.h),
                                    let cg = tile.cgImage
                                {
                                    Self.writeJPEG(
                                        cg,
                                        quality: ExposureMetadata.jpegQuality,
                                        exif: exposureExif, to: dst)
                                }

                                let maskFaceDir = masksDir
                                    .appendingPathComponent(
                                        String(
                                            format:
                                                "face_%02d",
                                            faceIdx))
                                try? fm.createDirectory(
                                    at: maskFaceDir,
                                    withIntermediateDirectories:
                                        true)
                                let mskDst = maskFaceDir
                                    .appendingPathComponent(
                                        "\(scan.scanName)"
                                        + ".png")
                                if let png =
                                    camTiles?[faceIdx]
                                {
                                    try? png.write(
                                        to: mskDst)
                                } else {
                                    Self.writeWhiteMask(
                                        to: mskDst,
                                        width:
                                            slicer.tileSize,
                                        height:
                                            slicer.tileSize)
                                }
                            }
                        }
                    }
                }
            }
            meter.addImageWork(photoUnits)
        } }
        let photoSeconds = Date().timeIntervalSince(photoStart)

        if fullDecodes + reducedDecodes > 0 {
            var line = "360 tiles: \(tileSize) px"
            if fullDecodes > 0 {
                line += ", \(fullDecodes) photos at full size"
                line += " (\(fullDecodeSize.0) x \(fullDecodeSize.1),"
                line += " anti-aliased)"
            }
            if reducedDecodes > 0 {
                line += ", \(reducedDecodes) at"
                line += " \(reducedDecodeSize.0) x \(reducedDecodeSize.1)"
                line += " (too little memory for full size)"
            }
            print("[Export] \(line)")
            ExportTrace.note(line)
        }
        var timing = String(
            format: "images: %ld iPhone scans in %.0f s, %ld at a time",
            scans.count, iphoneSeconds, iphoneWorkers)
        timing += String(
            format: "; %ld 360 photos in %.0f s",
            photoScans.count, photoSeconds)
        if mostTileWorkers > 0 {
            timing += ", up to \(mostTileWorkers) tiles at a time"
        }
        print("[Export] \(timing)")
        ExportTrace.note(timing)
    }

    /// One 360 tile of a dual-fisheye photo: the tile (colour profile
    /// applied) as a JPEG with the photo's exposure EXIF, and its mask.
    /// Reads `source` only, so several tiles can be made at once.
    private static func writeDualFisheyeTile(
        face faceIdx: Int,
        source src: (px: [UInt8], w: Int, h: Int),
        tileSize ts: Int,
        tileFovDeg fov: Float,
        faceRotation: simd_float3x3,
        rollDeg roll: Float,
        calibration calib: InstaLensCalibration?,
        colorProfile: ColorProfile?,
        exif: [String: Any],
        to dst: URL,
        mask: Data?,
        maskURL: URL
    ) {
        if var tilePx = DualFisheyeStitcher.sliceTileFromDualFisheye(
            srcPx: src.px, srcW: src.w, srcH: src.h,
            tileSize: ts,
            faceRotation: faceRotation,
            tileFovDeg: fov,
            rollDeg: roll,
            calibration: calib,
            rearLens: InstaTileLayout.views[faceIdx].rearLens,
            antialias: true)
        {
            if let cp = colorProfile {
                ColorProfileCalibrator.applyInPlace(cp, pixels: &tilePx)
            }
            writeJPEGFromPixels(
                &tilePx, width: ts, height: ts,
                quality: ExposureMetadata.jpegQuality,
                exif: exif, to: dst)
        }
        if let mask {
            try? mask.write(to: maskURL)
        }
    }

    /// One scan's iPhone image, resampled to the shared camera
    /// (IphoneCommonCamera) unless its frame already matches it, its
    /// all-white mask when the export has 360 images (`maskDir`), and, with
    /// `depthMaps`, its smoothed depth map, resampled like the image
    /// (landscape map). Several scans can be done at once.
    private func exportIphoneFrame(
        _ scan: ScanExportData,
        map frameMap: IphoneCommonCamera.Map?,
        width iphoneW: Int, height iphoneH: Int,
        imageDir: URL, maskDir: URL?, whiteMask: Data?,
        depthMaps: Bool
    ) {
        guard scan.exportsIphoneImage else { return }
        let fm = FileManager.default
        var iphoneMap = frameMap
        if iphoneMap?.isIdentity(width: iphoneW, height: iphoneH) == true {
            iphoneMap = nil
        }
        if let src = scan.iphoneImageURL, fm.fileExists(atPath: src.path) {
            let dst = imageDir.appendingPathComponent(
                "\(scan.scanName).jpg")
            let exif = ExposureMetadata.subset(fileAt: src)
            if let map = iphoneMap {
                let resampled = IphoneResampler.resampleJPEG(
                    from: src, to: dst, map: map,
                    width: iphoneW, height: iphoneH,
                    quality: ExposureMetadata.jpegQuality, exif: exif)
                if !resampled {
                    let line = "\(scan.scanName): iPhone image"
                        + " not resampled, copied unchanged"
                    print("[Export] \(line)")
                    ExportTrace.note(line)
                    try? fm.removeItem(at: dst)
                    try? fm.copyItem(at: src, to: dst)
                }
            } else {
                try? fm.copyItem(at: src, to: dst)
            }
            if let maskDir, let whiteMask {
                try? whiteMask.write(to: maskDir.appendingPathComponent(
                    "\(scan.scanName).png"))
            }
        }

        if depthMaps, let src = scan.smoothedDepthBinURL,
           fm.fileExists(atPath: src.path)
        {
            let dst = depthsDir.appendingPathComponent(
                "\(scan.scanName)_depth_smoothed.bin")
            if let map = iphoneMap {
                let resampled = IphoneResampler.resampleDepth(
                    from: src, to: dst, map: map,
                    landscapeW: iphoneH, landscapeH: iphoneW,
                    depthW: Self.lidarW, depthH: Self.lidarH)
                if !resampled {
                    print("[Export] \(scan.scanName): depth map"
                        + " not resampled, copied unchanged")
                    try? fm.removeItem(at: dst)
                    try? fm.copyItem(at: src, to: dst)
                }
            } else {
                try? fm.copyItem(at: src, to: dst)
            }
        }
    }

    /// How many images or tiles to make at once: one per CPU core, at
    /// most `limit`, and only as many as fit in the memory iOS still
    /// allows the app, less parallelReserveMB, at `bytesEach` each. At
    /// least one.
    static func workerCount(bytesEach: Int, limit: Int) -> Int {
        let cores = ProcessInfo.processInfo.activeProcessorCount
        let room = os_proc_available_memory()
            - parallelReserveMB * 1024 * 1024
        let byMemory = room / max(1, bytesEach)
        return max(1, min(cores, limit, byMemory))
    }

    /// Memory kept free when several images are made at once.
    static let parallelReserveMB = 600

    /// Memory one iPhone image takes while it is resampled: the decoded
    /// image, its RGBA copy, the Float pass between the two axes, the
    /// output and the JPEG encoder's copy (28 bytes a pixel), plus 8 MB.
    static func iphoneWorkBytes(width: Int, height: Int) -> Int {
        width * height * 28 + 8 * 1024 * 1024
    }

    /// Memory one tile takes while it is made: its RGBA pixels and the
    /// JPEG encoder's copy (8 bytes a pixel), plus 16 MB.
    static func tileWorkBytes(tileSize: Int) -> Int {
        tileSize * tileSize * 8 + 16 * 1024 * 1024
    }

    /// Whether a width x height 360 photo can be decoded at full size:
    /// ImageIO's decoded image and the RGBA copy (8 bytes a pixel, 567 MB
    /// for the X5's 11904 x 5952) plus fullDecodeReserveMB fit in the
    /// memory iOS still allows the app. The export of the 114 scans of
    /// 2026-12-03_09-44-33 peaked at 658 MB with 2,413 MB left.
    static func fullSizeDecodeFits(width w: Int, height h: Int) -> Bool {
        let decode = w * h * 8
        let reserve = fullDecodeReserveMB * 1024 * 1024
        return os_proc_available_memory() > decode + reserve
    }

    /// Memory footprint in MB (phys_footprint), the figure iOS compares
    /// with its per-app limit. resident_size also counts file-backed
    /// pages that do not count toward that limit.
    private static func memoryMB() -> Int {
        var info = task_vm_info_data_t()
        var count = mach_msg_type_number_t(
            MemoryLayout<task_vm_info_data_t>
                .size / MemoryLayout<integer_t>.size)
        let result = withUnsafeMutablePointer(
            to: &info
        ) {
            $0.withMemoryRebound(
                to: integer_t.self,
                capacity: Int(count)
            ) {
                task_info(
                    mach_task_self_,
                    task_flavor_t(TASK_VM_INFO),
                    $0, &count)
            }
        }
        guard result == KERN_SUCCESS else { return -1 }
        return Int(info.phys_footprint / (1024 * 1024))
    }

    /// Mean angular rate (deg/s) recorded for each X5 shot of a scan,
    /// read from its pose.json. Empty when none was recorded.
    private func x5MeanRates(scanName: String) -> [String: Double] {
        let url = sessionDirectory.appendingPathComponent(
            "raw/iphone/\(scanName)/pose.json")
        guard let data = try? Data(contentsOf: url),
              let pose = try? JSONDecoder().decode(
                ScanPose.self, from: data)
        else { return [:] }
        var rates: [String: Double] = [:]
        for c in pose.insta360Captures {
            if let m = c.meanAngularRateDps {
                rates[c.cameraId] = m
            }
        }
        return rates
    }

    /// Footprint and the headroom left before iOS ends the app.
    static func memorySummary() -> String {
        let leftMB = os_proc_available_memory() / (1024 * 1024)
        return "\(memoryMB()) MB used, \(leftMB) MB left"
    }

    /// All-white mask (COLMAP: white=valid), width×height pixels.
    private static func writeWhiteMask(
        to url: URL, width: Int, height: Int
    ) {
        if let data = whiteMaskPNG(width: width, height: height) {
            try? data.write(to: url)
        }
    }

    /// The PNG of an all-white width×height mask. The export makes one per
    /// image size and writes it for every image of that size.
    private static func whiteMaskPNG(width: Int, height: Int) -> Data? {
        autoreleasepool { () -> Data? in
            // One pixel per point, 8 bits per channel. The default
            // format uses the screen scale (3x) and can pick a 16-bit
            // wide-colour buffer, so each mask came out 3x the size of
            // its image and took 100 MB or more to render.
            let format = UIGraphicsImageRendererFormat()
            format.scale = 1
            format.preferredRange = .standard
            let renderer = UIGraphicsImageRenderer(
                size: CGSize(width: width, height: height),
                format: format
            )
            let img = renderer.image { _ in
                UIColor.white.setFill()
                UIRectFill(CGRect(x: 0, y: 0, width: width, height: height))
            }
            return img.pngData()
        }
    }

    /// `exif` is the source photo's exposure EXIF (ExposureMetadata). The
    /// context, its image and the encoding all happen inside
    /// withUnsafeMutableBytes, where the pixel pointer is valid
    /// (PixelImage).
    private static func writeJPEGFromPixels(
        _ px: inout [UInt8],
        width: Int, height: Int,
        quality: CGFloat, exif: [String: Any] = [:], to url: URL
    ) {
        px.withUnsafeMutableBytes { buf in
            guard let ctx = CGContext(
                data: buf.baseAddress, width: width, height: height,
                bitsPerComponent: 8,
                bytesPerRow: width * 4,
                space: CGColorSpaceCreateDeviceRGB(),
                bitmapInfo: CGImageAlphaInfo
                    .noneSkipLast.rawValue
            ), let cg = ctx.makeImage() else { return }
            writeJPEG(cg, quality: quality, exif: exif, to: url)
        }
    }

    private static func writeJPEG(
        _ cg: CGImage, quality: CGFloat, exif: [String: Any], to url: URL
    ) {
        let data = NSMutableData()
        guard let dest =
            CGImageDestinationCreateWithData(
                data,
                "public.jpeg" as CFString, 1, nil
            )
        else { return }
        CGImageDestinationAddImage(
            dest, cg,
            ExposureMetadata.jpegProperties(quality: quality, exif: exif)
        )
        guard CGImageDestinationFinalize(dest)
        else { return }
        try? (data as Data).write(to: url)
    }

    private static func pngDataFromPixels(
        _ px: inout [UInt8],
        width: Int, height: Int
    ) -> Data? {
        guard let ctx = CGContext(
            data: &px, width: width, height: height,
            bitsPerComponent: 8,
            bytesPerRow: width * 4,
            space: CGColorSpaceCreateDeviceRGB(),
            bitmapInfo: CGImageAlphaInfo
                .noneSkipLast.rawValue
        ), let cg = ctx.makeImage() else { return nil }
        let data = NSMutableData()
        guard let dest =
            CGImageDestinationCreateWithData(
                data,
                "public.png" as CFString, 1, nil
            )
        else { return nil }
        CGImageDestinationAddImage(dest, cg, nil)
        guard CGImageDestinationFinalize(dest)
        else { return nil }
        return data as Data
    }

    private static func imageDimensions(
        _ url: URL
    ) -> (width: Int, height: Int)? {
        guard let source = CGImageSourceCreateWithURL(
            url as CFURL, nil
        ) else { return nil }
        guard let props = CGImageSourceCopyPropertiesAtIndex(
            source, 0, nil
        ) as? [CFString: Any] else { return nil }
        guard let w = props[kCGImagePropertyPixelWidth] as? Int,
              let h = props[kCGImagePropertyPixelHeight] as? Int
        else { return nil }
        return (w, h)
    }

    /// Inverts a mask image (drawn: white=masked → COLMAP: white=valid).
    private static func invertMask(_ mask: UIImage) -> UIImage {
        guard let cg = mask.cgImage else { return mask }
        let w = cg.width, h = cg.height
        var pixels = [UInt8](repeating: 0, count: w * h * 4)
        guard let ctx = CGContext(
            data: &pixels, width: w, height: h,
            bitsPerComponent: 8, bytesPerRow: w * 4,
            space: CGColorSpaceCreateDeviceRGB(),
            bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue
        ) else { return mask }
        ctx.draw(cg, in: CGRect(x: 0, y: 0, width: w, height: h))
        for i in stride(from: 0, to: pixels.count, by: 4) {
            pixels[i]     = 255 - pixels[i]
            pixels[i + 1] = 255 - pixels[i + 1]
            pixels[i + 2] = 255 - pixels[i + 2]
        }
        guard let outCtx = CGContext(
            data: &pixels, width: w, height: h,
            bitsPerComponent: 8, bytesPerRow: w * 4,
            space: CGColorSpaceCreateDeviceRGB(),
            bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue
        ), let result = outCtx.makeImage() else { return mask }
        return UIImage(cgImage: result)
    }

    private func loadAllCameraMasks() -> [String: UIImage] {
        guard let dir = FileManager.default.urls(
            for: .documentDirectory, in: .userDomainMask
        ).first?.appendingPathComponent("atlas_sessions/masks")
        else { return [:] }
        var result: [String: UIImage] = [:]
        if let files = try? FileManager.default.contentsOfDirectory(
            at: dir, includingPropertiesForKeys: nil
        ) {
            for file in files where file.pathExtension == "png" {
                let camId = file.deletingPathExtension().lastPathComponent
                if let data = try? Data(contentsOf: file),
                   let img = UIImage(data: data) {
                    result[camId] = img
                }
            }
        }
        return result
    }

    private func loadAllCameraMaskURLs() -> [String: URL] {
        guard let dir = FileManager.default.urls(
            for: .documentDirectory, in: .userDomainMask
        ).first?.appendingPathComponent(
            "atlas_sessions/masks")
        else { return [:] }
        var result: [String: URL] = [:]
        if let files = try? FileManager.default
            .contentsOfDirectory(
                at: dir,
                includingPropertiesForKeys: nil)
        {
            for file in files
            where file.pathExtension == "png" {
                let camId = file
                    .deletingPathExtension()
                    .lastPathComponent
                result[camId] = file
            }
        }
        return result
    }

    private static func loadMaskPixels(
        url: URL, maxWidth: Int
    ) -> (px: [UInt8], w: Int, h: Int)? {
        guard let source =
            CGImageSourceCreateWithURL(
                url as CFURL, nil),
            let props =
                CGImageSourceCopyPropertiesAtIndex(
                    source, 0, nil
                ) as? [CFString: Any],
            let srcW = props[
                kCGImagePropertyPixelWidth
            ] as? Int
        else { return nil }

        var opts: [CFString: Any] = [
            kCGImageSourceThumbnailMaxPixelSize:
                maxWidth,
            kCGImageSourceCreateThumbnailFromImageAlways:
                true,
            kCGImageSourceShouldCacheImmediately:
                true,
            kCGImageSourceShouldCache:
                false,
        ]
        if srcW > 8000 {
            opts[kCGImageSourceSubsampleFactor] = 2
        }
        guard let cg =
            CGImageSourceCreateThumbnailAtIndex(
                source, 0,
                opts as CFDictionary)
        else { return nil }

        let w = cg.width, h = cg.height
        guard w > 0, h > 0 else { return nil }

        // Invert mask (white = masked → black) and
        // extract top-down RGBA pixels in one pass.
        // Draw with the identity CTM: it already puts the
        // image's top row first, the layout ERPTileSlicer
        // and reprojectERPtoFisheye read (as in
        // DualFisheyeStitcher.extractPixels). A flipped CTM
        // here loaded the mask upside down.
        var px = [UInt8](
            repeating: 0, count: w * h * 4)
        guard let ctx = CGContext(
            data: &px, width: w, height: h,
            bitsPerComponent: 8,
            bytesPerRow: w * 4,
            space: CGColorSpaceCreateDeviceRGB(),
            bitmapInfo: CGImageAlphaInfo
                .noneSkipLast.rawValue
        ) else { return nil }
        ctx.draw(
            cg,
            in: CGRect(
                x: 0, y: 0,
                width: w, height: h))

        for i in stride(from: 0, to: px.count,
                         by: 4) {
            px[i] = 255 - px[i]
            px[i + 1] = 255 - px[i + 1]
            px[i + 2] = 255 - px[i + 2]
        }

        return (px, w, h)
    }

    // MARK: - ERP → Fisheye reprojection

    /// Reprojects an equirectangular image to an equidistant fisheye image.
    /// Returns the fisheye image and its circular mask.
    private static func extractERPPixels(
        _ image: UIImage
    ) -> (px: [UInt8], w: Int, h: Int)? {
        guard let cg = image.cgImage else { return nil }
        let w = cg.width, h = cg.height
        guard w > 0, h > 0 else { return nil }
        var px = [UInt8](
            repeating: 0, count: w * h * 4
        )
        guard let ctx = CGContext(
            data: &px, width: w, height: h,
            bitsPerComponent: 8, bytesPerRow: w * 4,
            space: CGColorSpaceCreateDeviceRGB(),
            bitmapInfo: CGImageAlphaInfo
                .noneSkipLast.rawValue
        ) else { return nil }
        ctx.draw(
            cg,
            in: CGRect(x: 0, y: 0, width: w, height: h)
        )
        return (px, w, h)
    }

    private static func reprojectERPtoFisheye(
        erpPx: [UInt8], erpW: Int, erpH: Int,
        maskPx: [UInt8]?,
        fisheyeSize: Int,
        isFrontLens: Bool
    ) -> (imagePx: [UInt8], maskPx: [UInt8])? {
        guard erpW > 0, erpH > 0 else { return nil }

        let radius = Float(fisheyeSize) * fisheyeRadiusFrac
        let focal = radius / fisheyeHalfFovRad
        let cx = Float(fisheyeSize) / 2.0
        let cy = Float(fisheyeSize) / 2.0

        let S = fisheyeSize
        var outPx = [UInt8](repeating: 0, count: S * S * 4)
        var outMask = [UInt8](repeating: 0, count: S * S * 4)

        let erpWf = Float(erpW), erpHf = Float(erpH)
        let erpStride = erpW * 4
        let zSign: Float = isFrontLens ? 1.0 : -1.0
        let xSign: Float = isFrontLens ? 1.0 : -1.0

        for v in 0..<S {
            for u in 0..<S {
                let dx = Float(u) - cx
                let dy = Float(v) - cy
                let r = sqrtf(dx * dx + dy * dy)

                let idx = (v * S + u) * 4

                guard r < radius, r > 0.001 else {
                    if r <= 0.001 {
                        let eu: Float = isFrontLens
                            ? erpWf * 0.5 : 0
                        let ev: Float = erpHf * 0.5
                        let eix = min(Int(eu), erpW - 1)
                        let eiy = min(Int(ev), erpH - 1)
                        let eOff = eiy * erpStride + eix * 4
                        outPx[idx] = erpPx[eOff]
                        outPx[idx + 1] = erpPx[eOff + 1]
                        outPx[idx + 2] = erpPx[eOff + 2]
                        outPx[idx + 3] = 255
                        outMask[idx] = 255
                        outMask[idx + 1] = 255
                        outMask[idx + 2] = 255
                        outMask[idx + 3] = 255
                    }
                    continue
                }

                let theta = r / focal
                let sinT = sinf(theta)
                let cosT = cosf(theta)

                let bx = xSign * sinT * dx / r
                let by = sinT * dy / r
                let bz = zSign * cosT

                let lat = asinf(max(-1, min(1, -by)))
                let lon = atan2f(bx, bz)

                let eu = (lon / (2 * .pi) + 0.5) * erpWf
                let ev = (0.5 - lat / .pi) * erpHf

                let eix = min(max(Int(eu), 0), erpW - 2)
                let eiy = min(max(Int(ev), 0), erpH - 2)
                let fx = eu - Float(eix)
                let fy = ev - Float(eiy)
                let w00 = (1 - fx) * (1 - fy)
                let w10 = fx * (1 - fy)
                let w01 = (1 - fx) * fy
                let w11 = fx * fy
                let base = eiy * erpStride + eix * 4

                var rv: Float = 0, gv: Float = 0
                var bv: Float = 0
                for (off, wt) in [
                    (base, w00),
                    (base + 4, w10),
                    (base + erpStride, w01),
                    (base + erpStride + 4, w11),
                ] {
                    rv += Float(erpPx[off]) * wt
                    gv += Float(erpPx[off + 1]) * wt
                    bv += Float(erpPx[off + 2]) * wt
                }
                outPx[idx] = UInt8(clamping: Int(rv))
                outPx[idx + 1] = UInt8(clamping: Int(gv))
                outPx[idx + 2] = UInt8(clamping: Int(bv))
                outPx[idx + 3] = 255

                var maskVal: UInt8 = 255
                if let mp = maskPx {
                    let mOff = eiy * erpStride + eix * 4
                    maskVal = mp[mOff]
                }
                outMask[idx] = maskVal
                outMask[idx + 1] = maskVal
                outMask[idx + 2] = maskVal
                outMask[idx + 3] = 255
            }
        }

        return (outPx, outMask)
    }

    // MARK: - Blur detection

    /// Motion blur expected in a scan's iPhone image, in pixels of the
    /// saved JPEG: f (w + v / z) t, with the trajectory's angular rate w
    /// and speed v over the 0.1 s around the frame, the EXIF exposure
    /// time t and the median high-confidence LiDAR depth z (2 m if
    /// unknown). Nil without a frame time inside the trajectory or an
    /// exposure time. The sharpness score misses this blur in textured
    /// rooms: in 2026-11-17_14-36-17 it dropped 1 of 99 frames, while 29
    /// had over 5 px. Also used by the photo review (PhotoReviewData).
    static func predictedBlurPx(
        scan: ScanExportData,
        trajectory: [(timestamp: Double, pose: simd_float4x4)]?,
        imgW: Int
    ) -> Float? {
        let dt = 0.05
        guard let t = scan.frameTimestamp,
              let traj = trajectory,
              let start = traj.first?.timestamp,
              let end = traj.last?.timestamp,
              t - dt >= start, t + dt <= end,
              let url = scan.iphoneImageURL,
              let time = (ExposureMetadata.subset(fileAt: url)[
                  kCGImagePropertyExifExposureTime as String]
                  as? NSNumber)?.floatValue,
              time > 0, time < 1,
              let row0 = scan.intrinsics.first, let fRaw = row0.first,
              fRaw > 0, scan.imageWidth > 0,
              let p0 = interpolateTrajectory(traj, at: t - dt),
              let p1 = interpolateTrajectory(traj, at: t + dt)
        else { return nil }
        let f = fRaw * Float(imgW) / Float(scan.imageWidth)
        func rotation(_ m: simd_float4x4) -> simd_float3x3 {
            simd_float3x3(
                SIMD3(m.columns.0.x, m.columns.0.y, m.columns.0.z),
                SIMD3(m.columns.1.x, m.columns.1.y, m.columns.1.z),
                SIMD3(m.columns.2.x, m.columns.2.y, m.columns.2.z))
        }
        var angle = simd_quatf(
            rotation(p0).transpose * rotation(p1)).angle
        if angle > .pi { angle = 2 * .pi - angle }
        let move = simd_length(SIMD3(
            p1.columns.3.x - p0.columns.3.x,
            p1.columns.3.y - p0.columns.3.y,
            p1.columns.3.z - p0.columns.3.z))
        let span = Float(2 * dt)
        let z = medianHighConfidenceDepth(scan) ?? 2
        return f * (angle + move / z) / span * time
    }

    /// Median LiDAR depth of a scan over its high-confidence pixels
    /// beyond 0.2 m, or nil without any.
    private static func medianHighConfidenceDepth(
        _ scan: ScanExportData
    ) -> Float? {
        let n = lidarW * lidarH
        guard let dURL = scan.depthBinURL,
              let cURL = scan.confidenceBinURL,
              let d = readFloats(dURL, count: n),
              let c = readBytes(cURL, count: n)
        else { return nil }
        var z: [Float] = []
        z.reserveCapacity(n)
        for i in 0..<n where c[i] == 2 && d[i] > 0.2 && d[i].isFinite {
            z.append(d[i])
        }
        guard !z.isEmpty else { return nil }
        z.sort()
        return z[z.count / 2]
    }

    // The iPhone photos' blur check, shared by export() and the photo
    // review (PhotoReviewData), so the review shows what the export does.

    /// The motion-blur limit of a session's photos (predictedBlurPx of
    /// each, nil without an estimate): iphoneMaxBlurPx, or the session's
    /// median if higher, so at most about half of them go.
    static func iphoneBlurLimit(
        _ blurPx: [Float?]
    ) -> (limit: Float, median: Float) {
        let blurs = blurPx.compactMap { $0 }.sorted()
        let median = blurs.isEmpty ? 0 : blurs[blurs.count / 2]
        return (max(iphoneMaxBlurPx, median), median)
    }

    /// Why the blur check leaves out an iPhone photo, or nil if it keeps
    /// it. The predicted motion blur decides when there is an estimate;
    /// the sharpness score (under blurThreshold) only without one, as it
    /// is low for sharp photos of plain walls too. A photo that can't be
    /// scored is kept.
    static func iphoneBlurReason(
        score: Float?, blurPx: Float?, limit: Float
    ) -> String? {
        if let px = blurPx {
            return px > limit
                ? String(format: "motion blur %.1f px", px) : nil
        }
        if let s = score, s < blurThreshold {
            return String(format: "sharpness %.0f", s)
        }
        return nil
    }

    /// iphoneDropReason of a photo left out in the photo review.
    static let reviewDropReason = "left out in review"

    /// The iPhone photos' width in the sensor's landscape frame, as
    /// export() takes it from the first scan: the height of its saved
    /// JPEG (which is portrait), else pose.json's imageWidth.
    /// predictedBlurPx scales the focal length to it.
    static func landscapeImageWidth(_ first: ScanExportData) -> Int {
        if let url = first.iphoneImageURL,
           let size = imageDimensions(url)
        {
            return size.height
        }
        return first.imageWidth
    }

    static func blurScore(
        imageURL: URL
    ) -> Float? {
        guard let source =
            CGImageSourceCreateWithURL(
                imageURL as CFURL, nil),
            let cgImage =
                CGImageSourceCreateThumbnailAtIndex(
                    source, 0, [
                        kCGImageSourceThumbnailMaxPixelSize:
                            640,
                        kCGImageSourceCreateThumbnailFromImageAlways:
                            true,
                        kCGImageSourceShouldCacheImmediately:
                            true,
                        kCGImageSourceShouldCache:
                            false,
                        kCGImageSourceSubsampleFactor: 4,
                    ] as CFDictionary)
        else { return nil }

        let srcW = cgImage.width
        let srcH = cgImage.height
        guard srcW > 0, srcH > 0 else { return nil }

        let targetW = 320
        let targetH = Int(
            Float(targetW) * Float(srcH)
                / Float(srcW)
        )
        guard targetW > 2, targetH > 2
        else { return nil }

        let grayCount = srcW * srcH
        let grayPtr = UnsafeMutablePointer<UInt8>
            .allocate(capacity: grayCount)
        defer { grayPtr.deallocate() }

        let graySpace =
            CGColorSpaceCreateDeviceGray()
        guard let ctx = CGContext(
            data: grayPtr,
            width: srcW, height: srcH,
            bitsPerComponent: 8,
            bytesPerRow: srcW,
            space: graySpace,
            bitmapInfo: CGImageAlphaInfo
                .none.rawValue
        ) else { return nil }
        ctx.draw(
            cgImage,
            in: CGRect(
                x: 0, y: 0,
                width: srcW, height: srcH
            )
        )

        let resCount = targetW * targetH
        let resPtr = UnsafeMutablePointer<UInt8>
            .allocate(capacity: resCount)
        defer { resPtr.deallocate() }

        var srcBuf = vImage_Buffer(
            data: grayPtr,
            height: vImagePixelCount(srcH),
            width: vImagePixelCount(srcW),
            rowBytes: srcW
        )
        var resBuf = vImage_Buffer(
            data: resPtr,
            height: vImagePixelCount(targetH),
            width: vImagePixelCount(targetW),
            rowBytes: targetW
        )
        guard vImageScale_Planar8(
            &srcBuf, &resBuf, nil,
            vImage_Flags(kvImageNoFlags)
        ) == kvImageNoError else { return nil }

        let floatRow =
            targetW * MemoryLayout<Float>.size
        let floatPtr = UnsafeMutablePointer<Float>
            .allocate(capacity: resCount)
        defer { floatPtr.deallocate() }

        var floatBuf = vImage_Buffer(
            data: floatPtr,
            height: vImagePixelCount(targetH),
            width: vImagePixelCount(targetW),
            rowBytes: floatRow
        )
        vImageConvert_Planar8toPlanarF(
            &resBuf, &floatBuf,
            255.0, 0.0,
            vImage_Flags(kvImageNoFlags)
        )

        var kernel: [Float] = [
            0, 1, 0,
            1, -4, 1,
            0, 1, 0,
        ]
        let lapPtr = UnsafeMutablePointer<Float>
            .allocate(capacity: resCount)
        defer { lapPtr.deallocate() }

        var outBuf = vImage_Buffer(
            data: lapPtr,
            height: vImagePixelCount(targetH),
            width: vImagePixelCount(targetW),
            rowBytes: floatRow
        )
        guard vImageConvolve_PlanarF(
            &floatBuf, &outBuf, nil,
            0, 0,
            &kernel, 3, 3,
            0,
            vImage_Flags(kvImageEdgeExtend)
        ) == kvImageNoError else { return nil }

        var mean: Float = 0
        var meanSq: Float = 0
        let len = vDSP_Length(resCount)
        vDSP_meanv(lapPtr, 1, &mean, len)
        vDSP_measqv(lapPtr, 1, &meanSq, len)
        return meanSq - mean * mean
    }

    // MARK: - On-device triangulation

    /// Runs SIFT feature extraction, sequential matching, and
    /// triangulation on iPhone images using known ARKit poses.
    /// Rewrites images.bin and points3D.bin with tracked points.
    func triangulate(
        scans: [ScanExportData],
        cameraConfig: MultiCameraConfig,
        cameraExportMode: CameraExportMode = .pinholeTiles,
        trajectory: [(timestamp: Double, pose: simd_float4x4)]? = nil
    ) throws {
        guard let first = scans.first, scans.count >= 2 else {
            print("[Triangulate] need ≥2 scans")
            return
        }

        let insta360ImagesPerScan: Int
        switch cameraExportMode {
        case .nativeFisheye: insta360ImagesPerScan = cameraConfig.cameras.count * 2
        case .pinholeTiles:  insta360ImagesPerScan = cameraConfig.cameras.count * InstaTileLayout.count
        }

        // Portrait intrinsics (matches cameras.bin)
        let imgW_l = first.imageWidth
        let imgH_l = first.imageHeight
        let fx_l = first.intrinsics[0][0]
        let fy_l = first.intrinsics[1][1]
        let cx_l = first.intrinsics[0][2]
        let cy_l = first.intrinsics[1][2]

        let fx_p = fy_l
        let fy_p = fx_l
        let cx_p = Float(imgH_l - 1) - cy_l
        let cy_p = cx_l

        let K = simd_float3x3(rows: [
            SIMD3(fx_p, 0, cx_p),
            SIMD3(0, fy_p, cy_p),
            SIMD3(0, 0, 1),
        ])

        let iphoneDir = imagesDir
            .appendingPathComponent("face_iphone")

        var imagePaths: [String] = []
        var projMatrices: [Data] = []
        var imageIdMap: [Int: UInt32] = [:]
        var imageId: UInt32 = 1

        for (idx, scan) in scans.enumerated() {
            let path = iphoneDir
                .appendingPathComponent(
                    "\(scan.scanName).jpg"
                ).path
            guard FileManager.default
                .fileExists(atPath: path)
            else {
                imageId += 1
                if !scan.insta360ImageURLs.isEmpty {
                    imageId += UInt32(insta360ImagesPerScan)
                }
                continue
            }

            let T_wc = scan.arkitPose
            let (R_w2c_l, t_w2c_mat) =
                Self.arkitToColmapW2C(T_wc)
            let t_w2c_l = SIMD3(
                t_w2c_mat.columns.3.x,
                t_w2c_mat.columns.3.y,
                t_w2c_mat.columns.3.z
            )
            let R_w2c = Self.portraitRotation * R_w2c_l
            let t_w2c = Self.portraitRotation * t_w2c_l

            // P = K * [R | t]  (3×4, row-major floats)
            let KR = K * R_w2c
            let Kt = K * t_w2c
            var floats: [Float] = [
                KR.columns.0.x, KR.columns.1.x,
                KR.columns.2.x, Kt.x,
                KR.columns.0.y, KR.columns.1.y,
                KR.columns.2.y, Kt.y,
                KR.columns.0.z, KR.columns.1.z,
                KR.columns.2.z, Kt.z,
            ]
            let projData = Data(
                bytes: &floats,
                count: 12 * MemoryLayout<Float>.size
            )

            imageIdMap[imagePaths.count] = imageId
            imagePaths.append(path)
            projMatrices.append(projData)

            imageId += 1
            if !scan.insta360ImageURLs.isEmpty {
                // Same count as the skip above, so image ids match
                // images.bin in both export modes.
                imageId += UInt32(insta360ImagesPerScan)
            }
        }

        guard imagePaths.count >= 2 else {
            print("[Triangulate] <2 valid images")
            return
        }

        print("[Triangulate] running SIFT on "
              + "\(imagePaths.count) images…")

        let triangulator = SfMTriangulator()
        var sfmError: NSError?
        let nPts = triangulator.safeTriangulateImages(
            imagePaths, projectionMatrices: projMatrices,
            error: &sfmError
        )
        if let sfmError {
            print("[Triangulate] failed: \(sfmError)")
            return
        }
        guard nPts > 0 else {
            print("[Triangulate] no points triangulated")
            return
        }
        print("[Triangulate] \(nPts) points, writing…")

        // Build tracked points and observation map
        var trackedPoints: [TrackedPoint] = []
        // imageId → [(px, py, point3DId)]
        var obsMap: [UInt32: [(Float, Float, UInt64)]] = [:]

        for i in 0..<nPts {
            var x: Float = 0, y: Float = 0, z: Float = 0
            var r: UInt8 = 0, g: UInt8 = 0, b: UInt8 = 0
            var err: Float = 0
            triangulator.point(
                i, x: &x, y: &y, z: &z,
                r: &r, g: &g, b: &b, error: &err
            )

            let ptId = UInt64(i + 1)
            let trackLen = triangulator
                .trackLength(forPoint: i)
            var track: [(UInt32, Float, Float)] = []

            for j in 0..<trackLen {
                var imgIdx: Int32 = 0
                var px: Float = 0, py: Float = 0
                triangulator.observation(
                    j, forPoint: i,
                    imageIndex: &imgIdx,
                    px: &px, py: &py
                )
                guard let imId = imageIdMap[
                    Int(imgIdx)
                ] else { continue }
                track.append((imId, px, py))
                obsMap[imId, default: []]
                    .append((px, py, ptId))
            }

            trackedPoints.append(TrackedPoint(
                id: ptId,
                position: SIMD3(x, y, z),
                r: r, g: g, b: b,
                error: err, track: track
            ))
        }

        // Rewrite points3D.bin with tracks
        try writeTrackedPoints3DBin(
            points: trackedPoints
        )

        // Rewrite images.bin with observations
        try rewriteImagesBinWithObs(
            scans: scans,
            cameraConfig: cameraConfig,
            obsMap: obsMap,
            cameraExportMode: cameraExportMode,
            trajectory: trajectory
        )

        print("[Triangulate] done — \(nPts) points "
              + "with tracks written")
    }

    private func writeTrackedPoints3DBin(
        points: [TrackedPoint]
    ) throws {
        let url = sparseDir.appendingPathComponent(
            "points3D.bin"
        )
        FileManager.default.createFile(
            atPath: url.path, contents: nil
        )
        let handle = try FileHandle(forWritingTo: url)
        defer { try? handle.close() }

        var header = Data()
        header.appendLE(UInt64(points.count))
        handle.write(header)

        for p in points {
            var chunk = Data()
            chunk.appendLE(p.id)
            chunk.appendLE(Double(p.position.x))
            chunk.appendLE(Double(p.position.y))
            chunk.appendLE(Double(p.position.z))
            chunk.append(contentsOf: [p.r, p.g, p.b])
            chunk.appendLE(Double(p.error))
            chunk.appendLE(UInt64(p.track.count))
            for (imId, px, py) in p.track {
                chunk.appendLE(imId)
                chunk.appendLE(UInt64(0)) // point2D_idx
            }
            handle.write(chunk)
        }
    }

    private func rewriteImagesBinWithObs(
        scans: [ScanExportData],
        cameraConfig: MultiCameraConfig,
        obsMap: [UInt32: [(Float, Float, UInt64)]],
        cameraExportMode: CameraExportMode,
        trajectory: [(timestamp: Double, pose: simd_float4x4)]? = nil
    ) throws {
        let faceRotations = Self.computeFaceRotations()
        let iphoneCameraId: UInt32 = 1
        let faceCount = InstaTileLayout.count
        let hasInsta360 = scans.contains {
            !$0.insta360ImageURLs.isEmpty
        }
        let useFisheye = cameraExportMode == .nativeFisheye && hasInsta360

        let tileCameraIds: [Int: UInt32]
        let fisheyeCameraIds: [(front: UInt32, back: UInt32)]
        if useFisheye {
            tileCameraIds = [:]
            fisheyeCameraIds = cameraConfig.cameras.enumerated().map { (i, _) in
                (front: UInt32(2 + i * 2), back: UInt32(3 + i * 2))
            }
        } else {
            tileCameraIds = hasInsta360
                ? Dictionary(uniqueKeysWithValues:
                    (0..<faceCount).map { ($0, UInt32($0 + 2)) })
                : [:]
            fisheyeCameraIds = []
        }

        var entries: [ImageEntry] = []
        var imageId: UInt32 = 1

        for scan in scans {
            let T_wc = scan.arkitPose
            let (R_w2c_l, t_w2c_mat) =
                Self.arkitToColmapW2C(T_wc)
            let t_w2c_l = SIMD3(
                t_w2c_mat.columns.3.x,
                t_w2c_mat.columns.3.y,
                t_w2c_mat.columns.3.z
            )

            let R_w2c_p = Self.portraitRotation * R_w2c_l
            let t_w2c_p = Self.portraitRotation * t_w2c_l

            let obs = obsMap[imageId]?.map {
                (px: $0.0, py: $0.1, point3DId: Int64($0.2))
            } ?? []

            entries.append(ImageEntry(
                imageId: imageId,
                quatWXYZ: Self.rotationToQuatWXYZ(R_w2c_p),
                tvec: t_w2c_p,
                cameraId: iphoneCameraId,
                name: "face_iphone/\(scan.scanName).jpg",
                observations: obs
            ))
            imageId += 1

            if !scan.insta360ImageURLs.isEmpty {
                let x5Pose: simd_float4x4
                if let cmdTs = scan.insta360CommandTimestamp,
                   let traj = trajectory,
                   let interpolated = Self.interpolateTrajectory(
                       traj, at: cmdTs + Self.x5ShutterDelay
                   )
                {
                    x5Pose = interpolated
                } else {
                    x5Pose = T_wc
                }

                for (camIdx, camCfg) in cameraConfig.cameras.enumerated() {
                    let T_insta_arkit = Self.erpFromARKit(
                        camCfg.extrinsic
                    )
                    let T_insta_world =
                        T_insta_arkit * x5Pose.inverse
                    let R_iw = simd_float3x3(
                        SIMD3(T_insta_world.columns.0.x,
                              T_insta_world.columns.0.y,
                              T_insta_world.columns.0.z),
                        SIMD3(T_insta_world.columns.1.x,
                              T_insta_world.columns.1.y,
                              T_insta_world.columns.1.z),
                        SIMD3(T_insta_world.columns.2.x,
                              T_insta_world.columns.2.y,
                              T_insta_world.columns.2.z)
                    )
                    let t_i = SIMD3(
                        T_insta_world.columns.3.x,
                        T_insta_world.columns.3.y,
                        T_insta_world.columns.3.z
                    )
                    let C_i = -R_iw.transpose * t_i
                    let C_col = Self.arkitToColmap * C_i
                    let R_col = R_iw * Self.arkitToColmap

                    if useFisheye {
                        let ids = fisheyeCameraIds[camIdx]

                        let R_front = R_col
                        let t_front = -(R_front * C_col)
                        entries.append(ImageEntry(
                            imageId: imageId,
                            quatWXYZ: Self.rotationToQuatWXYZ(R_front),
                            tvec: t_front,
                            cameraId: ids.front,
                            name: "fisheye_front/\(scan.scanName).jpg",
                            observations: []
                        ))
                        imageId += 1

                        let R_back = Self.R_y_pi * R_col
                        let t_back = -(R_back * C_col)
                        entries.append(ImageEntry(
                            imageId: imageId,
                            quatWXYZ: Self.rotationToQuatWXYZ(R_back),
                            tvec: t_back,
                            cameraId: ids.back,
                            name: "fisheye_back/\(scan.scanName).jpg",
                            observations: []
                        ))
                        imageId += 1
                    } else {
                        for (fIdx, cfp) in
                            faceRotations.enumerated()
                        {
                            guard let cId = tileCameraIds[fIdx]
                            else { continue }
                            let R_t = cfp * R_col
                            let t_t = -(R_t * C_col)
                            entries.append(ImageEntry(
                                imageId: imageId,
                                quatWXYZ: Self.rotationToQuatWXYZ(R_t),
                                tvec: t_t,
                                cameraId: cId,
                                name: "face_\(String(format: "%02d", fIdx))/\(scan.scanName).jpg",
                                observations: []
                            ))
                            imageId += 1
                        }
                    }
                }
            }
        }

        try writeImagesBinWithObs(entries: entries)
    }

    private func writeImagesBinWithObs(
        entries: [ImageEntry]
    ) throws {
        var data = Data()
        data.appendLE(UInt64(entries.count))
        for e in entries {
            data.appendLE(e.imageId)
            for v in e.quatWXYZ {
                data.appendLE(Double(v))
            }
            data.appendLE(Double(e.tvec.x))
            data.appendLE(Double(e.tvec.y))
            data.appendLE(Double(e.tvec.z))
            data.appendLE(e.cameraId)
            data.append(e.name.data(using: .utf8)!)
            data.append(0)
            data.appendLE(
                UInt64(e.observations.count)
            )
            for obs in e.observations {
                data.appendLE(Double(obs.px))
                data.appendLE(Double(obs.py))
                data.appendLE(
                    Int64(obs.point3DId)
                )
            }
        }
        try data.write(
            to: sparseDir
                .appendingPathComponent("images.bin")
        )
    }

    // MARK: - Coordinate math

    /// ARKit camera-to-world 4x4 → COLMAP world-to-camera (R_w2c 3x3, t as 4x4 col)
    static func arkitToColmapW2C(_ T_wc: simd_float4x4) -> (simd_float3x3, simd_float4x4) {
        let R_c2w_arkit = simd_float3x3(
            SIMD3(T_wc.columns.0.x, T_wc.columns.0.y, T_wc.columns.0.z),
            SIMD3(T_wc.columns.1.x, T_wc.columns.1.y, T_wc.columns.1.z),
            SIMD3(T_wc.columns.2.x, T_wc.columns.2.y, T_wc.columns.2.z)
        )
        let C_arkit = SIMD3(T_wc.columns.3.x, T_wc.columns.3.y, T_wc.columns.3.z)
        let R_c2w_col = arkitToColmap * R_c2w_arkit * arkitToColmap
        let C_col = arkitToColmap * C_arkit
        let R_w2c = R_c2w_col.transpose
        let t_w2c = -(R_w2c * C_col)
        var result = simd_float4x4(1)
        result.columns.3 = SIMD4(t_w2c, 1)
        return (R_w2c, result)
    }

    static func rotationToQuatWXYZ(_ R: simd_float3x3) -> [Float] {
        let q = simd_quatf(R)
        let sign: Float = q.real >= 0 ? 1 : -1
        return [q.real * sign, q.imag.x * sign, q.imag.y * sign, q.imag.z * sign]
    }

    /// Face rotations (cam_from_pano) of InstaTileLayout, the same as the
    /// tiles are rendered with.
    static func computeFaceRotations() -> [simd_float3x3] {
        ERPTileSlicer.computeFaceRotations()
    }

    // MARK: - Trajectory interpolation

    private func loadTrajectory()
        -> [(timestamp: Double, pose: simd_float4x4)]?
    {
        Self.loadTrajectory(sessionDirectory: sessionDirectory)
    }

    static func loadTrajectory(sessionDirectory: URL)
        -> [(timestamp: Double, pose: simd_float4x4)]?
    {
        let url = sessionDirectory
            .appendingPathComponent("raw/trajectory.json")
        guard let data = try? Data(contentsOf: url),
              let traj = try? JSONDecoder().decode(
                  TrajectoryData.self, from: data
              )
        else { return nil }
        return traj.poses.compactMap { entry in
            let T = entry.transform
            guard T.count == 4,
                  T.allSatisfy({ $0.count == 4 })
            else { return nil }
            let pose = simd_float4x4(columns: (
                SIMD4(T[0][0], T[0][1], T[0][2], T[0][3]),
                SIMD4(T[1][0], T[1][1], T[1][2], T[1][3]),
                SIMD4(T[2][0], T[2][1], T[2][2], T[2][3]),
                SIMD4(T[3][0], T[3][1], T[3][2], T[3][3])
            ))
            return (timestamp: entry.timestamp, pose: pose)
        }
    }

    static func interpolateTrajectory(
        _ trajectory: [(timestamp: Double, pose: simd_float4x4)],
        at timestamp: Double
    ) -> simd_float4x4? {
        guard trajectory.count >= 2
        else { return trajectory.first?.pose }
        guard let afterIdx = trajectory.firstIndex(
            where: { $0.timestamp >= timestamp }
        ) else { return trajectory.last?.pose }
        guard afterIdx > 0
        else { return trajectory.first?.pose }
        let before = trajectory[afterIdx - 1]
        let after = trajectory[afterIdx]
        let t = Float(
            (timestamp - before.timestamp)
                / (after.timestamp - before.timestamp)
        )
        return PoseInterpolation.interpolate(
            from: before.pose, to: after.pose, t: t
        )
    }
}

// MARK: - Supporting types

struct ScanExportData {
    let scanName: String
    let arkitPose: simd_float4x4       // ARKit camera-to-world
    let intrinsics: [[Float]]          // 3x3 from pose.json
    let imageWidth: Int
    let imageHeight: Int
    let depthBinURL: URL?
    let smoothedDepthBinURL: URL?
    let iphoneImageURL: URL?
    var insta360ImageURLs: [String: URL]  // cameraId → ERP path
    let insta360CommandTimestamp: Double?  // systemUptime when X5 capture was issued
    /// ARKit time of the iPhone frame (pose.json timestamp, the
    /// trajectory's clock), or nil if unknown.
    var frameTimestamp: Double? = nil
    /// Why the export leaves out this scan's iPhone image and its depth
    /// map (blur, missing file, the photo review), or nil if they're
    /// exported. The scan's 360 shots and LiDAR points are exported
    /// either way.
    var iphoneDropReason: String? = nil

    /// Whether the export writes this scan's iPhone image.
    var exportsIphoneImage: Bool { iphoneDropReason == nil }

    /// The LiDAR confidence map saved next to depth.bin (UInt8 per depth
    /// pixel; 0 low, 1 medium, 2 high).
    var confidenceBinURL: URL? {
        depthBinURL?.deletingLastPathComponent()
            .appendingPathComponent("confidence.bin")
    }
}

private struct ImageEntry {
    let imageId: UInt32
    let quatWXYZ: [Float]
    let tvec: SIMD3<Float>
    let cameraId: UInt32
    let name: String
    var observations: [(px: Float, py: Float, point3DId: Int64)]
}

private struct UnprojectedPoint {
    let worldPos: SIMD3<Float>
    let portraitX: Float
    let portraitY: Float
}

private struct ColoredPoint {
    let position: SIMD3<Float>
    let r: UInt8
    let g: UInt8
    let b: UInt8
}

/// Merges LiDAR samples that fall in the same cube of a grid into one
/// point at their mean position with their mean colour. Points keep the
/// order their cubes were first hit in, so an export is repeatable.
private struct LidarVoxelGrid {
    let size: Float
    private var index: [Int64: Int32] = [:]
    private var sums: [SIMD3<Float>] = []
    private var colours: [SIMD3<Float>] = []
    private var counts: [Float] = []
    /// Samples added.
    private(set) var samples = 0

    init(size: Float) { self.size = size }

    mutating func add(_ p: SIMD3<Float>, _ r: UInt8, _ g: UInt8, _ b: UInt8) {
        let k = (p / size).rounded(.down)
        // Also false for NaN. 2^20 cubes each way is 15 km at 1.5 cm.
        let lim: Float = 1_000_000
        guard abs(k.x) < lim, abs(k.y) < lim, abs(k.z) < lim else { return }
        let o: Int64 = 1 << 20
        let kx: Int64 = Int64(k.x) + o
        let ky: Int64 = Int64(k.y) + o
        let kz: Int64 = Int64(k.z) + o
        let key: Int64 = (kx << 42) | (ky << 21) | kz
        let c = SIMD3<Float>(Float(r), Float(g), Float(b))
        samples += 1
        if let i = index[key] {
            let j = Int(i)
            sums[j] += p
            colours[j] += c
            counts[j] += 1
        } else {
            index[key] = Int32(sums.count)
            sums.append(p)
            colours.append(c)
            counts.append(1)
        }
    }

    func points() -> [ColoredPoint] {
        sums.indices.map { i in
            let n = counts[i]
            let c = colours[i] / n
            func byte(_ v: Float) -> UInt8 {
                UInt8(min(max(v.rounded(), 0), 255))
            }
            return ColoredPoint(
                position: sums[i] / n,
                r: byte(c.x), g: byte(c.y), b: byte(c.z))
        }
    }
}

private struct TrackedPoint {
    let id: UInt64
    let position: SIMD3<Float>
    let r: UInt8
    let g: UInt8
    let b: UInt8
    let error: Float
    let track: [(UInt32, Float, Float)]
}

// MARK: - Data helpers (already defined in COLMAPExporter originally, keep here)

private extension Data {
    mutating func appendLE<T: FixedWidthInteger>(_ value: T) {
        var v = value.littleEndian
        append(Data(bytes: &v, count: MemoryLayout<T>.size))
    }
    mutating func appendLE(_ value: Double) {
        var v = value
        append(Data(bytes: &v, count: 8))
    }
    mutating func appendLE(_ value: Float) {
        appendLE(Double(value))
    }
    mutating func appendLE(_ value: Int32) {
        var v = value.littleEndian
        append(Data(bytes: &v, count: 4))
    }
}

// MARK: - ARKit tracking check

/// Flags ARKit's corrections of its world (TrackingCorrection) and scans
/// taken while tracking was limited, so a session whose poses won't line up
/// can be spotted on the phone. A large correction splits the session: the
/// processing pipeline keeps only the part with the most images
/// (bundle_adjust_model.py, relocalised_frames), and the summary names it.
enum ARKitTrackingCheck {
    struct Jump: Codable {
        /// Seconds since the first trajectory pose.
        let time: Double
        let jumpCm: Float
        let nearestScan: String
    }

    struct LimitedScan: Codable {
        let scan: String
        let state: String
    }

    /// A TrackingCorrection between the first and the last scan.
    struct Correction: Codable {
        /// Seconds since the first trajectory pose.
        let time: Double
        let shiftCm: Float
        let yawDeg: Float
        /// TrackingCorrection.isLarge: the scans before and after it don't
        /// line up.
        let large: Bool
        /// The first scan whose iPhone frame came after it, or "end".
        let firstScanAfter: String
    }

    struct Result: Codable {
        let jumps: [Jump]
        let corrections: [Correction]
        let limitedScans: [LimitedScan]
        let summary: String
    }

    /// A step over 5 cm between consecutive 60 Hz poses (over 3 m/s)
    /// is a tracking correction, not walking: in a 9-minute walk the
    /// 99.9th-percentile step was 2.4 cm.
    static let minJumpM: Float = 0.05
    static let minJumpSpeed: Float = 3.0

    static func run(
        sessionDirectory: URL,
        trajectory: [(timestamp: Double, pose: simd_float4x4)]?
    ) -> Result {
        // Scan times and tracking states come from each pose.json.
        var scanTimes: [(t: Double, name: String)] = []
        var limited: [LimitedScan] = []
        // Capture times of the export's frames, as the pipeline places them:
        // the iPhone image (1 image) and each 360 shot at its command time
        // plus x5ShutterDelay (8 tiles).
        var frames: [(t: Double, scan: String, images: Int)] = []
        let iphoneDir = sessionDirectory
            .appendingPathComponent("raw/iphone")
        let dirs = ((try? FileManager.default.contentsOfDirectory(
            at: iphoneDir, includingPropertiesForKeys: nil)) ?? [])
            .filter { $0.lastPathComponent.hasPrefix("scan_") }
            .sorted { $0.path < $1.path }
        for dir in dirs {
            guard let data = try? Data(contentsOf:
                    dir.appendingPathComponent("pose.json")),
                  let pose = try? JSONDecoder().decode(
                    ScanPose.self, from: data)
            else { continue }
            let name = dir.lastPathComponent
            scanTimes.append((t: pose.timestamp, name: name))
            frames.append((t: pose.timestamp, scan: name, images: 1))
            for c in pose.insta360Captures {
                frames.append((
                    t: c.commandTimestamp + COLMAPExporter.x5ShutterDelay,
                    scan: name, images: 8))
            }
            if let state = pose.trackingState, state != "normal" {
                limited.append(LimitedScan(scan: name, state: state))
            }
        }

        var jumps: [Jump] = []
        if let traj = trajectory, traj.count >= 2 {
            let t0 = traj[0].timestamp
            for i in 1..<traj.count {
                let dt = Float(traj[i].timestamp
                    - traj[i - 1].timestamp)
                guard dt > 0 else { continue }
                let a = traj[i - 1].pose.columns.3
                let b = traj[i].pose.columns.3
                let step = simd_length(SIMD3<Float>(
                    b.x - a.x, b.y - a.y, b.z - a.z))
                guard step > minJumpM, step / dt > minJumpSpeed
                else { continue }
                let t = traj[i].timestamp
                let nearest = scanTimes.min {
                    abs($0.t - t) < abs($1.t - t)
                }?.name ?? "?"
                jumps.append(Jump(
                    time: t - t0, jumpCm: step * 100,
                    nearestScan: nearest))
            }
        }

        // ARKit's corrections between the first and the last frame (it
        // also turns its world once while it starts up), with the rule and
        // sizes the app warns at and the pipeline cuts at.
        var corrections: [Correction] = []
        var large: [TrackingCorrection] = []
        if let traj = trajectory, traj.count >= 2,
           let lo = frames.map({ $0.t }).min(),
           let hi = frames.map({ $0.t }).max()
        {
            let t0 = traj[0].timestamp
            for c in TrackingCorrectionDetector.corrections(in: traj)
            where c.start > lo && c.start < hi {
                let next = scanTimes.filter { $0.t >= c.start }
                    .min { $0.t < $1.t }?.name ?? "end"
                corrections.append(Correction(
                    time: c.start - t0, shiftCm: c.shiftM * 100,
                    yawDeg: c.yawDeg, large: c.isLarge,
                    firstScanAfter: next))
                if c.isLarge { large.append(c) }
            }
        }

        var parts: [String] = []
        if let top = corrections.max(by: { $0.shiftCm < $1.shiftCm }) {
            parts.append(String(
                format: "ARKit corrected its position %ld times (largest"
                    + " %.0f cm, %.1f°)",
                corrections.count, top.shiftCm, abs(top.yawDeg)))
        }
        if !large.isEmpty {
            // The session is cut at each large correction; the part with
            // the most images goes on (relocalised_frames).
            let starts = large.map(\.start).sorted()
            var images = [Int](repeating: 0, count: starts.count + 1)
            var scans = [[String]](repeating: [], count: starts.count + 1)
            for f in frames {
                let k = starts.filter { $0 <= f.t }.count
                images[k] += f.images
                scans[k].append(f.scan)
            }
            let keep = images.indices.max {
                (images[$0], -$0) < (images[$1], -$1)
            } ?? 0
            // Scan counts, not images: the export's blur filters still
            // leave images out, so image counts would not match the
            // pipeline's log.
            func range(_ k: Int) -> String {
                let s = Set(scans[k]).sorted()
                guard let a = s.first, let b = s.last else { return "" }
                return (a == b ? a : "\(a)–\(b)") + " (\(s.count) scans)"
            }
            let cuts = corrections.filter(\.large).map {
                String(format: "%.0f cm, %.1f° before %@",
                       $0.shiftCm, abs($0.yawDeg), $0.firstScanAfter)
            }
            let left = images.indices
                .filter { $0 != keep && images[$0] > 0 }
                .map { range($0) }
            // Built in steps: as one + chain the compiler gave up
            // type-checking it (Xcode 16.2).
            let kept: String = range(keep)
            var text: String = "large: "
            text += cuts.joined(separator: ", ")
            text += ". Scans on either side of a large correction don't"
            text += " line up; processing keeps \(kept) and leaves out "
            text += left.joined(separator: ", ")
            parts.append(text)
        }
        if !limited.isEmpty {
            let list = limited.prefix(8).map(\.scan)
                .joined(separator: ", ")
                + (limited.count > 8 ? ", …" : "")
            parts.append("tracking limited at \(limited.count)"
                + " scans: \(list)")
        }
        let summary = parts.isEmpty
            ? "No ARKit position jumps found"
            : parts.joined(separator: "; ")
        return Result(
            jumps: jumps, corrections: corrections, limitedScans: limited,
            summary: summary)
    }

    /// Writes the result to <session>/arkit_check.json for the
    /// processing pipeline.
    static func save(_ result: Result, in sessionDirectory: URL) {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        encoder.keyEncodingStrategy = .convertToSnakeCase
        if let data = try? encoder.encode(result) {
            try? data.write(to: sessionDirectory
                .appendingPathComponent("arkit_check.json"))
        }
    }
}

// MARK: - Pose advice

extension ARKitTrackingCheck {
    /// What a session's poses need before training. The processing
    /// pipeline trains an uploaded model's poses as they are unless Bundle
    /// Adjust COLMAP Model is on (BUNDLE_ADJUST_COLMAP_MODEL, default off):
    /// bundle_adjust_model.py then re-aligns the poses to the photos and,
    /// at a large correction, keeps only the part with the most images.
    enum PoseNeed {
        /// No corrections during the scans: fine to train as they are.
        case steady
        /// Corrections or limited tracking: turn bundle adjustment on.
        case refine
        /// A large correction: bundle adjustment also leaves a part out.
        case split
    }

    struct PoseAdvice {
        let need: PoseNeed
        let title: String
        let text: String
    }

    /// For the export screen and the session summary, from the check's
    /// counts and its largest correction.
    static func poseAdvice(
        corrections: Int, large: Int, limited: Int,
        largestShiftCm: Float, largestYawDeg: Float
    ) -> PoseAdvice {
        let need: PoseNeed
        let title: String
        var text: String
        if large > 0 {
            need = .split
            title = "Part of the session won't line up"
            text = large == 1
                ? "ARKit made a large correction"
                : "ARKit made \(large) large corrections"
            text += String(
                format: " (at least %.0f cm or %.1f°), so the scans on either"
                    + " side of one don't line up.",
                TrackingCorrection.largeShiftM * 100,
                TrackingCorrection.largeYawDeg)
            text += " With Bundle Adjust COLMAP Model on, processing keeps"
            text += " the part with the most images (named below) and"
            text += " re-aligns its poses to the photos. With it off, every"
            text += " scan is trained as it is and the parts can show twice."
            text += " To keep the rest, scan that part again."
        } else if corrections > 0 || limited > 0 {
            need = .refine
            title = "Poses need refining"
            text = ""
            if corrections > 0 {
                text = corrections == 1
                    ? "ARKit corrected its position once"
                    : "ARKit corrected its position \(corrections) times"
                text += " during the scans"
                text += String(
                    format: " (largest %.0f cm, %.1f°), so scans taken before"
                        + " and after a correction are off by up to that much.",
                    largestShiftCm, largestYawDeg)
            }
            text += text.isEmpty ? "" : " "
            text += "Turn on Bundle Adjust COLMAP Model when processing: it"
            text += " re-aligns the poses to the photos before training."
        } else {
            need = .steady
            title = "Tracking steady"
            text = "ARKit made no corrections between the first and the last"
            text += " scan, so the poses can be trained as they are. Bundle"
            text += " Adjust COLMAP Model in processing still sharpens them"
            text += " a little."
        }
        if limited == 1 {
            text += " Tracking was limited at 1 scan, so its pose may be"
            text += " further off. Bundle adjustment refines it too, or"
            text += " leave it out in Review Blurry Photos (All)."
        } else if limited > 1 {
            text += " Tracking was limited at \(limited) scans, so their"
            text += " poses may be further off. Bundle adjustment refines"
            text += " them too, or leave them out in Review Blurry Photos"
            text += " (All)."
        }
        return PoseAdvice(need: need, title: title, text: text)
    }
}

extension ARKitTrackingCheck.Result {
    /// poseAdvice for this check; the largest correction by shift, as in
    /// the summary.
    var poseAdvice: ARKitTrackingCheck.PoseAdvice {
        let top = corrections.max { $0.shiftCm < $1.shiftCm }
        return ARKitTrackingCheck.poseAdvice(
            corrections: corrections.count,
            large: corrections.filter { $0.large }.count,
            limited: limitedScans.count,
            largestShiftCm: top?.shiftCm ?? 0,
            largestYawDeg: abs(top?.yawDeg ?? 0))
    }
}

// MARK: - Parallel work

/// Runs export work for the indices 0..<count on up to `workers` threads at
/// once (COLMAPExporter.workerCount). Each thread takes the next index when
/// it has finished one, so the phone's faster cores do more of them.
/// Returns when all are done.
enum ExportWork {
    static func run(count: Int, workers: Int, _ body: (Int) -> Void) {
        guard count > 0 else { return }
        let threads = min(max(workers, 1), count)
        if threads == 1 {
            for i in 0..<count {
                autoreleasepool { body(i) }
            }
            return
        }
        let next = ExportWorkIndex(count: count)
        DispatchQueue.concurrentPerform(iterations: threads) { _ in
            while let i = next.take() {
                autoreleasepool { body(i) }
            }
        }
    }
}

/// The next index of an ExportWork run, handed out under a lock.
final class ExportWorkIndex: @unchecked Sendable {
    private let lock = NSLock()
    private var next = 0
    private let count: Int

    init(count: Int) {
        self.count = count
    }

    func take() -> Int? {
        lock.lock()
        defer { lock.unlock() }
        guard next < count else { return nil }
        next += 1
        return next - 1
    }
}

/// Counts the finished items of an ExportWork run, for progress lines:
/// finish() returns the count every `every` items and at the last one.
final class ExportWorkCounter: @unchecked Sendable {
    private let lock = NSLock()
    private var done = 0
    private let total: Int
    private let every: Int

    init(total: Int, every: Int) {
        self.total = total
        self.every = max(1, every)
    }

    func finish() -> Int? {
        lock.lock()
        defer { lock.unlock() }
        done += 1
        return done % every == 0 || done == total ? done : nil
    }
}

/// The export's progress for the progress bar (0...1). Each step has a
/// fixed share, set from rough timings of the steps: checking sharpness,
/// the points (LiDAR, or SfM, which takes longer), the masks, and the
/// images, which take most of the time; within the images every image
/// adds its share of work (beginImages, addImageWork). Safe from several
/// threads; reports at most every half percent.
final class ExportProgressMeter: @unchecked Sendable {
    enum Step: Int {
        case sharpness
        case points
        case masks
        case images
    }

    private let lock = NSLock()
    private let weights: [Double]
    private let report: ((Double) -> Void)?
    private var lastReported: Double = -1
    private var imageTotal: Double = 1
    private var imageDone: Double = 0

    init(sfm: Bool, report: ((Double) -> Void)?) {
        weights = sfm ? [4, 24, 2, 70] : [4, 6, 2, 88]
        self.report = report
    }

    /// `fraction` of `step` done (the steps before it count as done).
    func set(_ step: Step, _ fraction: Double) {
        var done = 0.0
        for i in 0..<step.rawValue {
            done += weights[i]
        }
        done += weights[step.rawValue] * min(1, max(0, fraction))
        let total = weights.reduce(0, +)
        let f = done / total
        lock.lock()
        let due = f >= lastReported + 0.005 || (f >= 1 && lastReported < 1)
        if due {
            lastReported = f
        }
        lock.unlock()
        if due {
            report?(f)
        }
    }

    func beginImages(totalUnits: Double) {
        lock.lock()
        imageTotal = max(1, totalUnits)
        imageDone = 0
        lock.unlock()
        set(.images, 0)
    }

    func addImageWork(_ units: Double) {
        lock.lock()
        imageDone += units
        let f = imageDone / imageTotal
        lock.unlock()
        set(.images, f)
    }
}

// MARK: - Export trace

/// Progress lines of the current export, written to
/// <session>/export_trace.log and flushed to disk one by one. iOS leaves
/// no crash report for some ways the app can end, so the last line
/// still says which step the export was in. The export screen shows
/// the last lines when an export did not finish.
enum ExportTrace {
    static let fileName = "export_trace.log"
    private static let endMarker = "export ended: "
    private static let lock = NSLock()
    private static var handle: FileHandle?
    private static var start = Date()

    /// Starts the trace of a new export, replacing the previous one, and
    /// starts writing crash details (signal, stack, uncaught exceptions)
    /// into it.
    static func begin(sessionDirectory: URL, _ line: String) {
        lock.lock()
        defer { lock.unlock() }
        RigCalibratorBridge.stopCrashCapture()
        try? handle?.close()
        let url = sessionDirectory.appendingPathComponent(fileName)
        FileManager.default.createFile(atPath: url.path, contents: nil)
        handle = try? FileHandle(forWritingTo: url)
        start = Date()
        write(line)
        if let fd = handle?.fileDescriptor {
            let env = RigCalibratorBridge.installCrashCapture(fileDescriptor: fd)
            for envLine in env.split(separator: "\n") {
                write(String(envLine))
            }
        }
    }

    /// Adds a line while an export is running; does nothing otherwise.
    static func note(_ line: String) {
        lock.lock()
        defer { lock.unlock() }
        write(line)
    }

    /// Writes the last line of the export and closes the trace.
    static func finish(_ line: String) {
        lock.lock()
        defer { lock.unlock() }
        write(endMarker + line)
        RigCalibratorBridge.stopCrashCapture()
        try? handle?.close()
        handle = nil
    }

    /// A session's finished COLMAP export: when it ended, and its settings
    /// and points as the trace names them.
    struct Finished {
        let date: Date
        /// E.g. "tiles 3072 px, 2,009,507 LiDAR points".
        let details: String
    }

    /// The session's last export if it ended with the COLMAP model ready
    /// and the model files are still there; nil otherwise (never
    /// exported, failed, stopped, or the colmap folder removed).
    static func finished(sessionDirectory: URL) -> Finished? {
        let url = sessionDirectory.appendingPathComponent(fileName)
        let sparse = sessionDirectory
            .appendingPathComponent("colmap/sparse/0")
        let fm = FileManager.default
        for name in ["cameras.bin", "images.bin", "points3D.bin"] {
            guard fm.fileExists(
                atPath: sparse.appendingPathComponent(name).path)
            else { return nil }
        }
        guard let text = try? String(contentsOf: url, encoding: .utf8)
        else { return nil }
        let lines = text.split(separator: "\n").map(String.init)
        guard let last = lines.last,
              last.contains(endMarker + "COLMAP model ready")
        else { return nil }
        let values = try? url.resourceValues(
            forKeys: [.contentModificationDateKey])
        let date = values?.contentModificationDate ?? Date()

        var parts: [String] = []
        if let mode = value(after: "export started: ", in: lines,
                            upTo: ",")
        {
            parts.append(mode == "nativeFisheye" ? "fisheye" : "tiles")
        }
        if let tiles = value(after: "360 tiles: ", in: lines, upTo: ","),
           parts.first == "tiles"
        {
            parts[0] = "tiles " + tiles
        }
        if let points = value(after: "points3D: ", in: lines, upTo: " (") {
            // "2009507 LiDAR points" or "48211 SfM points from …".
            let words = points.split(separator: " ")
            if words.count >= 2, let n = Int(words[0]) {
                parts.append(n.formatted() + " " + words[1] + " points")
            }
        }
        return Finished(date: date, details: parts.joined(separator: ", "))
    }

    /// The text after the last line's `prefix`, up to `end` (or the line's
    /// end), from the last line that has the prefix.
    private static func value(
        after prefix: String, in lines: [String], upTo end: String
    ) -> String? {
        guard let line = lines.last(where: { $0.contains(prefix) }),
              let start = line.range(of: prefix)
        else { return nil }
        let rest = line[start.upperBound...]
        if let stop = rest.range(of: end) {
            return String(rest[..<stop.lowerBound])
        }
        return String(rest)
    }

    /// Lines of the session's trace when its export did not finish, i.e.
    /// the app ended during it; nil otherwise. When a crash was captured
    /// ("!!! " lines), the `count` lines before it and its first lines;
    /// otherwise the last `count` lines.
    static func unfinished(
        sessionDirectory: URL, count: Int = 4
    ) -> [String]? {
        let url = sessionDirectory.appendingPathComponent(fileName)
        guard let text = try? String(contentsOf: url, encoding: .utf8)
        else { return nil }
        let lines = text.split(separator: "\n").map(String.init)
        guard let last = lines.last, !last.contains(endMarker)
        else { return nil }
        if let crash = lines.firstIndex(where: { $0.hasPrefix("!!! ") }) {
            let lo = max(0, crash - count)
            let hi = min(lines.count, crash + 8)
            return Array(lines[lo..<hi])
        }
        return Array(lines.suffix(count))
    }

    /// Caller holds `lock`. Each line gets the elapsed time and, unless
    /// it already has them, the memory numbers, so a memory kill shows
    /// up as falling headroom.
    private static func write(_ line: String) {
        guard let h = handle else { return }
        let t = String(format: "%6.1fs ",
                       Date().timeIntervalSince(start))
        let mem = line.contains("MB left")
            ? "" : " (\(COLMAPExporter.memorySummary()))"
        try? h.write(contentsOf: Data((t + line + mem + "\n").utf8))
        try? h.synchronize()
    }
}
