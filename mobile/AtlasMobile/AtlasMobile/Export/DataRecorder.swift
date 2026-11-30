import Foundation
import CoreImage
import CoreVideo
import ImageIO
import simd

/// Records capture data to disk following the atlas-mobile directory structure.
final class DataRecorder {
    let sessionDirectory: URL
    
    /// Coverage map for tracking LiDAR coverage - set by CaptureSessionManager.
    weak var coverageMap: CoverageMap?

    private let iphoneDir: URL
    private let encoder = JSONEncoder()
    private let ciContext = CIContext()

    init(sessionDirectory: URL) {
        self.sessionDirectory = sessionDirectory
        self.iphoneDir = sessionDirectory.appendingPathComponent("raw/iphone")
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        createDirectoryStructure()
    }

    func saveScan(
        scanIndex: Int,
        arkitFrame: ARKitFrameData,
        insta360Results: [Insta360CaptureResult],
        frameAgeMs: Double? = nil,
        trajectoryDeltaMs: Double? = nil
    ) {
        let scanName = String(format: "scan_%03d", scanIndex)
        let scanDir = iphoneDir.appendingPathComponent(scanName)
        try? FileManager.default.createDirectory(at: scanDir, withIntermediateDirectories: true)

        autoreleasepool {
            savePixelBufferAsJPEG(
                arkitFrame.capturedImage, exif: arkitFrame.exif,
                to: scanDir.appendingPathComponent("rgb.jpg"))
            saveDepthMap(arkitFrame.depthMap, to: scanDir.appendingPathComponent("depth.bin"))
            saveConfidenceMap(arkitFrame.confidenceMap, to: scanDir.appendingPathComponent("confidence.bin"))
            if let smoothed = arkitFrame.smoothedDepthMap {
                saveDepthMap(smoothed, to: scanDir.appendingPathComponent("depth_smoothed.bin"))
            }
        }

        let poseData = ScanPose(
            timestamp: arkitFrame.timestamp,
            transformMatrix: matrixToArray(arkitFrame.pose),
            intrinsics: intrinsicsToArray(arkitFrame.intrinsics),
            imageWidth: Int(arkitFrame.imageResolution.width),
            imageHeight: Int(arkitFrame.imageResolution.height),
            depthWidth: CVPixelBufferGetWidth(arkitFrame.depthMap),
            depthHeight: CVPixelBufferGetHeight(arkitFrame.depthMap),
            insta360Captures: insta360Results.map { result in
                Insta360CaptureRef(
                    cameraId: result.cameraId,
                    arkitTimestamp: result.arkitTimestamp,
                    commandTimestamp: result.commandTimestamp,
                    callbackTimestamp: result.callbackTimestamp
                )
            },
            frameAgeMs: frameAgeMs,
            trajectoryDeltaMs: trajectoryDeltaMs,
            trackingState: arkitFrame.trackingState
        )
        if let poseJSON = try? encoder.encode(poseData) {
            try? poseJSON.write(to: scanDir.appendingPathComponent("pose.json"))
        }
        
        // Notify coverage map of the new scan
        coverageMap?.addScan(directory: scanDir, frame: arkitFrame)
    }

    func updateInsta360Captures(
        scanIndex: Int,
        results: [Insta360CaptureResult],
        peakAngularRateDps: Double? = nil,
        meanAngularRateDps: Double? = nil
    ) {
        guard !results.isEmpty else { return }
        let scanName = String(
            format: "scan_%03d", scanIndex
        )
        let poseURL = iphoneDir
            .appendingPathComponent(scanName)
            .appendingPathComponent("pose.json")
        guard let data = try? Data(
            contentsOf: poseURL
        ) else { return }
        guard var pose = try? JSONDecoder().decode(
            ScanPose.self, from: data
        ) else { return }
        pose.insta360Captures = results.map {
            var ref = Insta360CaptureRef(
                cameraId: $0.cameraId,
                arkitTimestamp: $0.arkitTimestamp,
                commandTimestamp: $0.commandTimestamp,
                callbackTimestamp: $0.callbackTimestamp
            )
            ref.peakAngularRateDps = peakAngularRateDps
            ref.meanAngularRateDps = meanAngularRateDps
            return ref
        }
        if let updated = try? encoder.encode(pose) {
            try? updated.write(to: poseURL)
        }
    }

    func updateExposureTimestamps(
        scanIndex: Int,
        downloads: [Insta360DownloadResult]
    ) {
        let byCamera = Dictionary(
            uniqueKeysWithValues: downloads.compactMap {
                d in
                d.exifTimestamp.map { (d.cameraId, $0) }
            }
        )
        guard !byCamera.isEmpty else { return }
        let scanName = String(
            format: "scan_%03d", scanIndex
        )
        let poseURL = iphoneDir
            .appendingPathComponent(scanName)
            .appendingPathComponent("pose.json")
        guard let data = try? Data(
            contentsOf: poseURL
        ) else { return }
        guard var pose = try? JSONDecoder().decode(
            ScanPose.self, from: data
        ) else { return }
        for i in pose.insta360Captures.indices {
            let cam = pose.insta360Captures[i].cameraId
            if let exif = byCamera[cam] {
                pose.insta360Captures[i]
                    .exifTimestamp = exif
            }
        }
        if let updated = try? encoder.encode(pose) {
            try? updated.write(to: poseURL)
        }
    }

    func saveDownloadedMedia(_ downloads: [Insta360DownloadResult]) async {
        // Files are already written to raw/<cameraId>/scan_NNN.jpg by CameraInstance.downloadPending(into:).
        // Nothing further to do here.
    }

    func saveTrajectory(_ trajectory: TrajectoryData?) async {
        guard let trajectory else { return }
        let url = sessionDirectory.appendingPathComponent("raw/trajectory.json")
        if let data = try? encoder.encode(trajectory) {
            try? data.write(to: url)
        }
    }

    /// URL of a downloaded Insta360 ERP for a given scan — used by CalibrationView.
    func erpURL(cameraId: String, scanIndex: Int) -> URL? {
        let url = sessionDirectory
            .appendingPathComponent("raw/\(cameraId)")
            .appendingPathComponent(String(format: "scan_%03d.jpg", scanIndex))
        return FileManager.default.fileExists(atPath: url.path) ? url : nil
    }

    func buildExportData(sessionDirectory: URL) -> [ScanExportData] {
        let iphoneDir = sessionDirectory.appendingPathComponent("raw/iphone")
        guard let scanDirs = try? FileManager.default.contentsOfDirectory(
            at: iphoneDir, includingPropertiesForKeys: nil
        ).filter({ $0.lastPathComponent.hasPrefix("scan_") }).sorted(by: { $0.path < $1.path })
        else { return [] }

        return scanDirs.compactMap { scanDir in
            let poseURL = scanDir.appendingPathComponent("pose.json")
            guard let data = try? Data(contentsOf: poseURL),
                  let pose = try? JSONDecoder().decode(ScanPose.self, from: data)
            else { return nil }

            let T = pose.transformMatrix
            let arkitPose = simd_float4x4(columns: (
                SIMD4(T[0][0], T[1][0], T[2][0], T[3][0]),
                SIMD4(T[0][1], T[1][1], T[2][1], T[3][1]),
                SIMD4(T[0][2], T[1][2], T[2][2], T[3][2]),
                SIMD4(T[0][3], T[1][3], T[2][3], T[3][3])
            ))

            let rawDir = sessionDirectory.appendingPathComponent("raw")
            var insta360URLs: [String: URL] = [:]
            if let cams = try? FileManager.default.contentsOfDirectory(
                at: rawDir, includingPropertiesForKeys: nil
            ) {
                for camDir in cams where camDir.lastPathComponent != "iphone" {
                    let jpg = camDir.appendingPathComponent("\(scanDir.lastPathComponent).jpg")
                    if FileManager.default.fileExists(atPath: jpg.path) {
                        insta360URLs[camDir.lastPathComponent] = jpg
                    }
                }
            }

            let smoothedURL = scanDir.appendingPathComponent("depth_smoothed.bin")
            let cmdTs = pose.insta360Captures.first?
                .commandTimestamp
            return ScanExportData(
                scanName: scanDir.lastPathComponent,
                arkitPose: arkitPose,
                intrinsics: pose.intrinsics,
                imageWidth: pose.imageWidth,
                imageHeight: pose.imageHeight,
                depthBinURL: scanDir.appendingPathComponent("depth.bin"),
                smoothedDepthBinURL: FileManager.default.fileExists(atPath: smoothedURL.path) ? smoothedURL : nil,
                iphoneImageURL: scanDir.appendingPathComponent("rgb.jpg"),
                insta360ImageURLs: insta360URLs,
                insta360CommandTimestamp: cmdTs,
                frameTimestamp: pose.timestamp
            )
        }
    }

    // MARK: - Private

    private func createDirectoryStructure() {
        let dirs = [
            "raw/iphone",
            "colmap/images",
            "colmap/masks",
            "colmap/init_sparse/0",
            "colmap/sparse/0",
            "colmap/depth_images",
            "masks",
            "calibration",
            "enhanced/depth_dense",
            "enhanced/normals"
        ]
        for dir in dirs {
            try? FileManager.default.createDirectory(
                at: sessionDirectory.appendingPathComponent(dir),
                withIntermediateDirectories: true
            )
        }
    }

    private func saveDepthMap(_ pixelBuffer: CVPixelBuffer, to url: URL) {
        CVPixelBufferLockBaseAddress(pixelBuffer, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(pixelBuffer, .readOnly) }

        let width = CVPixelBufferGetWidth(pixelBuffer)
        let height = CVPixelBufferGetHeight(pixelBuffer)
        let bytesPerRow = CVPixelBufferGetBytesPerRow(pixelBuffer)

        guard let baseAddress = CVPixelBufferGetBaseAddress(pixelBuffer) else { return }
        let data = Data(bytes: baseAddress, count: height * bytesPerRow)
        try? data.write(to: url)
    }

    private func saveConfidenceMap(_ pixelBuffer: CVPixelBuffer, to url: URL) {
        CVPixelBufferLockBaseAddress(pixelBuffer, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(pixelBuffer, .readOnly) }

        let height = CVPixelBufferGetHeight(pixelBuffer)
        let bytesPerRow = CVPixelBufferGetBytesPerRow(pixelBuffer)

        guard let baseAddress = CVPixelBufferGetBaseAddress(pixelBuffer) else { return }
        let data = Data(bytes: baseAddress, count: height * bytesPerRow)
        try? data.write(to: url)
    }

    /// The JPEG carries the frame's exposure EXIF (ExposureMetadata), so a
    /// trainer can read each iPhone image's exposure; the export copies
    /// this file into colmap/images/face_iphone. ImageIO writes the Exif
    /// dictionary given to it; before, CIContext.jpegRepresentation wrote
    /// none of it. Quality 1.0 (ExposureMetadata.jpegQuality).
    private func savePixelBufferAsJPEG(
        _ pixelBuffer: CVPixelBuffer, exif: [String: Any], to url: URL
    ) {
        // ARKit's capturedImage is always landscape (native sensor).
        // Rotate 90° CW so the saved JPEG matches portrait phone orientation.
        let ciImage = CIImage(cvPixelBuffer: pixelBuffer).oriented(.right)
        guard let cg = ciContext.createCGImage(
                  ciImage, from: ciImage.extent, format: .RGBA8,
                  colorSpace: CGColorSpaceCreateDeviceRGB()),
              let dest = CGImageDestinationCreateWithURL(
                  url as CFURL, "public.jpeg" as CFString, 1, nil)
        else { return }
        CGImageDestinationAddImage(
            dest, cg,
            ExposureMetadata.jpegProperties(
                quality: ExposureMetadata.jpegQuality, exif: exif))
        CGImageDestinationFinalize(dest)
    }

    private func matrixToArray(_ m: simd_float4x4) -> [[Float]] {
        [
            [m.columns.0.x, m.columns.1.x, m.columns.2.x, m.columns.3.x],
            [m.columns.0.y, m.columns.1.y, m.columns.2.y, m.columns.3.y],
            [m.columns.0.z, m.columns.1.z, m.columns.2.z, m.columns.3.z],
            [m.columns.0.w, m.columns.1.w, m.columns.2.w, m.columns.3.w]
        ]
    }

    private func intrinsicsToArray(_ m: simd_float3x3) -> [[Float]] {
        [
            [m.columns.0.x, m.columns.1.x, m.columns.2.x],
            [m.columns.0.y, m.columns.1.y, m.columns.2.y],
            [m.columns.0.z, m.columns.1.z, m.columns.2.z]
        ]
    }
}

struct ScanPose: Codable {
    let timestamp: Double
    let transformMatrix: [[Float]]
    let intrinsics: [[Float]]
    let imageWidth: Int
    let imageHeight: Int
    let depthWidth: Int
    let depthHeight: Int
    var insta360Captures: [Insta360CaptureRef]
    let frameAgeMs: Double?
    let trajectoryDeltaMs: Double?
    /// ARKit tracking state at capture; nil in older sessions.
    let trackingState: String?

    enum CodingKeys: String, CodingKey {
        case timestamp
        case transformMatrix = "transform_matrix"
        case intrinsics
        case imageWidth = "image_width"
        case imageHeight = "image_height"
        case depthWidth = "depth_width"
        case depthHeight = "depth_height"
        case insta360Captures = "insta360_captures"
        case frameAgeMs = "frame_age_ms"
        case trajectoryDeltaMs = "trajectory_delta_ms"
        case trackingState = "tracking_state"
    }
}

struct Insta360CaptureRef: Codable {
    let cameraId: String
    let arkitTimestamp: Double
    let commandTimestamp: Double
    let callbackTimestamp: Double
    var exifTimestamp: Double?
    var peakAngularRateDps: Double?
    var meanAngularRateDps: Double?

    enum CodingKeys: String, CodingKey {
        case cameraId = "camera_id"
        case arkitTimestamp = "arkit_timestamp"
        case commandTimestamp = "command_timestamp"
        case callbackTimestamp = "callback_timestamp"
        case exifTimestamp = "exif_timestamp"
        case peakAngularRateDps = "peak_angular_rate_dps"
        case meanAngularRateDps = "mean_angular_rate_dps"
    }
}
