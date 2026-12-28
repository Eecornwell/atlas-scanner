import Foundation
import Combine
import ARKit
import CoreImage
import AudioToolbox
import UIKit

/// Orchestrates the full capture session: ARKit tracking, Insta360 cameras, and data recording.
@MainActor
final class CaptureSessionManager: ObservableObject {
    @Published var isSessionActive = false
    @Published var isReadyToCapture = false
    @Published var isAutoCapturing = false
    @Published var scanCount = 0
    @Published var connectedCameraCount = 0
    @Published var sessionDirectory: URL?
    @Published var showExportSheet = false
    @Published var exportError: String?
    @Published var cameraStatus: String?
    @Published var trackingState: ARCamera.TrackingState = .notAvailable
    @Published var showDepthOverlay = false
    @Published var showMesh = false
    @Published var showCoverage = false
    @Published var showPanoramaGuide = false
    @Published var depthOverlayImage: UIImage?
    @Published var calibCheckImage: UIImage?
    @Published var showCalibCheck = false
    @Published var isCheckingCalib = false
    @Published var isPipelineReady = false

    /// ARKit capture — exposed for CalibrationView.
    let arkitCapture = ARKitCapture()
    private var insta360Manager = Insta360CaptureManager()
    private var pipelineSink: AnyCancellable?
    private var camerasSink: AnyCancellable?
    private let maskManager = MaskManager()
    private var dataRecorder: DataRecorder?
    private var trajectoryRecorder: TrajectoryRecorder?
    private var coverageMap: CoverageMap?
    private var lidarFrameRecorder: LiDARFrameRecorder?
    private var panoramaGuide: PanoramaGuide?
    
    /// Expose coverage map for ARCameraView rendering.
    var coverage: CoverageMap? { coverageMap }
    /// Expose panorama guide for ARCameraView rendering.
    var guide: PanoramaGuide? { panoramaGuide }

    /// Last downloaded Insta360 ERP — exposed for CalibrationView.
    @Published var lastInstaERP: UIImage?
    /// File of the last image downloadLastInsta360Image() returned, so
    /// stitching can read the photo's factory lens calibration.
    private(set) var lastInsta360ImageURL: URL?
    /// Thumbnail of the last captured iPhone RGB frame.
    @Published var lastCapturedThumbnail: UIImage?
    /// Triggers a brief flash animation on capture.
    @Published var captureFlash = false
    /// Monotonic counter — increment to force SwiftUI thumbnail refresh.
    @Published var thumbnailVersion: Int = 0
    /// Live connection diagnostic log for Insta360 cameras.
    @Published var connectionLog: [String] = []
    @Published var connectedCamerasList: [CameraInstance] = []
    @Published var disabledCameraIds: Set<String> = []

    @Published private(set) var isEndingSession = false
    @Published var teardownStage: String = ""
    @Published var captureTiming: String = ""
    @Published var speedMps: Double = 0
    @Published var angularRateDps: Double = 0
    @Published var smoothedAngularRateDps: Double = 0
    @Published var freeSpaceGB: Double = 0
    @Published var x5HoldSteady = false
    /// The live check of the next iPhone photo (ARKitCapture.blurPx and
    /// turnRateDps).
    @Published var blurPx: Double?
    @Published var turnRateDps: Double = 0
    /// Why a scan waits for a sharp photo, for the overlay: in manual
    /// capture from the press of the shutter (waitForSharpPhoto), in auto
    /// capture once a due scan has waited scanWaitNotice (autoScanDue).
    /// Nil while no scan waits.
    @Published private(set) var scanWait: FrameQuality.Problem?
    /// The mini-map is shown (MiniMapPanel).
    @Published var showMiniMap = false
    /// Shown until dismissed after ARKit made a large correction to its world
    /// (TrackingCorrection.isLarge) during this session.
    @Published var trackingWarning: String?
    /// Large ARKit corrections since the first scan of this session.
    @Published var largeCorrectionCount = 0
    private var correctionSink: AnyCancellable?
    private var trackingLogSink: AnyCancellable?
    private var x5HoldTask: Task<Void, Never>?
    /// Motion windows of 360 shots whose takePicture has gone out, by
    /// scan, until the shot's capture returns (x5CommandSent,
    /// finishX5Motion).
    private var x5MotionTasks: [
        Int: Task<(peakDps: Double, meanDps: Double)?, Never>
    ] = [:]
    private var connectTask: Task<Void, Never>?
    private var diskSpaceTimer: Timer?
    /// Auto capture (autoScanDue): the pose and time (systemUptime) of the
    /// last scan, the pose of the last 360 shot, and when the current wait
    /// for a sharp photo began.
    private var lastScanPose: simd_float4x4?
    private var lastScanTime = -TimeInterval.infinity
    private var lastX5Pose: simd_float4x4?
    private var scanWaitStart: TimeInterval?
    /// Where the phone was when a scan's takePicture went out, until the
    /// shot ends (x5ShotEnded), for the 360 guide.
    private var x5ShotStarts: [
        Int: (position: SIMD3<Float>, commandTs: Double)
    ] = [:]
    /// The session's scans for the mini-map, by scan index.
    private var mapScans: [MiniMapScan] = []
    private var miniMapCoverage = MiniMapCoverage()

    init() {
        arkitCapture.$trackingState
            .receive(on: DispatchQueue.main)
            .assign(to: &$trackingState)
        arkitCapture.$depthOverlayImage
            .receive(on: DispatchQueue.main)
            .assign(to: &$depthOverlayImage)
        arkitCapture.$speedMps
            .receive(on: DispatchQueue.main)
            .assign(to: &$speedMps)
        arkitCapture.$angularRateDps
            .receive(on: DispatchQueue.main)
            .assign(to: &$angularRateDps)
        arkitCapture.$smoothedAngularRateDps
            .receive(on: DispatchQueue.main)
            .assign(to: &$smoothedAngularRateDps)
        arkitCapture.$blurPx
            .receive(on: DispatchQueue.main)
            .assign(to: &$blurPx)
        arkitCapture.$turnRateDps
            .receive(on: DispatchQueue.main)
            .assign(to: &$turnRateDps)
        correctionSink = arkitCapture.$lastCorrection
            .compactMap { $0 }
            .receive(on: DispatchQueue.main)
            .sink { [weak self] correction in
                self?.trackingCorrected(correction)
            }
        // Tracking-state changes go to capture_log.txt (not the on-screen
        // log, where "limited" flickers would crowd out the camera lines),
        // so a session shows whether ARKit was relocalizing or limited when
        // it jumped.
        trackingLogSink = arkitCapture.$trackingState
            .map { ARKitCapture.trackingLabel($0) }
            .removeDuplicates()
            .receive(on: DispatchQueue.main)
            .sink { [weak self] label in
                self?.appendToCaptureLog("ARKit tracking: \(label)")
            }
        updateFreeSpace()
    }

    /// Logs every ARKit correction. A large one means the scans before and
    /// after it won't line up (the processing keeps only the part with the
    /// most images), so it also warns. Ignored before the first scan: ARKit
    /// turns its world once while it starts up.
    private func trackingCorrected(_ c: TrackingCorrection) {
        guard isSessionActive, !isEndingSession else { return }
        let after = scanCount > 0
            ? "after scan#\(scanCount - 1)" : "before the first scan"
        logMessage(String(
            format: "ARKit correction: %.0f cm, %+.1f° %@%@",
            c.shiftM * 100, c.yawDeg, after,
            c.isLarge ? " (large)" : ""))
        guard c.isLarge, scanCount > 0 else { return }
        largeCorrectionCount += 1
        trackingWarning = String(
            format: "Tracking jumped %.0f cm, %.1f°. Scans before and"
                + " after this point won't line up, and processing keeps"
                + " only the larger part. To cover the rest, end this"
                + " session and start a new one.",
            c.shiftM * 100, abs(c.yawDeg))
        UINotificationFeedbackGenerator().notificationOccurred(.warning)
    }

    /// Shows "Hold still" from the start of a 360 shot until 1.5 s after
    /// its takePicture goes out (x5CommandSent), or until the shot ends
    /// without one (finishX5Motion). The shot's preparation (settings
    /// check, photo list) comes before takePicture and can take seconds,
    /// so a fixed 1.5 s from here could end before the photo was taken.
    private func beginX5Hold() {
        x5HoldTask?.cancel()
        x5HoldTask = nil
        x5HoldSteady = true
    }

    /// Ends "Hold still" after `seconds`, or at once if `seconds` <= 0.
    private func endX5Hold(after seconds: Double) {
        x5HoldTask?.cancel()
        guard seconds > 0 else {
            x5HoldTask = nil
            x5HoldSteady = false
            return
        }
        x5HoldTask = Task { @MainActor in
            try? await Task.sleep(for: .seconds(seconds))
            if !Task.isCancelled {
                x5HoldSteady = false
            }
        }
    }

    /// CameraInstance.capture's onCommand: takePicture for `scanIndex`
    /// goes out at `commandTs` (systemUptime). Ends "Hold still" 1.5 s
    /// later and starts the shot's motion window at the command, so the
    /// export's motion filter (COLMAPExporter.x5MaxMeanDps) measures the
    /// shot itself. Another camera's command for the same scan moves the
    /// end of the hold but keeps the first window. The 360 guide and the
    /// mini-map show the shot in flight from here until x5ShotEnded.
    private func x5CommandSent(scanIndex: Int, at commandTs: Double) {
        let now = ProcessInfo.processInfo.systemUptime
        endX5Hold(after: commandTs + 1.5 - now)
        guard x5MotionTasks[scanIndex] == nil else { return }
        x5MotionTasks[scanIndex] = Task { @MainActor [weak self] in
            await self?.recordMotionWindow(
                scanIndex: scanIndex,
                startTime: commandTs
            )
        }
        if let pose = trajectoryRecorder?.latestPose() {
            let position = FrameQualityEstimator.position(pose)
            x5ShotStarts[scanIndex] = (
                position: position, commandTs: commandTs)
            panoramaGuide?.shotSent(at: position)
        }
        markMapScan(scanIndex, .pending)
    }

    /// The motion window of `scanIndex`'s shot, once its 1.5 s have
    /// passed. Nil if takePicture never went out; "Hold still" then ends
    /// at once.
    private func finishX5Motion(
        scanIndex: Int
    ) async -> (peakDps: Double, meanDps: Double)? {
        guard let task = x5MotionTasks.removeValue(forKey: scanIndex)
        else {
            endX5Hold(after: 0)
            return nil
        }
        return await task.value
    }

    /// Tells the 360 guide and the mini-map how scan `scanIndex`'s 360
    /// shot ended. The shot was taken where the phone was at the shutter
    /// (the command plus COLMAPExporter.x5ShutterDelay). It's good when a
    /// photo came back and the phone turned slowly enough for the export
    /// to keep it (COLMAPExporter.x5MaxMeanDps). Without a takePicture
    /// there was no shot.
    private func x5ShotEnded(
        scanIndex: Int,
        results: [Insta360CaptureResult],
        motion: (peakDps: Double, meanDps: Double)?
    ) {
        guard let start = x5ShotStarts.removeValue(forKey: scanIndex)
        else {
            panoramaGuide?.shotFinished(nil)
            markMapScan(scanIndex, nil)
            return
        }
        let shutter = trajectoryRecorder?.interpolatePose(
            at: start.commandTs + COLMAPExporter.x5ShutterDelay)
        let position = shutter.map {
            FrameQualityEstimator.position($0)
        } ?? start.position
        let photo = results.contains { !$0.mediaIdentifier.isEmpty }
        let steady = (motion?.meanDps ?? .infinity)
            <= COLMAPExporter.x5MaxMeanDps
        panoramaGuide?.shotFinished(PanoramaGuide.Shot(
            position: position, good: photo && steady))
        let shot: MiniMapScan.Shot = photo
            ? (steady ? .good : .moved) : .failed
        markMapScan(scanIndex, shot)
    }

    private func markMapScan(_ scanIndex: Int, _ shot: MiniMapScan.Shot?) {
        guard mapScans.indices.contains(scanIndex) else { return }
        mapScans[scanIndex].shot = shot
    }

    private func recordMotionWindow(
        scanIndex: Int,
        startTime: TimeInterval
    ) async -> (peakDps: Double, meanDps: Double) {
        var peak: Double = 0
        var samples: [Double] = []
        let endTime = startTime + 1.5
        while ProcessInfo.processInfo.systemUptime < endTime {
            let rate = angularRateDps
            peak = max(peak, rate)
            samples.append(rate)
            try? await Task.sleep(for: .milliseconds(50))
        }
        let mean = samples.isEmpty
            ? 0
            : samples.reduce(0, +) / Double(samples.count)
        return (peakDps: peak, meanDps: mean)
    }

    private func logMessage(_ msg: String) {
        connectionLog.append(msg)
        if connectionLog.count > 100 {
            connectionLog.removeFirst(
                connectionLog.count - 100
            )
        }
        appendToCaptureLog(msg)
    }

    /// Keeps every status line in the session folder (capture_log.txt):
    /// the on-screen log holds only the last 100 lines and is cleared at
    /// the next session. Lines start with systemUptime, the clock of the
    /// command timestamps in pose.json.
    private func appendToCaptureLog(_ msg: String) {
        guard let dir = sessionDirectory else { return }
        let stamp = String(
            format: "%10.3f ",
            ProcessInfo.processInfo.systemUptime)
        guard let data = (stamp + msg + "\n").data(using: .utf8)
        else { return }
        let url = dir.appendingPathComponent("capture_log.txt")
        if let handle = try? FileHandle(forWritingTo: url) {
            defer { try? handle.close() }
            _ = try? handle.seekToEnd()
            try? handle.write(contentsOf: data)
        } else {
            try? data.write(to: url)
        }
    }

    private func updateFreeSpace() {
        let home = URL(fileURLWithPath: NSHomeDirectory())
        if let vals = try? home.resourceValues(
            forKeys: [.volumeAvailableCapacityForImportantUsageKey]
        ), let bytes = vals.volumeAvailableCapacityForImportantUsage {
            freeSpaceGB = Double(bytes) / 1_073_741_824
        }
    }

    private func startDiskSpaceMonitor() {
        updateFreeSpace()
        diskSpaceTimer = Timer.scheduledTimer(
            withTimeInterval: 5, repeats: true
        ) { [weak self] _ in
            DispatchQueue.main.async {
                self?.updateFreeSpace()
            }
        }
    }

    // MARK: - Per-camera toggles

    var enabledCameras: [CameraInstance] {
        connectedCamerasList.filter {
            !disabledCameraIds.contains($0.id)
        }
    }

    func isCameraEnabled(_ id: String) -> Bool {
        !disabledCameraIds.contains(id)
    }

    func toggleCamera(_ id: String) {
        if disabledCameraIds.contains(id) {
            disabledCameraIds.remove(id)
        } else {
            disabledCameraIds.insert(id)
        }
    }

    private func syncCamerasList() async {
        let cameras = await insta360Manager
            .connectedCamerasCopy()
        connectedCamerasList = cameras
    }

    func startSession() async {
        guard !isSessionActive, !isEndingSession else { return }

        showExportSheet = false
        exportError = nil
        lastCapturedThumbnail = nil
        trackingWarning = nil
        largeCorrectionCount = 0
        captureTiming = "[\(Self.buildTag)]"
        teardownStage = ""
        isInsta360Busy = false
        insta360CommandCount = 0
        lastScanPose = nil
        lastScanTime = -.infinity
        lastX5Pose = nil
        clearScanWait()
        x5ShotStarts = [:]
        mapScans = []
        miniMapCoverage = MiniMapCoverage()

        insta360Manager = Insta360CaptureManager()
        connectionLog = []
        connectedCamerasList = []
        disabledCameraIds = []
        insta360Manager.onLogMessage = { [weak self] msg in
            Task { @MainActor in
                self?.logMessage(msg)
            }
        }
        pipelineSink = insta360Manager.$isPipelineReady
            .receive(on: DispatchQueue.main)
            .sink { [weak self] ready in
                self?.isPipelineReady = ready
            }
        camerasSink = insta360Manager.$connectedCameras
            .receive(on: DispatchQueue.main)
            .sink { [weak self] cameras in
                self?.connectedCamerasList = cameras
                self?.connectedCameraCount = cameras.count
            }

        let sessionDir = SessionDirectory.create()
        dataRecorder = DataRecorder(sessionDirectory: sessionDir)
        sessionDirectory = sessionDir
        trajectoryRecorder = TrajectoryRecorder()
        
        // Initialize coverage tracking
        let coverage = CoverageMap()
        coverageMap = coverage
        lidarFrameRecorder = LiDARFrameRecorder(
            sessionDirectory: sessionDir, coverage: coverage)
        
        // Initialize panorama guide
        let guide = PanoramaGuide()
        panoramaGuide = guide
        guide.reset(coverage: coverage, trajectory: trajectoryRecorder)
        
        // Set coverage map on data recorder
        dataRecorder?.coverageMap = coverage

        arkitCapture.trajectoryRecorder = trajectoryRecorder
        arkitCapture.lidarFrameRecorder = lidarFrameRecorder
        arkitCapture.coverageMap = coverageMap
        // The iPhone exposure limit (Camera Settings) and what the
        // frames do with it.
        arkitCapture.onLog = { [weak self] line in
            Task { @MainActor in
                self?.logMessage(line)
            }
        }
        arkitCapture.start()

        let configuredCount = insta360Manager.cameraConfig.cameras.count
        if configuredCount > 0 {
            cameraStatus = "Connecting \(configuredCount) camera\(configuredCount == 1 ? "" : "s")…"
        } else {
            cameraStatus = "iPhone only"
        }

        isSessionActive = true
        isReadyToCapture = true
        scanCount = 0
        ScreenAwake.set(true, for: .capture)
        startDiskSpaceMonitor()

        setupDisconnectHandler()

        if configuredCount > 0 {
            let manager = insta360Manager
            let masks = maskManager
            connectTask = Task { [weak self] in
                await manager.discoverAndConnect()
                guard let self, self.isSessionActive else { return }
                let count = await manager.connectedCount()
                self.connectedCameraCount = count
                let cameras = await manager.connectedCamerasCopy()
                self.connectedCamerasList = cameras
                let syncInfo = await manager.clockOffsetSummary()
                let suffix = syncInfo.map { " (\($0))" } ?? ""
                if count == configuredCount {
                    self.cameraStatus = "\(count) camera\(count == 1 ? "" : "s") connected"
                        + suffix
                } else if count > 0 {
                    self.cameraStatus = "\(count)/\(configuredCount) cameras connected"
                        + suffix
                } else {
                    self.cameraStatus = "No cameras found"
                }
                masks.loadMasks(
                    for: cameras,
                    sessionDirectory: sessionDir
                )
            }
        }
    }


    func captureScan() async {
        guard isSessionActive, isReadyToCapture, !isEndingSession else { return }

        isReadyToCapture = false
        scanInProgress = true
        defer {
            isReadyToCapture = true
            scanInProgress = false
        }

        let fast = isAutoCapturing
        // Auto capture only starts scans with a sharp photo (autoScanDue).
        if !fast, let problem = await waitForSharpPhoto(),
           isSessionActive, !isEndingSession
        {
            logMessage("no sharp photo in \(Self.manualSharpWait) s"
                + " (\(problem)), taking the scan anyway")
        }
        guard isSessionActive, !isEndingSession else { return }

        let t0 = ContinuousClock.now

        guard let arkitFrame = arkitCapture.captureCurrentFrame() else {
            return
        }
        let quality = arkitCapture.frameQuality
        let frameAge = CACurrentMediaTime()
            - arkitFrame.timestamp
        let nearestTrajTs = trajectoryRecorder?
            .nearestTimestamp(to: arkitFrame.timestamp)

        let currentScan = scanCount
        scanCount += 1
        lastScanPose = arkitFrame.pose
        lastScanTime = ProcessInfo.processInfo.systemUptime
        mapScans.append(MiniMapScan(position: SIMD2(
            arkitFrame.pose.columns.3.x, arkitFrame.pose.columns.3.z)))

        let frameAgeMs = frameAge * 1000
        let trajDeltaMs: Double? = nearestTrajTs.map {
            (arkitFrame.timestamp - $0) * 1000
        }
        let trajDelta: String
        if let td = trajDeltaMs {
            trajDelta = String(
                format: "trajΔ=%.1fms", td
            )
        } else {
            trajDelta = "trajΔ=n/a"
        }
        // The live photo check at the shutter, and how long the scan
        // waited for it.
        var qualityTag = ""
        if let q = quality {
            qualityTag = q.blurPx.map {
                String(format: " blur=%.1fpx", $0)
            } ?? " blur=n/a"
            qualityTag += String(format: " turn=%.0f°/s", q.turnRateDps)
            if !q.trackingNormal {
                qualityTag += " tracking=limited"
            }
        }
        if let start = scanWaitStart {
            qualityTag += String(
                format: " waited=%.1fs",
                ProcessInfo.processInfo.systemUptime - start)
            scanWaitStart = nil
        }
        logMessage(
            String(
                format: "scan#%d age=%.1fms %@",
                currentScan,
                frameAgeMs,
                trajDelta
            ) + qualityTag
        )

        if !fast {
            captureFlash = true
        }
        let thumb = Self.makeThumbnail(
            from: arkitFrame.capturedImage
        )
        lastCapturedThumbnail = thumb
        thumbnailVersion += 1
        AudioServicesPlaySystemSound(1108)
        UIImpactFeedbackGenerator(style: .medium).impactOccurred()

        guard isSessionActive, !isEndingSession else { return }

        if fast {
            let activeCams = enabledCameras
            var sent360 = false
            let motionOk = smoothedAngularRateDps < Self.x5SteadyDps
            if !isInsta360Busy, !activeCams.isEmpty,
               isAutoCapturing, motionOk
            {
                isInsta360Busy = true
                insta360CommandCount += 1
                let cmdNum = insta360CommandCount
                sent360 = true
                lastX5Pose = arkitFrame.pose
                beginX5Hold()
                let manager = insta360Manager
                let scan = currentScan
                let cams = activeCams
                insta360BackgroundTask?.cancel()
                insta360BackgroundTask = Task { [weak self] in
                    // Busy until this shot has also downloaded, so the
                    // next shot cannot start a second download on the
                    // same camera while this one runs (they share one
                    // download continuation in CameraInstance).
                    defer { self?.isInsta360Busy = false }
                    let captureStart = ContinuousClock.now
                    let arkitTs = CACurrentMediaTime()
                    // 60 s, not 30: a reply that arrives after the
                    // timeout is dropped and its photo never downloaded.
                    // The longer wait leaves room for 120 MP X6 photos.
                    // The motion window starts when takePicture goes
                    // out (onCommand), not here before the preparation.
                    let captureResults = await manager
                        .captureWith(
                            cameras: cams,
                            arkitTimestamp: arkitTs,
                            scanIndex: scan,
                            timeout: 60,
                            onCommand: { [weak self] commandTs in
                                self?.x5CommandSent(
                                    scanIndex: scan,
                                    at: commandTs
                                )
                            }
                        )
                    let capComp = (ContinuousClock.now
                        - captureStart).components
                    let captureMs = Int(capComp.seconds) * 1000
                        + Int(
                            capComp.attoseconds
                                / 1_000_000_000_000_000
                        )
                    let motion = await self?.finishX5Motion(
                        scanIndex: scan
                    )
                    self?.x5ShotEnded(
                        scanIndex: scan,
                        results: captureResults,
                        motion: motion
                    )
                    self?.logMessage(String(
                        format: "360#%d scan#%d"
                            + " ack=%dms"
                            + " peak=%.1f°/s"
                            + " mean=%.1f°/s",
                        cmdNum, scan, captureMs,
                        motion?.peakDps ?? 0,
                        motion?.meanDps ?? 0
                    ))
                    self?.dataRecorder?
                        .updateInsta360Captures(
                            scanIndex: scan,
                            results: captureResults,
                            peakAngularRateDps:
                                motion?.peakDps,
                            meanAngularRateDps:
                                motion?.meanDps
                        )
                    guard let self,
                          let dir = self.sessionDirectory
                    else { return }
                    // No cancellation check here: once the shutter has
                    // fired, the photo should be downloaded.
                    let downloads =
                        await manager.downloadAllPending(
                            into: dir
                        )
                    if !downloads.isEmpty {
                        let fname = downloads.first?
                            .localURL.lastPathComponent
                            ?? ""
                        self.logMessage(
                            "[360] dl=\(downloads.count)"
                            + " \(fname)"
                        )
                        // A retried download can belong to an earlier
                        // scan, so record each under its own scan.
                        let byScan = Dictionary(
                            grouping: downloads,
                            by: \.scanIndex
                        )
                        for (s, dls) in byScan {
                            self.dataRecorder?
                                .updateExposureTimestamps(
                                    scanIndex: s,
                                    downloads: dls
                                )
                        }
                        await self.updateInstaPreview(
                            from: downloads
                        )
                    }
                }
            }

            guard isAutoCapturing, isSessionActive,
                  !isEndingSession else { return }

            dataRecorder?.saveScan(
                scanIndex: currentScan,
                arkitFrame: arkitFrame,
                insta360Results: [],
                frameAgeMs: frameAgeMs,
                trajectoryDeltaMs: trajDeltaMs
            )

            let t1 = ContinuousClock.now
            func ms(_ d: Duration) -> Int {
                let c = d.components
                return Int(c.seconds) * 1000
                    + Int(c.attoseconds / 1_000_000_000_000_000)
            }
            let i360tag = sent360
                ? " 360#\(insta360CommandCount)"
                : ""
            captureTiming = "[\(Self.buildTag)] #\(currentScan)"
                + " \(ms(t1 - t0))ms\(i360tag)"
        } else {
            let insta360Results: [Insta360CaptureResult]
            var manualMotion: (peakDps: Double, meanDps: Double)?
            let manualCams = enabledCameras
            if !manualCams.isEmpty {
                lastX5Pose = arkitFrame.pose
                if smoothedAngularRateDps >= 2.0 {
                    logMessage("waiting for steady…")
                    x5HoldSteady = true
                    let waitStart = ContinuousClock.now
                    while smoothedAngularRateDps >= 2.0 {
                        let elapsed = ContinuousClock.now
                            - waitStart
                        if elapsed > .seconds(2) { break }
                        try? await Task.sleep(
                            for: .milliseconds(50)
                        )
                    }
                    if smoothedAngularRateDps < 2.0 {
                        logMessage("steady — firing X5")
                    } else {
                        logMessage(String(
                            format: "timeout at %.0f°/s"
                                + " — firing X5",
                            smoothedAngularRateDps
                        ))
                    }
                }
                beginX5Hold()
                // 60 s, as in auto capture: the X6 can send the photo
                // URI in a push well after the takePicture reply, and a
                // push after the timeout is dropped. As in auto capture,
                // the motion window starts when takePicture goes out.
                insta360Results = await insta360Manager
                    .captureWith(
                        cameras: manualCams,
                        arkitTimestamp: arkitFrame.timestamp,
                        scanIndex: currentScan,
                        timeout: 60,
                        onCommand: { [weak self] commandTs in
                            self?.x5CommandSent(
                                scanIndex: currentScan,
                                at: commandTs
                            )
                        }
                    )
                let shotMotion = await finishX5Motion(
                    scanIndex: currentScan
                )
                x5ShotEnded(
                    scanIndex: currentScan,
                    results: insta360Results,
                    motion: shotMotion
                )
                let motion = shotMotion ?? (peakDps: 0, meanDps: 0)
                manualMotion = motion
                logMessage(String(
                    format: "X5 scan#%d"
                        + " peak=%.1f°/s"
                        + " mean=%.1f°/s",
                    currentScan,
                    motion.peakDps,
                    motion.meanDps
                ))
            } else {
                insta360Results = []
            }

            dataRecorder?.saveScan(
                scanIndex: currentScan,
                arkitFrame: arkitFrame,
                insta360Results: insta360Results,
                frameAgeMs: frameAgeMs,
                trajectoryDeltaMs: trajDeltaMs
            )
            // updateInsta360Captures edits pose.json, so it has to run
            // after saveScan writes the file. Called before, it found
            // no file and the shot's motion values were lost.
            if let m = manualMotion {
                dataRecorder?.updateInsta360Captures(
                    scanIndex: currentScan,
                    results: insta360Results,
                    peakAngularRateDps: m.peakDps,
                    meanAngularRateDps: m.meanDps
                )
            }

            let t1 = ContinuousClock.now
            func ms(_ d: Duration) -> Int {
                let c = d.components
                return Int(c.seconds) * 1000
                    + Int(c.attoseconds / 1_000_000_000_000_000)
            }
            captureTiming = "[\(Self.buildTag)] #\(currentScan)"
                + " \(ms(t1 - t0))ms"

            guard isSessionActive, !isEndingSession else { return }

            if !insta360Results.isEmpty, let dir = sessionDirectory {
                let downloads = await insta360Manager.downloadAllPending(
                    into: dir
                )
                // Record each shot's EXIF time, as the auto path does.
                let byScan = Dictionary(
                    grouping: downloads, by: \.scanIndex)
                for (s, dls) in byScan {
                    dataRecorder?.updateExposureTimestamps(
                        scanIndex: s, downloads: dls)
                }
                await updateInstaPreview(from: downloads)
            }
        }
    }

    private func updateInstaPreview(
        from downloads: [Insta360DownloadResult]
    ) async {
        guard let first = downloads.first else {
            if !downloads.isEmpty {
                print("[Capture] Insta360 download:"
                    + " \(downloads.count) files")
            }
            return
        }
        let url = first.localURL
        let preview = await Task.detached(
            priority: .userInitiated
        ) { () -> UIImage? in
            guard let data = try? Data(contentsOf: url),
                  let img = UIImage(data: data)
            else { return nil }
            let maxW = 1024.0
            if img.size.width > maxW {
                let scale = maxW / img.size.width
                let sz = CGSize(
                    width: maxW,
                    height: img.size.height * scale
                )
                let renderer = UIGraphicsImageRenderer(
                    size: sz
                )
                return renderer.image { _ in
                    img.draw(
                        in: CGRect(origin: .zero, size: sz)
                    )
                }
            }
            return img
        }.value
        guard let preview else { return }
        self.lastInstaERP = preview
        self.thumbnailVersion += 1
    }

    private var autoCaptureTask: Task<Void, Never>?
    private var insta360BackgroundTask: Task<Void, Never>?

    /// Auto capture takes a scan once the phone has moved this far or
    /// turned this much since the last scan, at least autoScanMinInterval
    /// after it, and only with a sharp photo (FrameQuality.problem nil).
    /// Replayed on the walks of sessions 2026-12-03 and 2026-12-01 (these
    /// rules, the 360 camera busy 11.5 s per shot), this took 132 and 99
    /// scans, 5 and 0 of them over the export's 5 px blur limit, and 22
    /// and 13 360 shots (the sessions had 19 and 14). The 2.5 s timer it
    /// replaces took 114 and 126 scans, of which the limit kept 68 and 84.
    /// A due scan waited 0.6-0.7 s (median; 90% within 3 s) for a sharp
    /// photo.
    private static let autoScanMoveM: Float = 0.25
    private static let autoScanTurnDeg: Float = 15
    private static let autoScanMinInterval: TimeInterval = 1.0
    /// A scan is also due for the 360 camera when it's free, the rig is
    /// steady (x5SteadyDps), and the rig has moved or turned this much
    /// since the last 360 shot. The movement trigger alone fires while the
    /// rig moves, when the camera doesn't fire, so 360 shots would be
    /// rare.
    private static let autoX5MoveM: Float = 0.3
    private static let autoX5TurnDeg: Float = 30
    /// The 360 camera fires on an auto scan when the smoothed turn rate is
    /// under this.
    private static let x5SteadyDps = 2.0
    /// The manual shutter waits this long for a sharp photo, then takes
    /// the scan anyway.
    private static let manualSharpWait: TimeInterval = 1.5
    /// Auto capture tells the user (scanWait) once a due scan has waited
    /// this long. Shown at once, the warning would be on for about two
    /// thirds of a walk (63% and 71% in the replays); most waits end
    /// within a second, and from 1 s it was on for 12%.
    private static let scanWaitNotice: TimeInterval = 1.0
    private var isInsta360Busy = false
    /// True while captureScan() runs, so teardown can wait for it.
    private var scanInProgress = false
    private var insta360CommandCount = 0

    /// Takes scans while auto capture is on: checks every 50 ms whether
    /// one is due (autoScanDue).
    func startAutoCapture() {
        guard isSessionActive, !isAutoCapturing else { return }
        isAutoCapturing = true
        autoCaptureTask = Task {
            while isAutoCapturing && isSessionActive && !isEndingSession {
                if autoScanDue() {
                    await captureScan()
                }
                try? await Task.sleep(for: .milliseconds(50))
            }
            clearScanWait()
            isAutoCapturing = false
        }
    }

    /// Auto capture: whether to take a scan now. A scan is due once the
    /// phone has moved autoScanMoveM or turned autoScanTurnDeg since the
    /// last one, or for the 360 camera (autoX5MoveM). It waits until
    /// autoScanMinInterval after the last scan and for a sharp photo;
    /// after scanWaitNotice, scanWait says why it waits.
    private func autoScanDue() -> Bool {
        let now = ProcessInfo.processInfo.systemUptime
        guard isReadyToCapture, !isEndingSession,
              now - lastScanTime >= Self.autoScanMinInterval,
              let pose = trajectoryRecorder?.latestPose()
        else {
            clearScanWait()
            return false
        }
        let due = lastScanPose.map {
            Self.hasMoved(
                from: $0, to: pose,
                metres: Self.autoScanMoveM, degrees: Self.autoScanTurnDeg)
        } ?? true
        let x5Moved = lastX5Pose.map {
            Self.hasMoved(
                from: $0, to: pose,
                metres: Self.autoX5MoveM, degrees: Self.autoX5TurnDeg)
        } ?? true
        let x5Ready = !isInsta360Busy && !enabledCameras.isEmpty
            && smoothedAngularRateDps < Self.x5SteadyDps
        let x5Due = x5Ready && x5Moved
        guard due || x5Due else {
            clearScanWait()
            return false
        }
        if let problem = currentScanWait() {
            let start = scanWaitStart ?? now
            scanWaitStart = start
            if now - start >= Self.scanWaitNotice {
                publishScanWait(problem)
            }
            return false
        }
        publishScanWait(nil)
        return true
    }

    /// Manual shutter: waits up to manualSharpWait for a sharp photo.
    /// Returns why the photo still isn't sharp if the time ran out.
    private func waitForSharpPhoto() async -> FrameQuality.Problem? {
        let start = ProcessInfo.processInfo.systemUptime
        var problem = currentScanWait()
        while let p = problem, isSessionActive, !isEndingSession,
              ProcessInfo.processInfo.systemUptime - start
                < Self.manualSharpWait
        {
            if scanWaitStart == nil {
                scanWaitStart = start
            }
            publishScanWait(p)
            try? await Task.sleep(for: .milliseconds(20))
            problem = currentScanWait()
        }
        publishScanWait(nil)
        return problem
    }

    /// Why a photo taken now wouldn't be sharp (FrameQuality.problem), nil
    /// if it would be. No frame for 0.5 s counts as lost tracking.
    private func currentScanWait() -> FrameQuality.Problem? {
        guard let q = arkitCapture.frameQuality,
              ProcessInfo.processInfo.systemUptime - q.timestamp < 0.5
        else { return .tracking }
        return q.problem
    }

    private func publishScanWait(_ problem: FrameQuality.Problem?) {
        if scanWait != problem {
            scanWait = problem
        }
    }

    /// No scan waits any more.
    private func clearScanWait() {
        scanWaitStart = nil
        publishScanWait(nil)
    }

    /// The phone moved at least `metres` or turned at least `degrees`
    /// from pose a to pose b.
    private static func hasMoved(
        from a: simd_float4x4, to b: simd_float4x4,
        metres: Float, degrees: Float
    ) -> Bool {
        let moved = simd_distance(
            FrameQualityEstimator.position(a),
            FrameQualityEstimator.position(b))
        let turned = FrameQualityEstimator.rotationAngle(from: a, to: b)
        return moved >= metres || turned * 180 / Float.pi >= degrees
    }

    func stopAutoCapture() async {
        logMessage(
            "STOP: \(insta360CommandCount) cmds"
            + " / \(scanCount) scans"
        )
        isAutoCapturing = false

        let task = autoCaptureTask
        autoCaptureTask = nil
        task?.cancel()
        _ = await task?.value

        // Let an X5 shot that is already in flight finish and download.
        // Cancelling it made attemptTakePicture ignore the camera's
        // reply, so the session's last shot was never queued or
        // downloaded. Its capture and download have their own timeouts.
        let bgTask = insta360BackgroundTask
        insta360BackgroundTask = nil
        if bgTask != nil {
            logMessage("STOP: waiting for the last X5 shot")
        }
        _ = await bgTask?.value

        // A manual scan can also be waiting for the X5's reply;
        // clearCaptureState() below would drop it. Wait up to 40 s.
        var waits = 0
        while scanInProgress, waits < 400 {
            try? await Task.sleep(for: .milliseconds(100))
            waits += 1
        }

        await insta360Manager.clearCaptureState()
        logMessage("STOP: task done")
    }

    private static let buildTag = "12x"

    func endSession() async {
        guard isSessionActive, !isEndingSession else { return }
        isEndingSession = true
        isReadyToCapture = false
        diskSpaceTimer?.invalidate()
        diskSpaceTimer = nil
        // False for a session without a saved scan (ended before the first
        // scan, or a calibration run from the home screen): it has nothing
        // to export, so its folder is deleted and the export sheet stays
        // closed.
        var keepSession = true

        defer {
            teardownStage = "done"
            isEndingSession = false
            isSessionActive = false
            showExportSheet = keepSession
            ScreenAwake.set(false, for: .capture)
        }

        teardownStage = "1-stopAuto"
        await stopAutoCapture()
        connectTask?.cancel()
        connectTask = nil
        insta360Manager.onCameraDisconnected = nil

        teardownStage = "2-stopARKit"
        arkitCapture.stop()

        let dir = sessionDirectory
        // Scans are saved before captureScan returns, and stopAutoCapture
        // has waited for the last one.
        keepSession = dir.map { SessionDirectory.scanCount(of: $0) > 0 }
            ?? false

        teardownStage = "3-downloading"
        if let dir, keepSession {
            insta360Manager.saveClockOffsets(
                to: dir, phase: "start"
            )
            var downloads =
                await insta360Manager.downloadAllPending(
                    into: dir
                )
            // Failed downloads are put back in the queue. The camera
            // may still be saving the last shot, so wait and retry once.
            if await insta360Manager.pendingDownloadCount() > 0 {
                logMessage("retrying X5 downloads")
                try? await Task.sleep(for: .seconds(3))
                downloads += await insta360Manager
                    .downloadAllPending(into: dir)
            }
            let byScan = Dictionary(
                grouping: downloads,
                by: \.scanIndex
            )
            for (scan, dls) in byScan {
                dataRecorder?.updateExposureTimestamps(
                    scanIndex: scan,
                    downloads: dls
                )
            }
            await dataRecorder?.saveDownloadedMedia(
                downloads
            )
        }

        teardownStage = "4-disconnect"
        await insta360Manager.disconnect()
        connectedCameraCount = 0
        connectedCamerasList = []

        teardownStage = "5-trajectory"
        // Always: after finish() no LiDAR frame is written, so nothing
        // re-creates a deleted folder.
        lidarFrameRecorder?.finish()
        if keepSession {
            if let coverage = coverageMap {
                // Waits for the depth maps still queued, so the summary
                // and the export screen's ceiling line see all of them.
                let scans = mapScans.map(\.position)
                let ceiling = await Task.detached(priority: .utility) {
                    CeilingCoverage(
                        coverage.finishedSnapshot(), scans: scans)?.summary
                }.value
                appendToCaptureLog(coverage.summary())
                appendToCaptureLog(CeilingCoverage.logLine(ceiling))
                if let dir {
                    CeilingCoverage.save(ceiling, in: dir)
                }
            }
            if let lidar = lidarFrameRecorder {
                appendToCaptureLog(lidar.summary())
            }
            await dataRecorder?.saveTrajectory(
                trajectoryRecorder?.export()
            )
            // For the session list.
            if let dir {
                await Task.detached(priority: .utility) {
                    _ = SessionDirectory.makeThumbnail(of: dir)
                }.value
            }
        }

        teardownStage = "6-export"
        lastInstaERP = nil
        lastCapturedThumbnail = nil
        depthOverlayImage = nil
        calibCheckImage = nil
        connectionLog = []
        connectedCamerasList = []
        trajectoryRecorder = nil
        coverageMap?.reset()
        coverageMap = nil
        lidarFrameRecorder = nil
        panoramaGuide?.setActive(false)
        panoramaGuide = nil
        showCoverage = false
        showPanoramaGuide = false
        mapScans = []
        x5ShotStarts = [:]

        guard keepSession else {
            if let dir {
                SessionDirectory.delete(dir)
            }
            // Also stops capture_log.txt lines going to the deleted folder.
            sessionDirectory = nil
            dataRecorder = nil
            return
        }

        let scans: [ScanExportData]
        let config = insta360Manager.cameraConfig
        if let dir, let recorder = dataRecorder {
            scans = recorder.buildExportData(
                sessionDirectory: dir
            )
        } else {
            scans = []
        }
        dataRecorder = nil

        guard dir != nil, !scans.isEmpty else { return }
    }

    // MARK: - Visualization toggles

    func toggleDepthOverlay() {
        showDepthOverlay.toggle()
        arkitCapture.showDepthOverlay = showDepthOverlay
    }

    func toggleMesh() {
        showMesh.toggle()
        arkitCapture.showMesh = showMesh
    }

    func toggleCoverage() {
        showCoverage.toggle()
        if showCoverage {
            // Coverage and guide are mutually exclusive
            if showPanoramaGuide {
                showPanoramaGuide = false
                panoramaGuide?.setActive(false)
            }
            if let coverage = coverageMap {
                logMessage(coverage.summary())
            }
        }
    }

    func togglePanoramaGuide() {
        showPanoramaGuide.toggle()
        if showPanoramaGuide {
            showCoverage = false
        }
        panoramaGuide?.setActive(showPanoramaGuide && isSessionActive)
    }

    /// Get the current panorama guide hint for the overlay.
    func panoramaHint() -> PanoramaHint? {
        guard showPanoramaGuide, let guide = panoramaGuide else { return nil }
        let snap = guide.snapshot()
        let phone = arkitCapture.session?.currentFrame?.camera.transform
        return PanoramaGuide.hint(for: snap, phone: phone)
    }

    // MARK: - Mini-map

    /// The session's ceiling LiDAR now (CeilingCoverage), for the check
    /// of the End button. Nil without a ceiling layer.
    func ceilingSummary() async -> CeilingCoverage.Summary? {
        guard isSessionActive, let coverage = coverageMap else { return nil }
        let snapshot = coverage.snapshot()
        let scans = mapScans.map(\.position)
        return await Task.detached(priority: .userInitiated) {
            CeilingCoverage(snapshot, scans: scans)?.summary
        }.value
    }

    /// What the mini-map draws now (MiniMapPanel and MiniMapSheet ask
    /// twice a second).
    func miniMapModel() -> MiniMapModel {
        var model = MiniMapModel()
        guard isSessionActive, let trajectory = trajectoryRecorder else {
            return model
        }
        // Every 6th pose (10 a second), points at least 5 cm apart.
        for p in trajectory.positions(every: 6) {
            let q = SIMD2<Float>(p.x, p.z)
            if let last = model.path.last, simd_distance(last, q) < 0.05 {
                continue
            }
            model.path.append(q)
        }
        model.scans = mapScans
        if let pose = trajectory.latestPose() {
            model.phone = SIMD2(pose.columns.3.x, pose.columns.3.z)
            // Where the camera looks (its -z), seen from above.
            let ahead = SIMD2<Float>(-pose.columns.2.x, -pose.columns.2.z)
            if simd_length(ahead) > 0.1 {
                model.heading = simd_normalize(ahead)
            }
        }
        model.coverage = miniMapCoverage.layer(
            of: coverageMap, scans: mapScans.map(\.position))
        if showPanoramaGuide {
            model.target = panoramaGuide?.snapshot().target?.center
        }
        return model
    }

    func dismissCalibCheck() {
        showCalibCheck = false
        calibCheckImage = nil
    }

    func quickCalibrationCheck() async {
        guard !isCheckingCalib else { return }
        isCheckingCalib = true
        defer { isCheckingCalib = false }

        AudioServicesPlaySystemSound(1108)
        // Snapshot the ARKit frame at shutter time so
        // the depth overlay matches the 360° capture,
        // not the user's position seconds later after
        // download + stitch complete.
        let shutterFrame = arkitCapture.session?
            .currentFrame
        let captured = await triggerInsta360Capture()
        var erpImage: UIImage?
        if captured,
           let raw = await downloadLastInsta360Image()
        {
            if DualFisheyeStitcher.isDualFisheye(raw) {
                let src = raw
                let camModel = await insta360Manager
                    .connectedCamerasCopy().first?.model ?? ""
                let roll = DualFisheyeStitcher
                    .rollCorrection(forModel: camModel)
                let srcURL = lastInsta360ImageURL
                erpImage = await Task.detached(
                    priority: .userInitiated
                ) {
                    DualFisheyeStitcher.stitch(
                        src, outputWidth: 2048,
                        rollDeg: roll,
                        calibration: srcURL.flatMap {
                            InstaLensCalibration.load(url: $0)
                        }
                    )
                }.value
            } else {
                erpImage = raw
            }
        }

        guard let erp = erpImage else {
            print(
                "[CalibCheck] no ERP image available"
            )
            return
        }

        guard let frame = shutterFrame else { return }

        let depthMap = frame.sceneDepth?.depthMap
            ?? frame.smoothedSceneDepth?.depthMap
        guard let dm = depthMap else { return }
        CVPixelBufferLockBaseAddress(dm, .readOnly)
        defer {
            CVPixelBufferUnlockBaseAddress(
                dm, .readOnly
            )
        }
        let depthW = CVPixelBufferGetWidth(dm)
        let depthH = CVPixelBufferGetHeight(dm)
        guard let base = CVPixelBufferGetBaseAddress(
            dm
        ) else { return }
        let floats = base.assumingMemoryBound(
            to: Float32.self
        )
        let depthArr: [Float] = Array(
            UnsafeBufferPointer(
                start: floats,
                count: depthW * depthH
            )
        )

        let bufW = CVPixelBufferGetWidth(
            frame.capturedImage
        )
        let bufH = CVPixelBufferGetHeight(
            frame.capturedImage
        )

        let config = MultiCameraConfig
            .loadFromDeviceOrBundle()
        let connectedId = await insta360Manager
            .connectedCamerasCopy().first?.id
        guard let camCfg = config.cameras
            .first(where: {
                $0.id == connectedId
            }) ?? config.cameras
            .first(where: { $0.enabled })
        else { return }

        let resW = Int(
            frame.camera.imageResolution.width
        )
        let resH = Int(
            frame.camera.imageResolution.height
        )

        let calibFrame = CalibrationFrame(
            depth: depthArr,
            depthW: depthW, depthH: depthH,
            intrinsics: frame.camera.intrinsics,
            imageW: bufW, imageH: bufH,
            imageResW: resW, imageResH: resH,
            erpImage: erp,
            iphoneImage: nil
        )

        let overlay = CalibrationOverlayRenderer
            .render(
                frame: calibFrame,
                extrinsic: camCfg.extrinsic
            )

        calibCheckImage = overlay?.depthOnErp
            ?? overlay?.erpSlice
        showCalibCheck = overlay != nil
    }

    // MARK: - Calibration capture

    func prepareInsta360ForCapture() async -> Bool {
        if let task = insta360BackgroundTask {
            task.cancel()
            _ = await task.value
            insta360BackgroundTask = nil
        }

        if let task = connectTask {
            _ = await task.value
        }

        var count = await insta360Manager.connectedCount()
        await syncCamerasList()
        logMessage(
            "[Calib] prepare: count=\(count)"
        )

        if count == 0 {
            logMessage(
                "[Calib] no cameras — reconnecting"
            )
            await insta360Manager.discoverAndConnect()
            count = await insta360Manager
                .connectedCount()
            await syncCamerasList()
        }
        guard count > 0 else { return false }

        await insta360Manager.prepareCameras()
        logMessage("[Calib] cameras ready")
        return true
    }

    func fireInsta360Capture() async -> Bool {
        let results = await insta360Manager.captureAll(
            arkitTimestamp: CACurrentMediaTime(),
            scanIndex: -1,
            timeout: 150,
            skipPreChecks: true
        )
        logMessage(
            "[Calib] results=\(results.count)"
            + " ids=\(results.map(\.mediaIdentifier))"
        )
        return results.contains(where: {
            !$0.mediaIdentifier.isEmpty
        })
    }

    func triggerInsta360Capture() async -> Bool {
        let ready = await prepareInsta360ForCapture()
        guard ready else { return false }
        return await fireInsta360Capture()
    }

    func downloadLastInsta360Image() async -> UIImage? {
        guard let dir = sessionDirectory else {
            print("[Insta360] download skipped — no session directory")
            return nil
        }
        let downloads = await insta360Manager.downloadAllPending(
            into: dir
        )
        guard let first = downloads.first,
              let data = try? Data(contentsOf: first.localURL),
              let img = UIImage(data: data)
        else {
            print("[Insta360] download failed or timed out")
            return nil
        }
        lastInsta360ImageURL = first.localURL
        let maxW = 1024.0
        if img.size.width > maxW {
            let scale = maxW / img.size.width
            let sz = CGSize(
                width: maxW,
                height: img.size.height * scale
            )
            let renderer = UIGraphicsImageRenderer(
                size: sz
            )
            let thumb = renderer.image { _ in
                img.draw(
                    in: CGRect(origin: .zero, size: sz)
                )
            }
            lastInstaERP = thumb
            return thumb
        }
        lastInstaERP = img
        return img
    }

    // MARK: - Insta360 retry

    func retryInsta360Connection() {
        let configuredCount = insta360Manager.cameraConfig.cameras.count
        guard configuredCount > 0 else { return }
        cameraStatus = "Retrying \(configuredCount) camera\(configuredCount == 1 ? "" : "s")…"
        logMessage("--- Retry started ---")

        let manager = insta360Manager
        Task { [weak self] in
            await manager.retryConnection()
            guard let self else { return }
            let count = await manager.connectedCount()
            let total = configuredCount
            self.connectedCameraCount = count
            await self.syncCamerasList()
            let syncInfo = await manager.clockOffsetSummary()
            let suffix = syncInfo.map { " (\($0))" } ?? ""
            if count == total {
                self.cameraStatus = "\(count) camera\(count == 1 ? "" : "s") connected"
                    + suffix
            } else if count > 0 {
                self.cameraStatus = "\(count)/\(total) cameras connected"
                    + suffix
            } else {
                self.cameraStatus = "No cameras found"
            }
        }
    }

    private func setupDisconnectHandler() {
        insta360Manager.onCameraDisconnected = { [weak self] cameraId in
            Task { @MainActor in
                guard let self, self.isSessionActive else { return }
                let count = await self.insta360Manager.connectedCount()
                let total = self.insta360Manager.cameraConfig.cameras.count
                self.connectedCameraCount = count
                await self.syncCamerasList()
                if count == 0 {
                    self.cameraStatus = "Camera disconnected"
                } else {
                    self.cameraStatus = "\(count)/\(total) cameras"
                }
            }
        }
    }

    private nonisolated static let thumbContext = CIContext()

    nonisolated static func makeThumbnail(
        from buffer: CVPixelBuffer
    ) -> UIImage? {
        autoreleasepool {
            let ciImage = CIImage(cvPixelBuffer: buffer)
            guard ciImage.extent.width > 0 else {
                return nil
            }
            let scale = 160.0 / ciImage.extent.width
            let scaled = ciImage.transformed(
                by: CGAffineTransform(scaleX: scale, y: scale)
            )
            guard let cgImage = thumbContext.createCGImage(
                scaled, from: scaled.extent
            ) else {
                return nil
            }
            return UIImage(
                cgImage: cgImage, scale: 1.0, orientation: .right
            )
        }
    }
}

/// Keeps the screen on (no auto-lock) while a session captures or an
/// export runs. A locked phone stops the capture screen, and iOS suspends
/// a locked app's export or ends it for its memory.
@MainActor
enum ScreenAwake {
    enum Reason: Hashable {
        case capture
        case export
        /// Share Session's zip.
        case zip
    }

    private static var reasons: Set<Reason> = []

    static func set(_ on: Bool, for reason: Reason) {
        if on {
            reasons.insert(reason)
        } else {
            reasons.remove(reason)
        }
        UIApplication.shared.isIdleTimerDisabled = !reasons.isEmpty
    }
}
