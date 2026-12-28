import Foundation
import ImageIO
import simd

/// A saved session's coloured point cloud and coverage footprint, for the
/// session viewer (SessionViewerView). Made by SessionPreviewBuilder from
/// the session's own files, so it works before an export.
struct SessionPreview: @unchecked Sendable {
    struct Cloud {
        let count: Int
        /// count × 3 Float32, ARKit world coordinates (y up).
        let positions: Data
        /// count × 3 Float32 RGB, 0-1.
        let colors: Data
        /// Edge of the cubes the depth was merged in, metres.
        let cubeSize: Float
        /// The middle 96 % of the points on each axis, for framing the
        /// view.
        let lo: SIMD3<Float>
        let hi: SIMD3<Float>
    }

    let cloud: Cloud
    /// The capture screen's map of the session, without the phone.
    let map: MiniMapModel
    let scans: Int
    let blurryScans: Int
    let lidarFrames: Int
    /// Scans with a 360 photo.
    let shots: Int
    /// Floor plan area under the coverage, m² (10 cm columns), and the
    /// part of it the map draws green (mostly cells in the export).
    let area: Float
    let sharpArea: Float
    /// The room's ceiling LiDAR (CeilingCoverage), nil without a ceiling
    /// layer.
    let ceiling: CeilingCoverage.Summary?
}

/// Builds a SessionPreview:
/// - the scans (raw/iphone/scan_NNN): depth.bin and confidence.bin,
///   coloured from rgb.jpg as the export colours points3D
///   (COLMAPExporter.sampleColor);
/// - the LiDAR frames (raw/lidar_frames), coloured from their own small
///   image;
/// - raw/trajectory.json for the path.
/// Depth pixels are taken as for points3D (COLMAPExporter.unprojectDepth):
/// every 2nd, high confidence, 0.1-5 m, no depth edge, through the
/// pixel's centre. They are merged in 2 cm cubes, larger when a session
/// has more than maxPoints of them. The footprint is CoverageMap,
/// MiniMapCoverage and CeilingCoverage, the capture screen's map, fed the
/// same files.
///
/// 2026-12-05_18-07-43 (337 scans, 961 LiDAR frames) gave 1.24 million
/// 2 cm cubes, so 692,000 points in 2.5 cm cubes, and a 9 MB file. The
/// result is saved in the session folder as .preview.bin,
/// a hidden file that Share Session and USB copies leave out, and used
/// again while the session's scans, LiDAR frames and 360 photos stay the
/// same.
enum SessionPreviewBuilder {
    static let cubeSize: Float = 0.02
    /// The viewer draws at most this many points; with more cubes they
    /// are merged into larger ones.
    static let maxPoints = 1_000_000
    /// Cubes kept while reading (about 70 bytes each): beyond this the
    /// cubes grow by 1 cm.
    static let maxCubes = 2_000_000
    static let depthStep = 2
    static let minDepth: Float = 0.1
    static let maxDepth: Float = 5.0
    static let fileName = ".preview.bin"
    /// 2: the cells have their height (for CeilingCoverage).
    static let version = 2

    /// The session's preview: the saved one if the session hasn't
    /// changed since, else built and saved. `progress` gets the fraction
    /// done and what is being read. Nil if the session has no readable
    /// scans or LiDAR frames. Reads files: call it off the main thread.
    static func preview(
        of session: URL,
        progress: (Double, String) -> Void
    ) -> SessionPreview? {
        let stamp = fingerprint(session)
        let url = session.appendingPathComponent(fileName)
        if let saved = read(url, fingerprint: stamp) {
            return makePreview(saved)
        }
        guard let built = build(
            session, fingerprint: stamp, progress: progress)
        else { return nil }
        progress(1, "Saving…")
        write(built, to: url)
        return makePreview(built)
    }

    // MARK: - Contents (what .preview.bin holds)

    private struct Header: Codable {
        var version: Int
        var fingerprint: String
        var count: Int
        var cubeSize: Float
        var lo: [Float]
        var hi: [Float]
        var cells: Int
        /// x, z pairs.
        var path: [Float]
        /// x, z pairs, one per scan.
        var scanPositions: [Float]
        /// Per scan: 0 no 360 shot, 1 good, 2 moved, 3 no photo.
        var shots: [Int]
        var scans: Int
        var blurryScans: Int
        var lidarFrames: Int
    }

    private struct Contents {
        var header: Header
        /// count × 3 Float32.
        var positions: Data
        /// count × 3 RGB.
        var colours: [UInt8]
        /// CoverageMap cells: x, y, z, and 1 for a sharp cell (in the
        /// export).
        var cellXYZ: [Float]
        var cellSharp: [UInt8]
    }

    // MARK: - Build

    private struct SavedScan {
        let directory: URL
        let camera: CoverageMap.DepthCamera
        let position: SIMD2<Float>
        let shot: Int
    }

    /// Reports at most every 1 %.
    private struct Throttle {
        var last = -1.0
        mutating func due(_ fraction: Double) -> Bool {
            guard fraction - last >= 0.01 else { return false }
            last = fraction
            return true
        }
    }

    private static func build(
        _ session: URL, fingerprint: String,
        progress: (Double, String) -> Void
    ) -> Contents? {
        progress(0, "Reading the scans…")
        let scans = savedScans(session)
        let frames = frameRecords(session)
        guard !scans.isEmpty || !frames.isEmpty else { return nil }
        let total = Double(scans.count + frames.count + 1)
        var throttle = Throttle()
        let coverage = CoverageMap()
        var grid = PreviewCubeGrid(size: cubeSize)

        for (i, scan) in scans.enumerated() {
            autoreleasepool {
                coverage.addSavedScan(
                    directory: scan.directory, camera: scan.camera)
                addScanPoints(scan, into: &grid)
            }
            // The map reads the scans on its own queue: keep it close.
            if i % 8 == 7 { coverage.waitUntilIdle() }
            grid = limited(grid)
            let f = Double(i + 1) / total
            if throttle.due(f) {
                progress(f, "Scans: \(i + 1) of \(scans.count)")
            }
        }

        let dataURL = session
            .appendingPathComponent(LiDARFrameRecorder.folder)
            .appendingPathComponent(LiDARFrameRecorder.dataFile)
        var framesRead = 0
        if !frames.isEmpty,
           let handle = try? FileHandle(forReadingFrom: dataURL)
        {
            defer { try? handle.close() }
            for (i, record) in frames.enumerated() {
                autoreleasepool {
                    guard let frame = readFrame(record, from: handle)
                    else { return }
                    framesRead += 1
                    coverage.addLiDARFrame(
                        depth: frame.depth, confidence: frame.confidence,
                        camera: frame.camera)
                    addFramePoints(frame, into: &grid)
                }
                if i % 8 == 7 { coverage.waitUntilIdle() }
                grid = limited(grid)
                let f = Double(scans.count + i + 1) / total
                if throttle.due(f) {
                    progress(f, "LiDAR frames: \(i + 1) of \(frames.count)")
                }
            }
        }

        progress(Double(scans.count + frames.count) / total,
                 "Merging the points…")
        // 2026-12-05_18-07-43: 1.24 million 2 cm cubes, 692,000 at 2.5 cm.
        while grid.count > maxPoints, grid.size < 0.2 {
            grid = grid.coarser(grid.size + 0.005)
        }
        let points = grid.points()
        let bounds = middleBounds(points.positions)

        let snapshot = coverage.finishedSnapshot()
        let stats = coverage.currentStats()
        let cells = topView(snapshot)

        var colours = [UInt8](repeating: 0, count: 3 * points.colours.count)
        for (i, c) in points.colours.enumerated() {
            let b: SIMD3<Float> = simd_clamp(
                c, SIMD3<Float>(repeating: 0), SIMD3<Float>(repeating: 1))
            colours[3 * i] = UInt8((b.x * 255).rounded())
            colours[3 * i + 1] = UInt8((b.y * 255).rounded())
            colours[3 * i + 2] = UInt8((b.z * 255).rounded())
        }
        var flat = [Float]()
        flat.reserveCapacity(3 * points.positions.count)
        for p in points.positions {
            flat.append(p.x)
            flat.append(p.y)
            flat.append(p.z)
        }

        var scanXZ: [Float] = []
        for s in scans {
            scanXZ.append(s.position.x)
            scanXZ.append(s.position.y)
        }
        let header = Header(
            version: version, fingerprint: fingerprint,
            count: points.positions.count, cubeSize: grid.size,
            lo: [bounds.lo.x, bounds.lo.y, bounds.lo.z],
            hi: [bounds.hi.x, bounds.hi.y, bounds.hi.z],
            cells: cells.sharp.count,
            path: path(session),
            scanPositions: scanXZ,
            shots: scans.map(\.shot),
            scans: scans.count,
            blurryScans: stats.blurryScans,
            lidarFrames: framesRead)
        return Contents(
            header: header,
            positions: flat.withUnsafeBufferPointer { Data(buffer: $0) },
            colours: colours,
            cellXYZ: cells.xyz, cellSharp: cells.sharp)
    }

    /// Merges into 1 cm larger cubes when the grid holds too many.
    private static func limited(_ grid: PreviewCubeGrid) -> PreviewCubeGrid {
        grid.count > maxCubes ? grid.coarser(grid.size + 0.01) : grid
    }

    /// The scans with a pose.json, in order, and the 360 shot of each as
    /// the capture screen's map shows it (CaptureSessionManager
    /// .x5ShotEnded): good with a photo, moved when the phone turned
    /// faster than the export keeps (COLMAPExporter.x5MaxMeanDps), no
    /// photo when one was asked for and none was saved.
    private static func savedScans(_ session: URL) -> [SavedScan] {
        let fm = FileManager.default
        let raw = session.appendingPathComponent("raw")
        let iphone = raw.appendingPathComponent("iphone")
        let names = ((try? fm.contentsOfDirectory(atPath: iphone.path)) ?? [])
            .filter { $0.hasPrefix("scan_") }
            .sorted()
        let cameraDirs = cameraFolders(raw)
        let decoder = JSONDecoder()
        var out: [SavedScan] = []
        for name in names {
            let dir = iphone.appendingPathComponent(name)
            guard let data = try? Data(
                      contentsOf: dir.appendingPathComponent("pose.json")),
                  let pose = try? decoder.decode(ScanPose.self, from: data),
                  let T = matrix4(rows: pose.transformMatrix),
                  let K = matrix3(rows: pose.intrinsics)
            else { continue }
            let camera = CoverageMap.DepthCamera(
                cameraToWorld: T, intrinsics: K,
                imageWidth: pose.imageWidth, imageHeight: pose.imageHeight,
                depthWidth: pose.depthWidth, depthHeight: pose.depthHeight)
            let photo = cameraDirs.contains {
                fm.fileExists(
                    atPath: $0.appendingPathComponent(name + ".jpg").path)
            }
            var shot = 0
            if photo {
                let rate = pose.insta360Captures
                    .compactMap(\.meanAngularRateDps).max() ?? 0
                shot = rate > COLMAPExporter.x5MaxMeanDps ? 2 : 1
            } else if !pose.insta360Captures.isEmpty {
                shot = 3
            }
            out.append(SavedScan(
                directory: dir, camera: camera,
                position: SIMD2(T.columns.3.x, T.columns.3.z),
                shot: shot))
        }
        return out
    }

    /// raw/<camera id> folders of the 360 cameras.
    private static func cameraFolders(_ raw: URL) -> [URL] {
        let names = (try? FileManager.default.contentsOfDirectory(
            atPath: raw.path)) ?? []
        return names
            .filter {
                $0 != "iphone" && $0 != "lidar_frames" && !$0.hasPrefix(".")
            }
            .map { raw.appendingPathComponent($0) }
            .filter {
                (try? $0.resourceValues(forKeys: [.isDirectoryKey])
                    .isDirectory) == true
            }
    }

    private static func frameRecords(_ session: URL) -> [LiDARFrameRecord] {
        let url = session
            .appendingPathComponent(LiDARFrameRecorder.folder)
            .appendingPathComponent(LiDARFrameRecorder.indexFile)
        guard let text = try? String(contentsOf: url, encoding: .utf8)
        else { return [] }
        let decoder = JSONDecoder()
        return text.split(separator: "\n").compactMap { line in
            try? decoder.decode(LiDARFrameRecord.self, from: Data(line.utf8))
        }
    }

    private struct FrameData {
        let depth: [Float]
        let confidence: [UInt8]
        /// RGB at every 2nd depth pixel, rgbWidth × rgbHeight; empty
        /// without colour.
        let rgb: [UInt8]
        let rgbWidth: Int
        let rgbHeight: Int
        let camera: CoverageMap.DepthCamera
    }

    private static func readFrame(
        _ r: LiDARFrameRecord, from handle: FileHandle
    ) -> FrameData? {
        let w = r.depthWidth, h = r.depthHeight
        let n = w * h
        guard w > 2, h > 2, r.byteCount >= 5 * n,
              let T = r.cameraToWorld,
              let K = matrix3(rows: r.intrinsics),
              (try? handle.seek(toOffset: r.offset)) != nil,
              let data = try? handle.read(upToCount: r.byteCount),
              data.count == r.byteCount
        else { return nil }
        var depth = [Float](repeating: 0, count: n)
        _ = depth.withUnsafeMutableBytes { data.copyBytes(to: $0, count: 4 * n) }
        let confidence = [UInt8](data[(4 * n)..<(5 * n)])
        let rgbBytes = r.rgbWidth * r.rgbHeight * 3
        var rgb: [UInt8] = []
        if rgbBytes > 0, data.count >= 5 * n + rgbBytes {
            rgb = [UInt8](data[(5 * n)..<(5 * n + rgbBytes)])
        }
        let camera = CoverageMap.DepthCamera(
            cameraToWorld: T, intrinsics: K,
            imageWidth: r.imageWidth, imageHeight: r.imageHeight,
            depthWidth: w, depthHeight: h)
        return FrameData(
            depth: depth, confidence: confidence, rgb: rgb,
            rgbWidth: rgb.isEmpty ? 0 : r.rgbWidth,
            rgbHeight: rgb.isEmpty ? 0 : r.rgbHeight,
            camera: camera)
    }

    private static let grey = SIMD3<Float>(0.5, 0.5, 0.5)
    private static let byteScale: Float = 1 / 255

    private static func addScanPoints(
        _ scan: SavedScan, into grid: inout PreviewCubeGrid
    ) {
        let h = scan.camera.depthHeight
        guard h > 0,
              let d = try? Data(contentsOf:
                  scan.directory.appendingPathComponent("depth.bin")),
              let c = try? Data(contentsOf:
                  scan.directory.appendingPathComponent("confidence.bin"))
        else { return }
        // saveScan writes height × bytesPerRow: rows may be padded.
        let depth: [Float] = d.withUnsafeBytes {
            Array($0.bindMemory(to: Float.self))
        }
        let confidence = [UInt8](c)
        let pixels = COLMAPExporter.loadImageRGBA(
            url: scan.directory.appendingPathComponent("rgb.jpg"),
            maxWidth: 640)
        let cam = scan.camera
        addPoints(
            depth: depth, depthRow: depth.count / h,
            confidence: confidence, confidenceRow: confidence.count / h,
            camera: cam, into: &grid
        ) { _, _, u, v in
            guard pixels != nil else { return grey }
            let rgb = COLMAPExporter.sampleColor(
                pixels: pixels, u: u, v: v,
                landscapeW: cam.imageWidth, landscapeH: cam.imageHeight)
            let c = SIMD3<Float>(
                Float(rgb.0), Float(rgb.1), Float(rgb.2))
            return c * byteScale
        }
    }

    private static func addFramePoints(
        _ frame: FrameData, into grid: inout PreviewCubeGrid
    ) {
        let rw = frame.rgbWidth, rh = frame.rgbHeight
        let rgb = frame.rgb
        let hasColour = rw > 0 && rh > 0 && rgb.count >= 3 * rw * rh
        addPoints(
            depth: frame.depth, depthRow: frame.camera.depthWidth,
            confidence: frame.confidence,
            confidenceRow: frame.camera.depthWidth,
            camera: frame.camera, into: &grid
        ) { col, row, _, _ in
            guard hasColour else { return grey }
            // The frame's colour is sampled at every 2nd depth pixel.
            let i = min(col / 2, rw - 1)
            let j = min(row / 2, rh - 1)
            let k = 3 * (j * rw + i)
            let c = SIMD3<Float>(
                Float(rgb[k]), Float(rgb[k + 1]), Float(rgb[k + 2]))
            return c * byteScale
        }
    }

    /// Adds every depthStep-th pixel with high confidence, a depth within
    /// minDepth-maxDepth and a 3x3 neighbourhood spanning at most 5 % of
    /// its depth (as COLMAPExporter.unprojectDepth), unprojected through
    /// the pixel's centre. `colour` gets the depth pixel (column, row)
    /// and the image pixel (u, v) it lands on.
    private static func addPoints(
        depth: [Float], depthRow: Int,
        confidence: [UInt8], confidenceRow: Int,
        camera: CoverageMap.DepthCamera,
        into grid: inout PreviewCubeGrid,
        colour: (Int, Int, Float, Float) -> SIMD3<Float>
    ) {
        let w = camera.depthWidth, h = camera.depthHeight
        guard w > 2, h > 2, depthRow >= w, confidenceRow >= w,
              depth.count >= (h - 1) * depthRow + w,
              confidence.count >= (h - 1) * confidenceRow + w,
              camera.imageWidth > 0, camera.imageHeight > 0
        else { return }
        let K = camera.intrinsics
        let fx = K.columns.0.x, fy = K.columns.1.y
        let cx = K.columns.2.x, cy = K.columns.2.y
        guard fx > 0, fy > 0 else { return }
        let sx = Float(camera.imageWidth) / Float(w)
        let sy = Float(camera.imageHeight) / Float(h)
        let T = camera.cameraToWorld
        for row in Swift.stride(from: 0, to: h, by: depthStep) {
            for col in Swift.stride(from: 0, to: w, by: depthStep) {
                let z = depth[row * depthRow + col]
                guard confidence[row * confidenceRow + col] == 2,
                      z > minDepth, z < maxDepth
                else { continue }
                var lo = z, hi = z
                for r in max(0, row - 1)...min(h - 1, row + 1) {
                    for c in max(0, col - 1)...min(w - 1, col + 1) {
                        let dz = depth[r * depthRow + c]
                        lo = min(lo, dz)
                        hi = max(hi, dz)
                    }
                }
                guard hi - lo <= 0.05 * z else { continue }
                let u = (Float(col) + 0.5) * sx - 0.5
                let v = (Float(row) + 0.5) * sy - 0.5
                let x = (u - cx) / fx * z
                let y = -(v - cy) / fy * z
                let p = T * SIMD4<Float>(x, y, -z, 1)
                grid.add(SIMD3(p.x, p.y, p.z), colour(col, row, u, v))
            }
        }
    }

    /// The phone's path from above, x and z, points at least 5 cm apart
    /// (as the capture screen's map).
    private static func path(_ session: URL) -> [Float] {
        guard let poses = COLMAPExporter.loadTrajectory(
            sessionDirectory: session)
        else { return [] }
        var out: [Float] = []
        var last: SIMD2<Float>?
        for entry in poses {
            let t = entry.pose.columns.3
            let p = SIMD2<Float>(t.x, t.z)
            guard p.x.isFinite, p.y.isFinite else { continue }
            if let last, simd_distance(last, p) < 0.05 { continue }
            last = p
            out.append(p.x)
            out.append(p.y)
        }
        return out
    }

    /// The map's cells: x, y, z and whether they are sharp (in the
    /// export; CoverageMap colours them, MiniMapCoverage tells them apart
    /// by red).
    private static func topView(
        _ s: CoverageMap.Snapshot
    ) -> (xyz: [Float], sharp: [UInt8]) {
        let n = s.count
        guard n > 0, s.positions.count >= 12 * n, s.colors.count >= 12 * n
        else { return ([], []) }
        let p = floats(s.positions)
        let c = floats(s.colors)
        var sharp = [UInt8](repeating: 0, count: n)
        for i in 0..<n where c[3 * i] < 0.6 {
            sharp[i] = 1
        }
        return (Array(p.prefix(3 * n)), sharp)
    }

    /// From the 2nd to the 98th percentile on each axis.
    private static func middleBounds(
        _ p: [SIMD3<Float>]
    ) -> (lo: SIMD3<Float>, hi: SIMD3<Float>) {
        guard !p.isEmpty else {
            return (SIMD3(repeating: -1), SIMD3(repeating: 1))
        }
        let step = max(1, p.count / 20_000)
        var xs: [Float] = [], ys: [Float] = [], zs: [Float] = []
        for i in Swift.stride(from: 0, to: p.count, by: step) {
            xs.append(p[i].x)
            ys.append(p[i].y)
            zs.append(p[i].z)
        }
        xs.sort()
        ys.sort()
        zs.sort()
        func at(_ a: [Float], _ q: Double) -> Float {
            a[min(a.count - 1, Int(Double(a.count - 1) * q))]
        }
        return (SIMD3(at(xs, 0.02), at(ys, 0.02), at(zs, 0.02)),
                SIMD3(at(xs, 0.98), at(ys, 0.98), at(zs, 0.98)))
    }

    // MARK: - Session fingerprint

    /// Changes when the session's scans, LiDAR frames or 360 photos do,
    /// or this code's version.
    private static func fingerprint(_ session: URL) -> String {
        let fm = FileManager.default
        let raw = session.appendingPathComponent("raw")
        let scans = ((try? fm.contentsOfDirectory(
            atPath: raw.appendingPathComponent("iphone").path)) ?? [])
            .filter { $0.hasPrefix("scan_") }.count
        let frames = session
            .appendingPathComponent(LiDARFrameRecorder.folder)
            .appendingPathComponent(LiDARFrameRecorder.dataFile)
        let attrs = try? fm.attributesOfItem(atPath: frames.path)
        let frameBytes = (attrs?[.size] as? NSNumber)?.int64Value ?? 0
        var photos = 0
        for dir in cameraFolders(raw) {
            let names = (try? fm.contentsOfDirectory(atPath: dir.path)) ?? []
            photos += names.filter { $0.hasSuffix(".jpg") }.count
        }
        return "v\(version) scans \(scans) frames \(frameBytes)"
            + " photos \(photos)"
    }

    // MARK: - .preview.bin

    // "ATPV", header length (UInt32 LE), header JSON, then positions
    // (count × 3 Float32), colours (count × 3 UInt8), cell x, y, z
    // (cells × 3 Float32) and cell flags (cells × UInt8).
    private static let magic: [UInt8] = Array("ATPV".utf8)

    private static func write(_ c: Contents, to url: URL) {
        guard let header = try? JSONEncoder().encode(c.header) else { return }
        var data = Data(magic)
        // UInt32, little-endian.
        let length = UInt32(header.count)
        for i in 0..<4 {
            data.append(UInt8(truncatingIfNeeded: length >> (8 * i)))
        }
        data.append(header)
        data.append(c.positions)
        data.append(contentsOf: c.colours)
        c.cellXYZ.withUnsafeBufferPointer { data.append(Data(buffer: $0)) }
        data.append(contentsOf: c.cellSharp)
        do {
            try data.write(to: url, options: .atomic)
        } catch {
            print("[Preview] not saved: \(error.localizedDescription)")
        }
    }

    private static func read(_ url: URL, fingerprint: String) -> Contents? {
        guard let data = try? Data(contentsOf: url), data.count >= 8
        else { return nil }
        let start = [UInt8](data.prefix(8))
        guard Array(start[0..<4]) == magic else { return nil }
        // UInt32, little-endian.
        var length = 0
        for i in 0..<4 {
            length |= Int(start[4 + i]) << (8 * i)
        }
        guard data.count >= 8 + length,
              let header = try? JSONDecoder().decode(
                  Header.self, from: data.subdata(in: 8..<(8 + length))),
              header.version == version,
              header.fingerprint == fingerprint,
              (0...maxCubes).contains(header.count),
              (0...10_000_000).contains(header.cells),
              header.lo.count == 3, header.hi.count == 3,
              header.path.count % 2 == 0,
              header.scanPositions.count == 2 * header.shots.count
        else { return nil }
        let n = header.count, cells = header.cells
        var offset = 8 + length
        guard data.count == offset + 15 * n + 13 * cells else { return nil }
        let positions = data.subdata(in: offset..<(offset + 12 * n))
        offset += 12 * n
        let colours = [UInt8](data.subdata(in: offset..<(offset + 3 * n)))
        offset += 3 * n
        let xyz = floats(data.subdata(in: offset..<(offset + 12 * cells)))
        offset += 12 * cells
        let sharp = [UInt8](data.subdata(in: offset..<(offset + cells)))
        return Contents(
            header: header, positions: positions, colours: colours,
            cellXYZ: xyz, cellSharp: sharp)
    }

    // MARK: - Preview

    private static func makePreview(_ c: Contents) -> SessionPreview {
        let h = c.header
        let n = h.count
        var rgb = [Float](repeating: 0, count: 3 * n)
        for i in 0..<min(3 * n, c.colours.count) {
            rgb[i] = Float(c.colours[i]) * byteScale
        }
        let cloud = SessionPreview.Cloud(
            count: n, positions: c.positions,
            colors: rgb.withUnsafeBufferPointer { Data(buffer: $0) },
            cubeSize: h.cubeSize,
            lo: SIMD3(h.lo[0], h.lo[1], h.lo[2]),
            hi: SIMD3(h.hi[0], h.hi[1], h.hi[2]))

        var path: [SIMD2<Float>] = []
        for i in Swift.stride(from: 0, to: h.path.count - 1, by: 2) {
            path.append(SIMD2(h.path[i], h.path[i + 1]))
        }
        var scans: [MiniMapScan] = []
        for (i, code) in h.shots.enumerated() {
            let position = SIMD2<Float>(
                h.scanPositions[2 * i], h.scanPositions[2 * i + 1])
            scans.append(MiniMapScan(position: position, shot: shot(code)))
        }
        let layer = coverageLayer(
            xyz: c.cellXYZ, sharp: c.cellSharp,
            scans: scans.map(\.position))
        let map = MiniMapModel(path: path, scans: scans, coverage: layer)
        let area = floorArea(xyz: c.cellXYZ, sharp: c.cellSharp)
        return SessionPreview(
            cloud: cloud, map: map,
            scans: h.scans, blurryScans: h.blurryScans,
            lidarFrames: h.lidarFrames,
            shots: h.shots.filter { $0 == 1 || $0 == 2 }.count,
            area: area.all, sharpArea: area.sharp,
            ceiling: layer?.ceiling)
    }

    private static func shot(_ code: Int) -> MiniMapScan.Shot? {
        switch code {
        case 1: return .good
        case 2: return .moved
        case 3: return .failed
        default: return nil
        }
    }

    /// The map's image of the cells, with its ceiling layer for the room
    /// of the scans (MiniMapCoverage.render).
    private static func coverageLayer(
        xyz: [Float], sharp: [UInt8], scans: [SIMD2<Float>]
    ) -> MiniMapCoverage.Layer? {
        let n = sharp.count
        guard n > 0, xyz.count == 3 * n else { return nil }
        var colors = [Float]()
        colors.reserveCapacity(3 * n)
        for i in 0..<n {
            let c = sharp[i] != 0
                ? CoverageMap.sharpColor : CoverageMap.lidarOnlyColor
            colors.append(c.x)
            colors.append(c.y)
            colors.append(c.z)
        }
        let snapshot = CoverageMap.Snapshot(
            version: 0, count: n,
            positions: xyz.withUnsafeBufferPointer { Data(buffer: $0) },
            colors: colors.withUnsafeBufferPointer { Data(buffer: $0) },
            indices: Data())
        return MiniMapCoverage.render(snapshot, scans: scans)
    }

    /// Area of the 10 cm columns with cells, and of those the map draws
    /// green (at least half their cells sharp, in the export), m².
    private static func floorArea(
        xyz: [Float], sharp: [UInt8]
    ) -> (all: Float, sharp: Float) {
        let n = sharp.count
        guard n > 0, xyz.count == 3 * n else { return (0, 0) }
        let size = MiniMapCoverage.column
        var cells: [Int64: Int32] = [:]
        var sharpCells: [Int64: Int32] = [:]
        for i in 0..<n {
            let x = xyz[3 * i] / size, z = xyz[3 * i + 2] / size
            guard abs(x) < 1e9, abs(z) < 1e9 else { continue }
            let key = (Int64(x.rounded(.down)) << 32)
                ^ (Int64(z.rounded(.down)) & 0xFFFF_FFFF)
            cells[key, default: 0] += 1
            if sharp[i] != 0 { sharpCells[key, default: 0] += 1 }
        }
        var green = 0
        for (key, count) in cells where 2 * (sharpCells[key] ?? 0) >= count {
            green += 1
        }
        let columnArea = size * size
        return (Float(cells.count) * columnArea, Float(green) * columnArea)
    }

    // MARK: - Helpers

    private static func floats(_ d: Data) -> [Float] {
        var out = [Float](repeating: 0, count: d.count / 4)
        _ = out.withUnsafeMutableBytes { d.copyBytes(to: $0) }
        return out
    }

    private static func matrix4(rows T: [[Float]]) -> simd_float4x4? {
        guard T.count == 4, T.allSatisfy({ $0.count == 4 }) else {
            return nil
        }
        return simd_float4x4(columns: (
            SIMD4(T[0][0], T[1][0], T[2][0], T[3][0]),
            SIMD4(T[0][1], T[1][1], T[2][1], T[3][1]),
            SIMD4(T[0][2], T[1][2], T[2][2], T[3][2]),
            SIMD4(T[0][3], T[1][3], T[2][3], T[3][3])
        ))
    }

    private static func matrix3(rows K: [[Float]]) -> simd_float3x3? {
        guard K.count == 3, K.allSatisfy({ $0.count == 3 }) else {
            return nil
        }
        return simd_float3x3(columns: (
            SIMD3(K[0][0], K[1][0], K[2][0]),
            SIMD3(K[0][1], K[1][1], K[2][1]),
            SIMD3(K[0][2], K[1][2], K[2][2])
        ))
    }
}

/// Depth samples merged in cubes: one point per cube at its samples' mean
/// position and colour (as the export's LidarVoxelGrid).
struct PreviewCubeGrid {
    let size: Float
    private var index: [Int64: Int32] = [:]
    private var sums: [SIMD3<Float>] = []
    private var colours: [SIMD3<Float>] = []
    private var weights: [Float] = []

    init(size: Float) {
        self.size = size
    }

    var count: Int { weights.count }

    mutating func add(
        _ p: SIMD3<Float>, _ c: SIMD3<Float>, weight: Float = 1
    ) {
        let k = (p / size).rounded(.down)
        // Also false for NaN. 2^20 cubes each way is 20 km at 2 cm.
        let lim: Float = 1_000_000
        guard abs(k.x) < lim, abs(k.y) < lim, abs(k.z) < lim else { return }
        let o: Int64 = 1 << 20
        let kx: Int64 = Int64(k.x) + o
        let ky: Int64 = Int64(k.y) + o
        let kz: Int64 = Int64(k.z) + o
        let key: Int64 = (kx << 42) | (ky << 21) | kz
        if let i = index[key] {
            let j = Int(i)
            sums[j] += weight * p
            colours[j] += weight * c
            weights[j] += weight
            return
        }
        index[key] = Int32(weights.count)
        sums.append(weight * p)
        colours.append(weight * c)
        weights.append(weight)
    }

    /// Each cube's mean position and colour.
    func points() -> (positions: [SIMD3<Float>], colours: [SIMD3<Float>]) {
        var p: [SIMD3<Float>] = []
        var c: [SIMD3<Float>] = []
        p.reserveCapacity(count)
        c.reserveCapacity(count)
        for i in 0..<count {
            let w = weights[i]
            p.append(sums[i] / w)
            c.append(colours[i] / w)
        }
        return (p, c)
    }

    /// The same samples in cubes of `newSize`: each cube's mean, weighted
    /// by its sample count, added to the larger cube it falls in.
    func coarser(_ newSize: Float) -> PreviewCubeGrid {
        var g = PreviewCubeGrid(size: newSize)
        for i in 0..<count {
            let w = weights[i]
            g.add(sums[i] / w, colours[i] / w, weight: w)
        }
        return g
    }
}
