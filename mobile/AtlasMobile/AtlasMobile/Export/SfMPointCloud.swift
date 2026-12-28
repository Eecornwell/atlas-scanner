import CoreGraphics
import Foundation
import ImageIO
import simd

/// points3D from image features instead of LiDAR (export screen, "Point
/// cloud: SfM"). SIFT features of the exported iPhone images
/// (RigSIFTFeatures, the rig calibration's OpenCV code), matched between
/// images taken near each other and checked against the epipolar geometry
/// of their poses, chained into tracks and triangulated with those poses,
/// as COLMAP's point_triangulator does: the poses stay as ARKit gave them.
/// A point needs two views at least minAngleDeg apart, in front of every
/// camera that sees it and within maxReprojPx of each observation it
/// keeps. Its colour comes from the image of its first observation.
enum SfMPointCloud {
    /// One iPhone image: its JPEG and, in that JPEG's pixels (pixel
    /// centres at whole numbers, as the export's intrinsics), its camera.
    struct View {
        let url: URL
        let fx: Double
        let fy: Double
        let cx: Double
        let cy: Double
        /// World (COLMAP) to camera, as in images.bin.
        let R: simd_double3x3
        let t: SIMD3<Double>
    }

    struct Point {
        let position: SIMD3<Float>
        let r: UInt8
        let g: UInt8
        let b: UInt8
        /// Mean reprojection error, pixels.
        let error: Float
    }

    struct Result {
        let points: [Point]
        /// Starts with "<count> SfM points" (ExportTrace.finished reads it).
        let summary: String
    }

    /// Features are found in images scaled to this long side, at most
    /// maxFeatures of them (the strongest).
    static let maxSide = 1024
    static let maxFeatures = 1500
    static let ratio: Float = 0.75
    /// Besides the next 2 images in time, each image is matched with up
    /// to this many later images taken within maxPairDistance, facing
    /// within maxPairAngleDeg of it.
    static let neighbours = 4
    static let maxPairDistance = 3.0
    static let maxPairAngleDeg = 60.0
    /// Pairs closer than this (a phone turned on the spot) are not
    /// matched: they have no parallax.
    static let minBaseline = 0.03
    static let minPairMatches = 12
    static let maxEpipolarPx = 4.0
    static let maxReprojPx = 4.0
    /// On a 366-image session, 15 % of the points whose rays met at 2-3°
    /// were over 20 cm from every LiDAR point, against 8 % at 3-4° and
    /// 1 % from 10°. 3° kept 87 % of the points.
    static let minAngleDeg = 3.0
    static let maxDepth = 30.0
    /// Colours are read from the images scaled to this long side.
    static let colourSide = 512

    static func double(_ m: simd_float3x3) -> simd_double3x3 {
        simd_double3x3(
            SIMD3<Double>(m.columns.0), SIMD3<Double>(m.columns.1),
            SIMD3<Double>(m.columns.2))
    }

    /// `progress` gets the share done (0...1) on the calling thread and
    /// the matching threads.
    static func build(
        views: [View], progress: ((Double) -> Void)? = nil
    ) -> Result {
        let n = views.count
        guard n >= 2 else {
            return Result(points: [], summary: "0 SfM points (fewer than"
                + " 2 iPhone images)")
        }

        // 1. Features, one image at a time.
        let sift = RigSIFTFeatures(maxFeatures: Int32(maxFeatures))
        var scales = [SIMD2<Double>?](repeating: nil, count: n)
        var featureCount = 0
        for i in 0..<n {
            autoreleasepool {
                guard let g = loadGray(views[i].url, maxSide: maxSide)
                else { return }
                let found = Int(sift.add(
                    gray: g.px, width: Int32(g.w), height: Int32(g.h),
                    imageId: Int32(i)))
                if found > 0 {
                    scales[i] = SIMD2(
                        Double(g.fullW) / Double(g.w),
                        Double(g.fullH) / Double(g.h))
                    featureCount += found
                }
            }
            progress?(0.35 * Double(i + 1) / Double(n))
        }
        let usable = (0..<n).filter { scales[$0] != nil }
        guard usable.count >= 2 else {
            sift.reset()
            return Result(points: [], summary: "0 SfM points (features"
                + " in fewer than 2 images)")
        }

        // 2. Image pairs, by time and by pose.
        let proj = views.map { Projection($0) }
        let pairs = imagePairs(usable, proj)

        // 3. Matches, several pairs at a time: matching only reads the
        //    stored features.
        let store = SfMMatchStore(count: pairs.count)
        let counter = ExportWorkCounter(
            total: max(1, pairs.count), every: max(1, pairs.count / 50))
        let workers = COLMAPExporter.workerCount(
            bytesEach: 64 * 1024 * 1024, limit: max(1, pairs.count))
        // A constant for the matching threads to read.
        let scaleOf = scales
        ExportWork.run(count: pairs.count, workers: workers) { p in
            let i = pairs[p].0, j = pairs[p].1
            if let si = scaleOf[i], let sj = scaleOf[j],
               let data = sift.match(
                   query: Int32(i), train: Int32(j), ratio: ratio)
            {
                let kept = epipolarMatches(
                    data, proj[i], proj[j], si, sj)
                if kept.count >= minPairMatches {
                    store.set(p, kept)
                }
            }
            if let done = counter.finish() {
                progress?(0.35 + 0.45 * Double(done)
                    / Double(max(1, pairs.count)))
            }
        }
        sift.reset()

        // 4. Tracks: matched keypoints joined by union-find.
        var tracks = SfMTracks()
        var matchedPairs = 0
        for p in 0..<pairs.count {
            guard let matches = store.get(p) else { continue }
            matchedPairs += 1
            for m in matches {
                tracks.join(
                    pairs[p].0, m.qx, m.qy, m.q,
                    pairs[p].1, m.tx, m.ty, m.t)
            }
        }
        let groups = tracks.groups()

        // 5. Triangulation.
        var found: [(position: SIMD3<Double>, error: Double,
                     view: Int, uv: SIMD2<Double>, length: Int)] = []
        for group in groups where group.count >= 2 {
            guard let obs = tracks.onePerView(group) else { continue }
            guard let t = triangulate(obs, tracks, proj) else { continue }
            found.append(t)
        }
        progress?(0.85)

        // 6. Colours, from each point's first image.
        var byView: [Int: [Int]] = [:]
        for (k, f) in found.enumerated() {
            byView[f.view, default: []].append(k)
        }
        var colours = [SIMD3<UInt8>](
            repeating: SIMD3(128, 128, 128), count: found.count)
        var coloured = 0
        for (v, list) in byView {
            autoreleasepool {
                guard let img = loadRGB(views[v].url, maxSide: colourSide)
                else { return }
                let sx = Double(img.fullW) / Double(img.w)
                let sy = Double(img.fullH) / Double(img.h)
                for k in list {
                    let uv = found[k].uv
                    let x = Int(((uv.x + 0.5) / sx - 0.5).rounded())
                    let y = Int(((uv.y + 0.5) / sy - 0.5).rounded())
                    let cx = min(max(x, 0), img.w - 1)
                    let cy = min(max(y, 0), img.h - 1)
                    let o = 4 * (cy * img.w + cx)
                    colours[k] = SIMD3(
                        img.px[o], img.px[o + 1], img.px[o + 2])
                }
            }
            coloured += 1
            progress?(0.85 + 0.15 * Double(coloured)
                / Double(max(1, byView.count)))
        }

        var points: [Point] = []
        points.reserveCapacity(found.count)
        for (k, f) in found.enumerated() {
            points.append(Point(
                position: SIMD3<Float>(
                    Float(f.position.x), Float(f.position.y),
                    Float(f.position.z)),
                r: colours[k].x, g: colours[k].y, b: colours[k].z,
                error: Float(f.error)))
        }
        let errors = found.map { $0.error }.sorted()
        let lengths = found.map { $0.length }.sorted()
        let medianError = errors.isEmpty ? 0 : errors[errors.count / 2]
        let medianLength = lengths.isEmpty ? 0 : lengths[lengths.count / 2]
        var summary = "\(points.count) SfM points from \(groups.count)"
        summary += " tracks (SIFT, \(featureCount / usable.count) features"
        summary += " in each of \(usable.count) iPhone images,"
        summary += " \(matchedPairs) of \(pairs.count) image pairs matched;"
        summary += String(
            format: " median reprojection error %.2f px, track length %ld)",
            medianError, medianLength)
        return Result(points: points, summary: summary)
    }

    // MARK: - Pairs

    /// A view's 3 x 4 projection P = K [R | t] by rows, and its centre.
    fileprivate struct Projection {
        let r1: SIMD4<Double>
        let r2: SIMD4<Double>
        let r3: SIMD4<Double>
        let centre: SIMD3<Double>
        /// Viewing direction in the world.
        let axis: SIMD3<Double>
        let K: simd_double3x3
        let R: simd_double3x3
        let t: SIMD3<Double>

        init(_ v: View) {
            let k = simd_double3x3(rows: [
                SIMD3(v.fx, 0, v.cx),
                SIMD3(0, v.fy, v.cy),
                SIMD3(0, 0, 1),
            ])
            let m = k * v.R
            let kt = k * v.t
            r1 = SIMD4(m[0][0], m[1][0], m[2][0], kt.x)
            r2 = SIMD4(m[0][1], m[1][1], m[2][1], kt.y)
            r3 = SIMD4(m[0][2], m[1][2], m[2][2], kt.z)
            let rt = v.R.transpose
            centre = -(rt * v.t)
            axis = rt * SIMD3<Double>(0, 0, 1)
            K = k
            R = v.R
            t = v.t
        }
    }

    /// Each usable view with the next 2 in time and up to `neighbours`
    /// later ones nearby facing a similar way; pairs without parallax
    /// left out.
    fileprivate static func imagePairs(
        _ usable: [Int], _ proj: [Projection]
    ) -> [(Int, Int)] {
        let cosMax = cos(maxPairAngleDeg * .pi / 180)
        var pairs: [(Int, Int)] = []
        for (a, i) in usable.enumerated() {
            var chosen: [Int] = []
            for k in 1...2 where a + k < usable.count {
                chosen.append(usable[a + k])
            }
            var near: [(j: Int, score: Double)] = []
            for j in usable[(a + 1)...] where !chosen.contains(j) {
                let d = simd_distance(proj[i].centre, proj[j].centre)
                let c = simd_dot(proj[i].axis, proj[j].axis)
                guard d < maxPairDistance, c > cosMax else { continue }
                near.append((j: j, score: d + 3 * (1 - c)))
            }
            near.sort { $0.score < $1.score }
            for m in near.prefix(neighbours) {
                chosen.append(m.j)
            }
            for j in chosen {
                let d = simd_distance(proj[i].centre, proj[j].centre)
                if d >= minBaseline {
                    pairs.append((i, j))
                }
            }
        }
        return pairs
    }

    // MARK: - Matching

    /// Ratio-test matches (qx, qy, tx, ty floats in feature pixels) whose
    /// full-size positions are within maxEpipolarPx of each other's
    /// epipolar line (Sampson distance), from the pair's known poses.
    fileprivate static func epipolarMatches(
        _ data: Data, _ a: Projection, _ b: Projection,
        _ sa: SIMD2<Double>, _ sb: SIMD2<Double>
    ) -> [SfMMatch] {
        // b's camera from a's: x_b = Rab x_a + tab.
        let rab = b.R * a.R.transpose
        let tab = b.t - rab * a.t
        let tx = simd_double3x3(rows: [
            SIMD3(0, -tab.z, tab.y),
            SIMD3(tab.z, 0, -tab.x),
            SIMD3(-tab.y, tab.x, 0),
        ])
        let e = tx * rab
        let f = b.K.inverse.transpose * e * a.K.inverse
        let limit = maxEpipolarPx * maxEpipolarPx
        let size = MemoryLayout<Float>.size
        let count = data.count / (4 * size)
        var kept: [SfMMatch] = []
        data.withUnsafeBytes { (raw: UnsafeRawBufferPointer) in
            for i in 0..<count {
                let o = 4 * size * i
                let qx = raw.load(fromByteOffset: o, as: Float.self)
                let qy = raw.load(fromByteOffset: o + size, as: Float.self)
                let px = raw.load(fromByteOffset: o + 2 * size, as: Float.self)
                let py = raw.load(fromByteOffset: o + 3 * size, as: Float.self)
                let q = full(qx, qy, sa)
                let t = full(px, py, sb)
                let xa = SIMD3<Double>(q.x, q.y, 1)
                let xb = SIMD3<Double>(t.x, t.y, 1)
                let fa = f * xa
                let fb = f.transpose * xb
                let num = simd_dot(xb, fa)
                let den = fa.x * fa.x + fa.y * fa.y + fb.x * fb.x
                    + fb.y * fb.y
                guard den > 0, num * num / den <= limit else { continue }
                kept.append(SfMMatch(
                    qx: qx, qy: qy, tx: px, ty: py, q: q, t: t))
            }
        }
        return kept
    }

    /// A feature position in the full-size image (pixel centres at whole
    /// numbers in both).
    fileprivate static func full(
        _ x: Float, _ y: Float, _ s: SIMD2<Double>
    ) -> SIMD2<Double> {
        SIMD2((Double(x) + 0.5) * s.x - 0.5, (Double(y) + 0.5) * s.y - 0.5)
    }

    // MARK: - Triangulation

    /// The point of observations `obs` (track indices): linear
    /// triangulation, weighted by depth so it fits pixel errors, with the
    /// worst observation dropped while it is over maxReprojPx. Nil if fewer
    /// than 2 remain, a camera sees it from behind, it's beyond maxDepth,
    /// or its rays meet at under minAngleDeg.
    fileprivate static func triangulate(
        _ start: [Int], _ tracks: SfMTracks, _ proj: [Projection]
    ) -> (position: SIMD3<Double>, error: Double, view: Int,
          uv: SIMD2<Double>, length: Int)? {
        var obs = start
        var weights = [Double](repeating: 1, count: obs.count)
        guard var x = solve(obs, weights, tracks, proj) else { return nil }
        var errors: [Double] = []
        var good = false
        for _ in 0..<(start.count + 1) {
            weights = obs.map { o in
                let z = simd_dot(proj[tracks.view(o)].r3, SIMD4(x, 1))
                return 1 / max(0.05, z)
            }
            guard let y = solve(obs, weights, tracks, proj) else { break }
            x = y
            errors = obs.map { reprojError(x, $0, tracks, proj) }
            guard let worst = errors.indices.max(
                by: { errors[$0] < errors[$1] })
            else { break }
            if errors[worst] <= maxReprojPx {
                good = true
                break
            }
            obs.remove(at: worst)
            if obs.count < 2 { break }
        }
        guard good, obs.count >= 2 else { return nil }

        var depthOK = true
        var rays: [SIMD3<Double>] = []
        for o in obs {
            let p = proj[tracks.view(o)]
            let z = simd_dot(p.r3, SIMD4(x, 1))
            if z <= 0.05 || z > maxDepth { depthOK = false }
            rays.append(simd_normalize(x - p.centre))
        }
        guard depthOK else { return nil }
        var widest = 0.0
        for a in 0..<rays.count {
            for b in (a + 1)..<rays.count {
                let c = min(1, max(-1, simd_dot(rays[a], rays[b])))
                widest = max(widest, acos(c))
            }
        }
        guard widest * 180 / .pi >= minAngleDeg else { return nil }
        let mean = errors.reduce(0, +) / Double(max(1, errors.count))
        let first = obs[0]
        return (position: x, error: mean, view: tracks.view(first),
                uv: tracks.uv(first), length: obs.count)
    }

    /// Weighted least squares for X in rows (u P3 - P1) . (X, 1) = 0 and
    /// (v P3 - P2) . (X, 1) = 0.
    fileprivate static func solve(
        _ obs: [Int], _ weights: [Double], _ tracks: SfMTracks,
        _ proj: [Projection]
    ) -> SIMD3<Double>? {
        var a = simd_double3x3(diagonal: SIMD3<Double>(0, 0, 0))
        var rhs = SIMD3<Double>(0, 0, 0)
        for (k, o) in obs.enumerated() {
            let p = proj[tracks.view(o)]
            let uv = tracks.uv(o)
            let w = weights[k]
            let e1 = (uv.x * p.r3 - p.r1) * w
            let e2 = (uv.y * p.r3 - p.r2) * w
            for e in [e1, e2] {
                let v = SIMD3<Double>(e.x, e.y, e.z)
                a += simd_double3x3(v * v.x, v * v.y, v * v.z)
                rhs -= e.w * v
            }
        }
        let det = simd_determinant(a)
        guard det.isFinite, abs(det) > 1e-9 else { return nil }
        let x = a.inverse * rhs
        guard x.x.isFinite, x.y.isFinite, x.z.isFinite else { return nil }
        return x
    }

    fileprivate static func reprojError(
        _ x: SIMD3<Double>, _ o: Int, _ tracks: SfMTracks,
        _ proj: [Projection]
    ) -> Double {
        let p = proj[tracks.view(o)]
        let h = SIMD4(x, 1)
        let z = simd_dot(p.r3, h)
        guard z > 0.05 else { return .infinity }
        let u = simd_dot(p.r1, h) / z
        let v = simd_dot(p.r2, h) / z
        return simd_distance(SIMD2(u, v), tracks.uv(o))
    }

    // MARK: - Images

    fileprivate struct Pixels {
        let px: [UInt8]
        let w: Int
        let h: Int
        let fullW: Int
        let fullH: Int
    }

    /// The image scaled to at most `maxSide` on its long side, in the
    /// pixel orientation of the file (no EXIF turn, as the intrinsics).
    fileprivate static func thumbnail(
        _ url: URL, maxSide: Int
    ) -> (image: CGImage, fullW: Int, fullH: Int)? {
        guard let source = CGImageSourceCreateWithURL(url as CFURL, nil),
              let props = CGImageSourceCopyPropertiesAtIndex(
                  source, 0, nil) as? [CFString: Any],
              let fullW = props[kCGImagePropertyPixelWidth] as? Int,
              let fullH = props[kCGImagePropertyPixelHeight] as? Int
        else { return nil }
        let options: [CFString: Any] = [
            kCGImageSourceThumbnailMaxPixelSize: maxSide,
            kCGImageSourceCreateThumbnailFromImageAlways: true,
            kCGImageSourceCreateThumbnailWithTransform: false,
            kCGImageSourceShouldCacheImmediately: true,
        ]
        guard let image = CGImageSourceCreateThumbnailAtIndex(
            source, 0, options as CFDictionary)
        else { return nil }
        return (image, fullW, fullH)
    }

    fileprivate static func loadGray(_ url: URL, maxSide: Int) -> Pixels? {
        autoreleasepool { () -> Pixels? in
            guard let t = thumbnail(url, maxSide: maxSide) else { return nil }
            let w = t.image.width, h = t.image.height
            guard w >= 64, h >= 64 else { return nil }
            var gray = [UInt8](repeating: 0, count: w * h)
            let drawn = gray.withUnsafeMutableBytes { buf -> Bool in
                guard let ctx = CGContext(
                    data: buf.baseAddress, width: w, height: h,
                    bitsPerComponent: 8, bytesPerRow: w,
                    space: CGColorSpaceCreateDeviceGray(),
                    bitmapInfo: CGImageAlphaInfo.none.rawValue)
                else { return false }
                ctx.draw(t.image, in: CGRect(x: 0, y: 0, width: w, height: h))
                return true
            }
            guard drawn else { return nil }
            return Pixels(px: gray, w: w, h: h, fullW: t.fullW, fullH: t.fullH)
        }
    }

    /// RGBA (alpha unused) at most `maxSide` on the long side.
    fileprivate static func loadRGB(_ url: URL, maxSide: Int) -> Pixels? {
        autoreleasepool { () -> Pixels? in
            guard let t = thumbnail(url, maxSide: maxSide) else { return nil }
            let w = t.image.width, h = t.image.height
            guard w > 0, h > 0 else { return nil }
            var rgba = [UInt8](repeating: 0, count: 4 * w * h)
            let drawn = rgba.withUnsafeMutableBytes { buf -> Bool in
                guard let ctx = CGContext(
                    data: buf.baseAddress, width: w, height: h,
                    bitsPerComponent: 8, bytesPerRow: 4 * w,
                    space: CGColorSpaceCreateDeviceRGB(),
                    bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue)
                else { return false }
                ctx.draw(t.image, in: CGRect(x: 0, y: 0, width: w, height: h))
                return true
            }
            guard drawn else { return nil }
            return Pixels(px: rgba, w: w, h: h, fullW: t.fullW, fullH: t.fullH)
        }
    }
}

// MARK: - Helpers

/// A ratio-test match kept by SfMPointCloud.epipolarMatches: the feature
/// positions as RigSIFTFeatures gave them (they identify the keypoints)
/// and in full-size pixels.
private struct SfMMatch {
    let qx: Float
    let qy: Float
    let tx: Float
    let ty: Float
    let q: SIMD2<Double>
    let t: SIMD2<Double>
}

/// The kept matches of each image pair, written by the matching threads.
private final class SfMMatchStore: @unchecked Sendable {
    private let lock = NSLock()
    private var matches: [[SfMMatch]?]

    init(count: Int) {
        matches = [[SfMMatch]?](repeating: nil, count: count)
    }

    func set(_ index: Int, _ value: [SfMMatch]) {
        lock.lock()
        matches[index] = value
        lock.unlock()
    }

    func get(_ index: Int) -> [SfMMatch]? {
        lock.lock()
        defer { lock.unlock() }
        return matches[index]
    }
}

/// A keypoint: its image and its feature position's exact bits.
private struct SfMKeypoint: Hashable {
    let view: Int32
    let x: UInt32
    let y: UInt32
}

/// Observations (an image and a full-size position) joined into tracks by
/// union-find.
private struct SfMTracks {
    private var index: [SfMKeypoint: Int] = [:]
    private var views: [Int32] = []
    private var positions: [SIMD2<Double>] = []
    private var parent: [Int] = []

    func view(_ o: Int) -> Int { Int(views[o]) }
    func uv(_ o: Int) -> SIMD2<Double> { positions[o] }

    mutating func join(
        _ va: Int, _ xa: Float, _ ya: Float, _ pa: SIMD2<Double>,
        _ vb: Int, _ xb: Float, _ yb: Float, _ pb: SIMD2<Double>
    ) {
        let a = id(va, xa, ya, pa)
        let b = id(vb, xb, yb, pb)
        let ra = root(a)
        let rb = root(b)
        if ra != rb {
            parent[rb] = ra
        }
    }

    /// The tracks, as lists of observations, in the order of their first
    /// observation (so an export is repeatable).
    mutating func groups() -> [[Int]] {
        var byRoot: [Int: [Int]] = [:]
        for o in 0..<parent.count {
            byRoot[root(o), default: []].append(o)
        }
        return byRoot.values.sorted { $0[0] < $1[0] }
    }

    /// One observation per image; nil if the track sees an image at two
    /// places more than 3 px apart (two keypoints matched to one).
    func onePerView(_ group: [Int]) -> [Int]? {
        var byView: [Int32: Int] = [:]
        for o in group {
            if let other = byView[views[o]] {
                if simd_distance(positions[other], positions[o]) > 3 {
                    return nil
                }
            } else {
                byView[views[o]] = o
            }
        }
        let kept = byView.values.sorted()
        return kept.count >= 2 ? kept : nil
    }

    private mutating func id(
        _ v: Int, _ x: Float, _ y: Float, _ p: SIMD2<Double>
    ) -> Int {
        let key = SfMKeypoint(
            view: Int32(v), x: x.bitPattern, y: y.bitPattern)
        if let k = index[key] { return k }
        let k = parent.count
        index[key] = k
        views.append(Int32(v))
        positions.append(p)
        parent.append(k)
        return k
    }

    private mutating func root(_ x: Int) -> Int {
        var r = x
        while parent[r] != r { r = parent[r] }
        var c = x
        while parent[c] != r {
            let next = parent[c]
            parent[c] = r
            c = next
        }
        return r
    }
}
