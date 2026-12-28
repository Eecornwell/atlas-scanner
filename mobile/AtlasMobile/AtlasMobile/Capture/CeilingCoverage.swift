import Foundation
import simd

/// Where a session's export has no ceiling LiDAR, seen from above: for the
/// map (MiniMapCoverage draws it red), the session viewer, the check when
/// a session is ended (CaptureOverlayView) and the export screen.
///
/// Worked out from CoverageMap's 5 cm cells (ARKit world, y up) in 20 cm
/// columns:
/// - the floor is the lowest 5 cm height band, among the cells below the
///   30th percentile height, with at least half the cells of the fullest
///   one, refined to the mean height of the cells within 12.5 cm of it
///   (PanoramaGuide.findFloor's rule);
/// - a column has ceiling when one of its cells is in the export
///   (CoverageMap's sharp cells) and more than aboveFloor over the floor;
/// - the floor plan is the columns with cells, with gaps of up to
///   closeSteps columns closed and the holes this encloses filled;
/// - the room is the part of the floor plan where the session's scans were
///   taken, so the hallway a session starts and ends in, and rooms seen
///   through a door, are left out (build 12t). Wall columns (at least
///   wallCells cells between wallLow and wallHigh over the floor: walls
///   and tall furniture, not doorways) divide the plan. Shrunk splitSteps
///   steps, the rest falls apart at doorways and other passages under 1 m
///   wide; every column joins the nearest piece. The parts with at least
///   keepShare of the scans, and always the one with the most, less
///   partEdgeSteps columns along their edge, are the room. Without scans,
///   the part with the most ceiling is; without parts, the plan less
///   wallSteps columns along its edge (as in 12s);
/// - room columns without ceiling are missing, except holes of fewer than
///   minHoleColumns columns.
/// A session whose ceiling covers less than minCeilingShare of the room
/// gets none of this: outdoors, or a hall with its ceiling out of LiDAR
/// reach (5 m). A floor at another level (stairs, a gallery) counts as
/// ceiling.
///
/// Tested in Python (ceiling_layer_sim.py, and ceiling_swift_port.py line
/// by line) on 7 indoor exports: 25-66 % of each room had no ceiling
/// LiDAR, nearly all of it floor-only columns (the cabin room: 19 m²,
/// 28 %, all in photos, the phone never tilted up). Of 3 expo hall
/// sessions, 2 got no layer (5 and 8 % ceiling) and a booth did (16 %).
/// The room's parts (ceiling_rooms2.py) on 8 exports: in 5 the missing
/// ceiling outside the room (2-19 m²) went, and with it the warning at
/// End; in 3 the room and the space outside stayed one part (wide
/// openings, or no wall LiDAR beside the door). A space under about 1 m
/// wide has no core and joins the nearest part: limiting that growth
/// made a narrow bathroom lose its scans to the bedroom outside.
struct CeilingCoverage {
    static let column: Float = 0.20
    /// At most this many columns on a side: sessions over 200 m across get
    /// larger columns.
    static let maxColumns = 1024
    static let aboveFloor: Float = 2.1
    static let closeSteps = 3
    static let wallSteps = 2
    static let minHoleColumns = 6
    static let minCeilingShare: Float = 0.10
    /// Fewer cells than this in the fullest low band: no floor, no layer.
    static let minFloorCells = 50
    /// Wall columns: at least wallCells cells between wallLow and wallHigh
    /// over the floor. Walls and tall furniture; a doorway is open up to
    /// its head, about 2 m.
    static let wallLow: Float = 1.5
    static let wallHigh: Float = 1.95
    static let wallCells = 3
    /// Shrinking the plan this many steps cuts passages narrower than
    /// 2 x splitSteps + 1 columns (1 m): doorways.
    static let splitSteps = 2
    /// Smaller pieces of the shrunk plan are not parts of their own.
    static let minCoreColumns = 12
    /// Parts with at least this share of the scans are in the room.
    static let keepShare: Float = 1.0 / 3.0
    /// A scan on a wall column counts for the part at most this many
    /// columns away.
    static let scanReach = 3
    static let partEdgeSteps = 1

    struct Summary: Codable, Equatable {
        /// Seen from above, m²: the room, its part with ceiling LiDAR and
        /// its part without (holes under minHoleColumns left out).
        var roomArea: Float
        var ceilingArea: Float
        var missingArea: Float

        /// The check at End and the export screen warn from this much
        /// missing ceiling.
        static let warnArea: Float = 2

        var missingShare: Float {
            roomArea > 0 ? missingArea / roomArea : 0
        }

        var warns: Bool {
            missingArea >= Self.warnArea
        }

        /// For the session viewer and the export screen.
        var sentence: String {
            String(
                format: "Ceiling LiDAR over %.1f of %.1f m² of the room;"
                    + " none over %.1f m² (%.0f %%).",
                ceilingArea, roomArea, missingArea, 100 * missingShare)
        }
    }

    /// x, z of the corner of column (0, 0). Columns are `size` wide, the
    /// grid `width` columns along x and `height` along z.
    let origin: SIMD2<Float>
    let size: Float
    let width: Int
    let height: Int
    /// width × height, row by row (z): room columns without ceiling.
    let missing: [Bool]
    let summary: Summary

    private init(
        origin: SIMD2<Float>, size: Float, width: Int, height: Int,
        missing: [Bool], summary: Summary
    ) {
        self.origin = origin
        self.size = size
        self.width = width
        self.height = height
        self.missing = missing
        self.summary = summary
    }

    /// The ceiling coverage of a CoverageMap snapshot (live, or rebuilt
    /// from a saved session by SessionPreview). `scans` are the session's
    /// scan positions (x, z), which choose the room. Nil without a floor,
    /// or when the session has too little ceiling for the layer.
    init?(_ s: CoverageMap.Snapshot, scans: [SIMD2<Float>] = []) {
        let n = s.count
        guard n > 0, s.positions.count >= 12 * n, s.colors.count >= 12 * n
        else { return nil }
        let made: CeilingCoverage? = s.positions.withUnsafeBytes { rawP in
            s.colors.withUnsafeBytes { rawC in
                Self.make(
                    positions: rawP.bindMemory(to: Float.self),
                    colors: rawC.bindMemory(to: Float.self),
                    count: n, scans: scans)
            }
        }
        guard let made else { return nil }
        self = made
    }

    /// True if the column under x, z is a room column without ceiling.
    func isMissing(x: Float, z: Float) -> Bool {
        let c = (x - origin.x) / size
        let r = (z - origin.y) / size
        // Also false for NaN.
        guard c >= 0, r >= 0, c < Float(width), r < Float(height)
        else { return false }
        return missing[Int(r) * width + Int(c)]
    }

    // MARK: - Saved summary

    /// The summary at the end of a session (CaptureSessionManager
    /// .endSession), for the export screen. A hidden file, so share zips
    /// leave it out.
    static let fileName = ".ceiling.json"

    /// Saves `summary`, or removes the file when there is none.
    static func save(_ summary: Summary?, in session: URL) {
        let url = session.appendingPathComponent(fileName)
        guard let summary,
              let data = try? JSONEncoder().encode(summary)
        else {
            try? FileManager.default.removeItem(at: url)
            return
        }
        try? data.write(to: url, options: .atomic)
    }

    static func saved(in session: URL) -> Summary? {
        let url = session.appendingPathComponent(fileName)
        guard let data = try? Data(contentsOf: url) else { return nil }
        return try? JSONDecoder().decode(Summary.self, from: data)
    }

    /// One line for the capture log.
    static func logLine(_ s: Summary?) -> String {
        guard let s else {
            return String(
                format: "ceiling: no layer (no floor, or ceiling LiDAR over"
                    + " less than %.0f %% of the room)",
                100 * minCeilingShare)
        }
        let line = String(
            format: "ceiling: %.1f of %.1f m² of the room with ceiling"
                + " LiDAR, %.1f m² (%.0f %%) without",
            s.ceilingArea, s.roomArea, s.missingArea, 100 * s.missingShare)
        return line + (s.warns ? " (warned at End)" : "")
    }

    /// The message of the check at End.
    static func endWarning(_ s: Summary) -> String {
        String(
            format: "No ceiling LiDAR over %.1f m² of the room (%.0f %%),"
                + " red on the map. Walk under those parts with the phone"
                + " tilted about 45° up, or end the session if there is no"
                + " ceiling to capture.",
            s.missingArea, 100 * s.missingShare)
    }

    // MARK: - Private

    private static func make(
        positions p: UnsafeBufferPointer<Float>,
        colors c: UnsafeBufferPointer<Float>,
        count n: Int,
        scans: [SIMD2<Float>]
    ) -> CeilingCoverage? {
        var lo = SIMD3<Float>(repeating: .greatestFiniteMagnitude)
        var hi = -lo
        var cells = 0
        for i in 0..<n {
            let q = SIMD3<Float>(p[3 * i], p[3 * i + 1], p[3 * i + 2])
            guard q.x.isFinite, q.y.isFinite, q.z.isFinite else { continue }
            lo = simd_min(lo, q)
            hi = simd_max(hi, q)
            cells += 1
        }
        guard cells > 0 else { return nil }

        // The floor. Cell centres are a band apart, so (y - lo.y) / band
        // is a whole number.
        let band = CoverageMap.cellSize
        let bands = Int(((hi.y - lo.y) / band).rounded()) + 1
        guard bands > 0, bands <= 100_000 else { return nil }
        func bandIndex(_ y: Float) -> Int {
            min(bands - 1, max(0, Int(((y - lo.y) / band).rounded())))
        }
        var counts = [Int](repeating: 0, count: bands)
        for i in 0..<n {
            let x = p[3 * i], y = p[3 * i + 1], z = p[3 * i + 2]
            guard x.isFinite, y.isFinite, z.isFinite else { continue }
            counts[bandIndex(y)] += 1
        }
        // The band of the 30th percentile height.
        let target = (3 * cells + 9) / 10
        var top = bands - 1
        var sum = 0
        for k in 0..<bands {
            sum += counts[k]
            if sum >= target {
                top = k
                break
            }
        }
        let most = counts[0...top].max() ?? 0
        guard most >= minFloorCells,
              let floorBand = (0...top).first(where: { counts[$0] * 2 >= most })
        else { return nil }
        let middle = lo.y + Float(floorBand) * band
        var floorSum: Float = 0
        var floorCells = 0
        for i in 0..<n {
            let x = p[3 * i], y = p[3 * i + 1], z = p[3 * i + 2]
            guard x.isFinite, y.isFinite, z.isFinite,
                  bandIndex(y) <= top, abs(y - middle) <= 0.125
            else { continue }
            floorSum += y
            floorCells += 1
        }
        guard floorCells > 0 else { return nil }
        let floorY = floorSum / Float(floorCells)
        let ceilingY = floorY + aboveFloor

        // Columns, with a margin wide enough that closing and the wall
        // step never reach the grid's edge. Their edges are half a cell
        // off the cell centres, so no centre lies on one.
        let extent = max(hi.x - lo.x, hi.z - lo.z)
        let size = max(column, extent / Float(maxColumns - 1))
        let margin = closeSteps + wallSteps + 1
        let w = Int((hi.x - lo.x) / size) + 1 + 2 * margin
        let h = Int((hi.z - lo.z) / size) + 1 + 2 * margin
        let origin = SIMD2<Float>(lo.x, lo.z)
            - (Float(margin) * size + band / 2)
        var captured = [Bool](repeating: false, count: w * h)
        var ceiling = [Bool](repeating: false, count: w * h)
        // Cells in the wall band, sharp or not.
        var wallCount = [Int32](repeating: 0, count: w * h)
        let wallLowY = floorY + wallLow
        let wallHighY = floorY + wallHigh
        for i in 0..<n {
            let x = p[3 * i], y = p[3 * i + 1], z = p[3 * i + 2]
            guard x.isFinite, y.isFinite, z.isFinite else { continue }
            let col = min(w - 1, max(0, Int((x - origin.x) / size)))
            let row = min(h - 1, max(0, Int((z - origin.y) / size)))
            let k = row * w + col
            captured[k] = true
            // Red is 0.2 in CoverageMap.sharpColor, 1 in lidarOnlyColor.
            if c[3 * i] < 0.6, y > ceilingY {
                ceiling[k] = true
            }
            if y > wallLowY, y < wallHighY {
                wallCount[k] += 1
            }
        }

        // The floor plan: closed, holes filled.
        var closed = captured
        for _ in 0..<closeSteps {
            closed = grow(closed, w, h)
        }
        for _ in 0..<closeSteps {
            closed = shrink(closed, w, h)
        }
        // Empty columns reached from the grid's edge are outside.
        var outside = [Bool](repeating: false, count: w * h)
        var stack: [Int] = []
        func visit(_ k: Int) {
            if !closed[k] && !outside[k] {
                outside[k] = true
                stack.append(k)
            }
        }
        for col in 0..<w {
            visit(col)
            visit((h - 1) * w + col)
        }
        for row in 0..<h {
            visit(row * w)
            visit(row * w + w - 1)
        }
        while let k = stack.popLast() {
            let col = k % w, row = k / w
            if col > 0 { visit(k - 1) }
            if col < w - 1 { visit(k + 1) }
            if row > 0 { visit(k - w) }
            if row < h - 1 { visit(k + w) }
        }
        let plan = outside.map { !$0 }

        // The room: the plan's parts with the scans; without parts, the
        // plan less its walls (12s).
        var walls = wallCount.map { $0 >= Int32(wallCells) }
        // Closed one step (grown, then shrunk), as in ceiling_rooms2.py:
        // fills notches in thick walls, not gaps in thin ones.
        let sealed = shrink(grow(walls, w, h), w, h)
        for k in 0..<(w * h) where sealed[k] {
            walls[k] = true
        }
        var passable = plan
        for k in 0..<(w * h) where walls[k] {
            passable[k] = false
        }
        let split = parts(passable, w, h)
        var room: [Bool]
        if split.count > 0 {
            let keep = keptParts(
                split.labels, count: split.count, w: w, h: h,
                origin: origin, size: size, scans: scans, ceiling: ceiling)
            room = split.labels.map { $0 > 0 && keep[Int($0)] }
            for _ in 0..<partEdgeSteps {
                room = shrink(room, w, h)
            }
        } else {
            room = plan
            for _ in 0..<wallSteps {
                room = shrink(room, w, h)
            }
        }

        // Missing ceiling, without the small holes (8 neighbours).
        var missing = [Bool](repeating: false, count: w * h)
        for k in 0..<(w * h) where room[k] && !ceiling[k] {
            missing[k] = true
        }
        var seen = [Bool](repeating: false, count: w * h)
        var hole: [Int] = []
        for start in 0..<(w * h) where missing[start] && !seen[start] {
            hole.removeAll(keepingCapacity: true)
            seen[start] = true
            hole.append(start)
            var next = 0
            while next < hole.count {
                let k = hole[next]
                next += 1
                let col = k % w, row = k / w
                for dr in -1...1 {
                    for dc in -1...1 where dr != 0 || dc != 0 {
                        let r = row + dr, cc = col + dc
                        guard r >= 0, r < h, cc >= 0, cc < w else { continue }
                        let j = r * w + cc
                        if missing[j] && !seen[j] {
                            seen[j] = true
                            hole.append(j)
                        }
                    }
                }
            }
            if hole.count < minHoleColumns {
                for k in hole {
                    missing[k] = false
                }
            }
        }

        var roomColumns = 0, ceilingColumns = 0, missingColumns = 0
        for k in 0..<(w * h) where room[k] {
            roomColumns += 1
            if ceiling[k] { ceilingColumns += 1 }
            if missing[k] { missingColumns += 1 }
        }
        let area = size * size
        let summary = Summary(
            roomArea: Float(roomColumns) * area,
            ceilingArea: Float(ceilingColumns) * area,
            missingArea: Float(missingColumns) * area)
        guard summary.roomArea >= 1,
              summary.ceilingArea >= minCeilingShare * summary.roomArea
        else { return nil }
        return CeilingCoverage(
            origin: origin, size: size, width: w, height: h,
            missing: missing, summary: summary)
    }

    /// The parts of `passable`. Shrunk splitSteps steps it falls apart at
    /// doorways; each 4-connected piece of at least minCoreColumns columns
    /// gets a label (1, 2, ...), and every passable column takes the label
    /// of the piece nearest to it through passable columns (breadth-first,
    /// 4 neighbours). Label 0: no part.
    private static func parts(
        _ passable: [Bool], _ w: Int, _ h: Int
    ) -> (labels: [Int32], count: Int) {
        var core = passable
        for _ in 0..<splitSteps {
            core = shrink(core, w, h)
        }
        var labels = [Int32](repeating: 0, count: w * h)
        var count: Int32 = 0
        var piece: [Int] = []
        var queue: [Int] = []
        func claim(_ j: Int) {
            if core[j] && labels[j] == 0 {
                labels[j] = count
                piece.append(j)
            }
        }
        for start in 0..<(w * h) where core[start] && labels[start] == 0 {
            count += 1
            piece.removeAll(keepingCapacity: true)
            claim(start)
            var next = 0
            while next < piece.count {
                let k = piece[next]
                next += 1
                let col = k % w, row = k / w
                if col > 0 { claim(k - 1) }
                if col < w - 1 { claim(k + 1) }
                if row > 0 { claim(k - w) }
                if row < h - 1 { claim(k + w) }
            }
            if piece.count < minCoreColumns {
                // Too small for a part: its columns join one below.
                for k in piece {
                    labels[k] = -1
                }
                count -= 1
            } else {
                queue.append(contentsOf: piece)
            }
        }
        for k in 0..<(w * h) where labels[k] < 0 {
            labels[k] = 0
        }
        func spread(_ j: Int, _ label: Int32) {
            if passable[j] && labels[j] == 0 {
                labels[j] = label
                queue.append(j)
            }
        }
        var head = 0
        while head < queue.count {
            let k = queue[head]
            head += 1
            let label = labels[k]
            let col = k % w, row = k / w
            if col > 0 { spread(k - 1, label) }
            if col < w - 1 { spread(k + 1, label) }
            if row > 0 { spread(k - w, label) }
            if row < h - 1 { spread(k + w, label) }
        }
        return (labels, Int(count))
    }

    /// Which parts are the room, by label (index 0 unused): those with at
    /// least keepShare of the scans, and always the one with the most.
    /// Without scans on any part, the part with the most ceiling columns.
    private static func keptParts(
        _ labels: [Int32], count: Int, w: Int, h: Int,
        origin: SIMD2<Float>, size: Float,
        scans: [SIMD2<Float>], ceiling: [Bool]
    ) -> [Bool] {
        var votes = [Int](repeating: 0, count: count + 1)
        for p in scans {
            let fc = ((p.x - origin.x) / size).rounded(.down)
            let fr = ((p.y - origin.y) / size).rounded(.down)
            // Also false for NaN.
            guard fc > -1, fr > -1, fc < Float(w), fr < Float(h)
            else { continue }
            if let label = nearestLabel(
                labels, w, h, col: Int(fc), row: Int(fr))
            {
                votes[label] += 1
            }
        }
        var total = 0
        for v in votes {
            total += v
        }
        if total == 0 {
            for k in 0..<(w * h) where labels[k] > 0 && ceiling[k] {
                votes[Int(labels[k])] += 1
            }
        }
        var best = 1
        for i in 1...count where votes[i] > votes[best] {
            best = i
        }
        var keep = [Bool](repeating: false, count: count + 1)
        keep[best] = true
        if total > 0 {
            let least = keepShare * Float(total)
            for i in 1...count where Float(votes[i]) >= least {
                keep[i] = true
            }
        }
        return keep
    }

    /// The label of the column at col, row, or else of the nearest
    /// labelled column at most scanReach columns away (square rings,
    /// row by row); nil if there is none.
    private static func nearestLabel(
        _ labels: [Int32], _ w: Int, _ h: Int, col: Int, row: Int
    ) -> Int? {
        for d in 0...scanReach {
            for r in (row - d)...(row + d) where r >= 0 && r < h {
                for c in (col - d)...(col + d) where c >= 0 && c < w {
                    guard max(abs(r - row), abs(c - col)) == d
                    else { continue }
                    let label = labels[r * w + c]
                    if label > 0 {
                        return Int(label)
                    }
                }
            }
        }
        return nil
    }

    /// One step of growth to the 4 neighbours.
    private static func grow(_ m: [Bool], _ w: Int, _ h: Int) -> [Bool] {
        var out = m
        for row in 0..<h {
            for col in 0..<w where !m[row * w + col] {
                let k = row * w + col
                if (col > 0 && m[k - 1]) || (col < w - 1 && m[k + 1])
                    || (row > 0 && m[k - w]) || (row < h - 1 && m[k + w])
                {
                    out[k] = true
                }
            }
        }
        return out
    }

    /// One step of shrinking: a column stays if its 4 neighbours are set
    /// (outside the grid counts as unset).
    private static func shrink(_ m: [Bool], _ w: Int, _ h: Int) -> [Bool] {
        var out = m
        for row in 0..<h {
            for col in 0..<w where m[row * w + col] {
                let k = row * w + col
                if col == 0 || col == w - 1 || row == 0 || row == h - 1
                    || !m[k - 1] || !m[k + 1] || !m[k - w] || !m[k + w]
                {
                    out[k] = false
                }
            }
        }
        return out
    }
}
