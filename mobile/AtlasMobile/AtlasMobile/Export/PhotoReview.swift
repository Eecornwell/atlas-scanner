import Foundation
import ImageIO
import UIKit

/// The user's choices from the photo review (PhotoReviewView): iPhone
/// photos to keep although the export's blur check leaves them out, and
/// photos to leave out although it keeps them. Saved in the session folder
/// as photo_review.json, so Share Session sends it along. COLMAPExporter
/// applies it after its blur check, at the next export.
struct PhotoReview: Codable, Equatable {
    enum Decision: String, Codable {
        case keep
        case drop
    }

    static let fileName = "photo_review.json"

    var version = 1
    /// Scan name (e.g. scan_012) to choice. A photo without one follows
    /// the blur check.
    var decisions: [String: Decision] = [:]

    /// The saved choices; none if the file is missing or unreadable.
    static func load(sessionDirectory: URL) -> PhotoReview {
        let url = sessionDirectory.appendingPathComponent(fileName)
        guard let data = try? Data(contentsOf: url),
              let review = try? JSONDecoder().decode(
                  PhotoReview.self, from: data)
        else { return PhotoReview() }
        return review
    }

    /// Writes the file, or removes it when there are no choices.
    func save(sessionDirectory: URL) throws {
        let url = sessionDirectory.appendingPathComponent(Self.fileName)
        let fm = FileManager.default
        guard !decisions.isEmpty else {
            if fm.fileExists(atPath: url.path) {
                try fm.removeItem(at: url)
            }
            return
        }
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        try encoder.encode(self).write(to: url, options: .atomic)
    }
}

/// A session's iPhone photos for the photo review, checked for blur as
/// the export checks them (COLMAPExporter.blurScore, predictedBlurPx,
/// iphoneBlurLimit and iphoneBlurReason), so the review shows what the
/// export does.
struct PhotoReviewData: Sendable {
    struct Photo: Identifiable, Sendable {
        let scanName: String
        let url: URL
        /// Sharpness score (Laplacian variance of the photo at 320 px,
        /// COLMAPExporter.blurScore); nil if the photo can't be read.
        let score: Float?
        /// Predicted motion blur in pixels; nil without an estimate.
        let blurPx: Float?
        /// Why the blur check leaves the photo out; nil if it keeps it.
        let autoReason: String?

        var id: String { scanName }

        /// A score under COLMAPExporter.blurThreshold: what the session
        /// summary and the capture screen count as a blurry scan
        /// (CoverageMap).
        var lowScore: Bool {
            score.map { $0 < COLMAPExporter.blurThreshold } ?? false
        }

        /// Left out by the blur check, or counted as blurry.
        var flagged: Bool { autoReason != nil || lowScore }
    }

    let photos: [Photo]
    /// The session's motion-blur limit and median, px.
    let blurLimit: Float
    let blurMedian: Float
    /// Photos with a motion-blur estimate.
    let estimated: Int

    /// Scores the session's photos, several at a time; call it off the
    /// main thread. `progress` gets the share done (0...1) on the scoring
    /// threads. Nil if the session has no iPhone photo.
    static func make(
        session: URL, progress: ((Double) -> Void)? = nil
    ) -> PhotoReviewData? {
        let fm = FileManager.default
        // The scans export() gets, in its order (it takes the photo
        // width from the first).
        let scans = DataRecorder(sessionDirectory: session)
            .buildExportData(sessionDirectory: session)
        guard let first = scans.first else { return nil }
        let withPhoto = scans.filter { scan in
            guard let url = scan.iphoneImageURL else { return false }
            return fm.fileExists(atPath: url.path)
        }
        guard !withPhoto.isEmpty else { return nil }
        let trajectory = COLMAPExporter.loadTrajectory(
            sessionDirectory: session)
        let imgW = COLMAPExporter.landscapeImageWidth(first)

        let n = withPhoto.count
        let store = PhotoScoreStore(count: n)
        let counter = ExportWorkCounter(total: n, every: max(1, n / 50))
        // Small images: a few threads, little memory.
        let cores = ProcessInfo.processInfo.activeProcessorCount
        let workers = min(4, max(1, cores))
        ExportWork.run(count: n, workers: workers) { i in
            let scan = withPhoto[i]
            let score = scan.iphoneImageURL.flatMap {
                COLMAPExporter.blurScore(imageURL: $0)
            }
            let blur = COLMAPExporter.predictedBlurPx(
                scan: scan, trajectory: trajectory, imgW: imgW)
            store.set(i, score: score, blurPx: blur)
            if let done = counter.finish() {
                progress?(Double(done) / Double(n))
            }
        }

        let scores = store.scores()
        let blurs = store.blurs()
        let (limit, median) = COLMAPExporter.iphoneBlurLimit(blurs)
        var photos: [Photo] = []
        photos.reserveCapacity(n)
        for (i, scan) in withPhoto.enumerated() {
            guard let url = scan.iphoneImageURL else { continue }
            photos.append(Photo(
                scanName: scan.scanName, url: url,
                score: scores[i], blurPx: blurs[i],
                autoReason: COLMAPExporter.iphoneBlurReason(
                    score: scores[i], blurPx: blurs[i], limit: limit)))
        }
        return PhotoReviewData(
            photos: photos, blurLimit: limit, blurMedian: median,
            estimated: blurs.compactMap { $0 }.count)
    }

    /// The photo at most `maxSide` pixels on its long side, decoded at
    /// that size (ImageIO), for the review grid.
    static func thumbnail(_ url: URL, maxSide: Int) -> UIImage? {
        let options: [CFString: Any] = [
            kCGImageSourceCreateThumbnailFromImageAlways: true,
            kCGImageSourceCreateThumbnailWithTransform: true,
            kCGImageSourceThumbnailMaxPixelSize: maxSide,
            kCGImageSourceShouldCacheImmediately: true,
        ]
        guard let source = CGImageSourceCreateWithURL(url as CFURL, nil),
              let image = CGImageSourceCreateThumbnailAtIndex(
                  source, 0, options as CFDictionary)
        else { return nil }
        return UIImage(cgImage: image)
    }
}

/// The scores of a PhotoReviewData.make run, written by the scoring
/// threads.
private final class PhotoScoreStore: @unchecked Sendable {
    private let lock = NSLock()
    private var score: [Float?]
    private var blur: [Float?]

    init(count: Int) {
        score = [Float?](repeating: nil, count: count)
        blur = [Float?](repeating: nil, count: count)
    }

    func set(_ index: Int, score s: Float?, blurPx b: Float?) {
        lock.lock()
        score[index] = s
        blur[index] = b
        lock.unlock()
    }

    func scores() -> [Float?] {
        lock.lock()
        defer { lock.unlock() }
        return score
    }

    func blurs() -> [Float?] {
        lock.lock()
        defer { lock.unlock() }
        return blur
    }
}
