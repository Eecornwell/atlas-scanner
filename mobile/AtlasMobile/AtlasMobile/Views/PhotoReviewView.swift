import SwiftUI
import UIKit

/// The photo review: a session's iPhone photos that the export's blur
/// check leaves out or that score as blurry, to look at full size and keep
/// or leave out. Opened from the session summary (Blurry scans) and the
/// export screen. Each choice is saved at once (PhotoReview) and used by
/// the next export.
struct PhotoReviewView: View {
    let sessionDirectory: URL
    @StateObject private var model = PhotoReviewModel()
    @State private var listFilter: PhotoReviewFilter = .flagged
    @State private var opened: PhotoReviewOpen?

    private static let columns = [
        GridItem(.adaptive(minimum: 96), spacing: 8)
    ]

    var body: some View {
        Group {
            if let data = model.data {
                content(data)
            } else if model.failed {
                Text("This session has no iPhone photos.")
                    .foregroundColor(.secondary)
                    .padding()
            } else {
                VStack(spacing: 12) {
                    ProgressView(value: model.fraction)
                        .frame(maxWidth: 240)
                    Text("Checking the photos' sharpness…")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                .padding()
            }
        }
        .navigationTitle("Blurry Photos")
        .navigationBarTitleDisplayMode(.inline)
        .task { await model.load(sessionDirectory) }
        .fullScreenCover(item: $opened) { open in
            PhotoReviewDetail(
                model: model, names: open.names, start: open.start)
        }
    }

    private func content(_ data: PhotoReviewData) -> some View {
        let leftOut = model.leftOut
        let shown = data.photos.filter {
            listFilter.includes($0, leftOut: leftOut)
        }
        return ScrollView {
            VStack(alignment: .leading, spacing: 12) {
                Picker("Show", selection: $listFilter) {
                    ForEach(PhotoReviewFilter.allCases) { f in
                        Text(f.rawValue).tag(f)
                    }
                }
                .pickerStyle(.segmented)
                header(data, leftOut: leftOut)
                if shown.isEmpty {
                    Text(listFilter.emptyText)
                        .font(.callout)
                        .foregroundColor(.secondary)
                        .frame(maxWidth: .infinity)
                        .padding(.top, 24)
                } else {
                    LazyVGrid(columns: Self.columns, spacing: 12) {
                        ForEach(shown) { photo in
                            Button {
                                let names = shown.map(\.scanName)
                                let start = names.firstIndex(
                                    of: photo.scanName) ?? 0
                                opened = PhotoReviewOpen(
                                    names: names, start: start)
                            } label: {
                                PhotoReviewCell(
                                    photo: photo,
                                    leftOut: leftOut.contains(
                                        photo.scanName),
                                    choice: model.review
                                        .decisions[photo.scanName],
                                    model: model)
                            }
                            .buttonStyle(.plain)
                        }
                    }
                }
            }
            .padding()
        }
    }

    private func header(
        _ data: PhotoReviewData, leftOut: Set<String>
    ) -> some View {
        let total = data.photos.count
        let inExport = total - leftOut.count
        return VStack(alignment: .leading, spacing: 6) {
            Text("\(inExport) of \(total) photos go into the export,"
                 + " \(leftOut.count) are left out.")
                .font(.subheadline)
            Text(ruleText(data))
                .font(.caption)
                .foregroundColor(.secondary)
            Text(choiceText)
                .font(.caption)
                .foregroundColor(.secondary)
            if let error = model.saveError {
                Label(error, systemImage: "exclamationmark.triangle")
                    .font(.caption)
                    .foregroundColor(.red)
            }
        }
    }

    private func ruleText(_ data: PhotoReviewData) -> String {
        let lowKept = data.photos.filter {
            $0.lowScore && $0.autoReason == nil
        }.count
        var s = "Flagged: photos the export's blur check leaves out"
        s += String(
            format: " (predicted motion blur over %.1f px, or a sharpness"
                + " score under %.0f where there's no motion estimate)",
            data.blurLimit, COLMAPExporter.blurThreshold)
        s += ", and photos with a low score (the summary's Blurry scans)."
        if lowKept > 0 {
            s += " \(lowKept) of these have little motion blur and stay in:"
            s += " plain walls and smooth surfaces score low too."
        }
        s += " Under each photo: its motion blur and its score."
        return s
    }

    private var choiceText: String {
        let choices = Array(model.review.decisions.values)
        guard !choices.isEmpty else {
            return "Tap a photo to see it full size, then keep it or leave"
                + " it out. Choices apply at the next export (Export or"
                + " Rebuild on the export screen)."
        }
        let kept = choices.filter { $0 == .keep }.count
        return "Your choices: \(kept) kept, \(choices.count - kept) left"
            + " out. They apply at the next export (Export or Rebuild"
            + " on the export screen)."
    }

    /// "6.2 px · 180": predicted motion blur and sharpness score.
    static func numbers(_ p: PhotoReviewData.Photo) -> String {
        var parts: [String] = []
        if let px = p.blurPx {
            parts.append(String(format: "%.1f px", px))
        }
        if let score = p.score {
            parts.append(String(format: "%.0f", score))
        }
        return parts.isEmpty ? "–" : parts.joined(separator: " · ")
    }
}

/// Which photos the review grid shows.
enum PhotoReviewFilter: String, CaseIterable, Identifiable {
    case flagged = "Flagged"
    case leftOut = "Left Out"
    case all = "All"

    var id: String { rawValue }

    func includes(
        _ photo: PhotoReviewData.Photo, leftOut: Set<String>
    ) -> Bool {
        switch self {
        case .flagged: return photo.flagged
        case .leftOut: return leftOut.contains(photo.scanName)
        case .all: return true
        }
    }

    var emptyText: String {
        switch self {
        case .flagged: return "No photo is flagged as blurry."
        case .leftOut: return "No photo is left out."
        case .all: return "No photos."
        }
    }
}

/// The photos the full-size view steps through, and the first one shown.
struct PhotoReviewOpen: Identifiable {
    let names: [String]
    let start: Int

    var id: String { names.indices.contains(start) ? names[start] : "" }
}

/// Loads a session's photo review and keeps the user's choices, saving
/// each one at once.
@MainActor
final class PhotoReviewModel: ObservableObject {
    @Published private(set) var data: PhotoReviewData?
    @Published private(set) var review = PhotoReview()
    @Published private(set) var fraction: Double = 0
    @Published private(set) var failed = false
    @Published private(set) var saveError: String?
    private var byName: [String: PhotoReviewData.Photo] = [:]
    private var session: URL?
    private var started = false
    private let cache: NSCache<NSURL, UIImage> = {
        let cache = NSCache<NSURL, UIImage>()
        cache.countLimit = 200
        return cache
    }()

    func load(_ session: URL) async {
        guard !started else { return }
        started = true
        self.session = session
        review = PhotoReview.load(sessionDirectory: session)
        let result = await Task.detached(
            priority: .userInitiated
        ) { () -> PhotoReviewData? in
            PhotoReviewData.make(session: session) { fraction in
                // Updates can arrive out of order: only forward.
                Task { @MainActor in
                    if fraction > self.fraction {
                        self.fraction = fraction
                    }
                }
            }
        }.value
        var names: [String: PhotoReviewData.Photo] = [:]
        for photo in result?.photos ?? [] {
            names[photo.scanName] = photo
        }
        byName = names
        data = result
        failed = result == nil
    }

    func photo(named name: String) -> PhotoReviewData.Photo? {
        byName[name]
    }

    /// Scan names the next export leaves out: the blur check's choice
    /// unless the user made one; none if that would leave out every photo
    /// (the export then keeps them all).
    var leftOut: Set<String> {
        guard let data else { return [] }
        var out = Set<String>()
        for photo in data.photos {
            switch review.decisions[photo.scanName] {
            case .keep?:
                break
            case .drop?:
                out.insert(photo.scanName)
            case nil:
                if photo.autoReason != nil {
                    out.insert(photo.scanName)
                }
            }
        }
        return out.count == data.photos.count ? [] : out
    }

    /// Saves a choice for one photo; nil goes back to the blur check's.
    func set(_ decision: PhotoReview.Decision?, for name: String) {
        guard let session else { return }
        var next = review
        next.decisions[name] = decision
        do {
            try next.save(sessionDirectory: session)
            review = next
            saveError = nil
        } catch {
            saveError = "The choice wasn't saved: "
                + error.localizedDescription
        }
    }

    /// A small picture of the photo for the grid, made off the main
    /// thread and kept for a while.
    func thumbnail(_ url: URL) async -> UIImage? {
        let key = url as NSURL
        if let hit = cache.object(forKey: key) {
            return hit
        }
        let image = await Task.detached(priority: .utility) {
            PhotoReviewData.thumbnail(url, maxSide: 300)
        }.value
        if let image {
            cache.setObject(image, forKey: key)
        }
        return image
    }
}

/// A photo in the review grid: the picture, whether the next export takes
/// it (green tick) or leaves it out (red cross), and its blur numbers.
private struct PhotoReviewCell: View {
    let photo: PhotoReviewData.Photo
    let leftOut: Bool
    let choice: PhotoReview.Decision?
    let model: PhotoReviewModel
    @State private var image: UIImage?

    var body: some View {
        VStack(alignment: .leading, spacing: 3) {
            Color.secondary.opacity(0.15)
                .aspectRatio(3.0 / 4.0, contentMode: .fit)
                .overlay {
                    if let image {
                        Image(uiImage: image)
                            .resizable()
                            .scaledToFill()
                    }
                }
                .clipShape(RoundedRectangle(cornerRadius: 6))
                .overlay {
                    RoundedRectangle(cornerRadius: 6)
                        .stroke(leftOut ? Color.red : Color.clear,
                                lineWidth: 3)
                }
                .overlay(alignment: .topTrailing) {
                    Image(systemName: leftOut ? "xmark" : "checkmark")
                        .font(.caption2.weight(.bold))
                        .foregroundColor(.white)
                        .padding(5)
                        .background(Circle().fill(
                            leftOut ? Color.red : Color.green))
                        .padding(4)
                }
            Text(PhotoReviewView.numbers(photo))
                .font(.caption2.monospacedDigit())
                .foregroundColor(.secondary)
                .lineLimit(1)
                .minimumScaleFactor(0.7)
            if let choice {
                Text(choice == .keep ? "You kept it" : "You left it out")
                    .font(.caption2)
                    .foregroundColor(.accentColor)
            }
        }
        .contentShape(Rectangle())
        .task(id: photo.url) {
            image = await model.thumbnail(photo.url)
        }
    }
}

/// One photo at full size: pinch or double-tap to check its sharpness,
/// then keep it or leave it out, which moves on to the next photo.
struct PhotoReviewDetail: View {
    @ObservedObject var model: PhotoReviewModel
    let names: [String]
    @State private var index: Int
    @Environment(\.dismiss) private var dismiss

    init(model: PhotoReviewModel, names: [String], start: Int) {
        _model = ObservedObject(wrappedValue: model)
        self.names = names
        let last = max(0, names.count - 1)
        _index = State(initialValue: min(max(0, start), last))
    }

    var body: some View {
        VStack(spacing: 0) {
            HStack {
                Button("Done") { dismiss() }
                Spacer()
                Text("\(index + 1) of \(names.count)")
                    .font(.subheadline.monospacedDigit())
                Spacer()
                // As wide as Done, so the count stays in the middle.
                Button("Done") {}
                    .hidden()
            }
            .padding()
            if let photo = current {
                ZoomablePhoto(url: photo.url)
                controls(photo)
            } else {
                Spacer()
            }
        }
        .foregroundColor(.white)
        .background(Color.black.ignoresSafeArea())
    }

    private var current: PhotoReviewData.Photo? {
        guard names.indices.contains(index) else { return nil }
        return model.photo(named: names[index])
    }

    private func controls(_ photo: PhotoReviewData.Photo) -> some View {
        let out = model.leftOut.contains(photo.scanName)
        let choice = model.review.decisions[photo.scanName]
        return VStack(alignment: .leading, spacing: 10) {
            HStack {
                Text(photo.scanName)
                    .font(.subheadline.weight(.semibold))
                Spacer()
                Text(out ? "Left out" : "In the export")
                    .font(.subheadline.weight(.semibold))
                    .foregroundColor(out ? Color.red : Color.green)
            }
            Text(detailText(photo, choice: choice))
                .font(.caption)
                .foregroundColor(Color.white.opacity(0.75))
                .fixedSize(horizontal: false, vertical: true)
            HStack(spacing: 10) {
                Button {
                    move(-1)
                } label: {
                    Image(systemName: "chevron.left")
                        .frame(width: 32, height: 32)
                }
                .disabled(index == 0)
                Button {
                    decide(.drop, photo)
                } label: {
                    Text("Leave Out")
                        .frame(maxWidth: .infinity)
                }
                .buttonStyle(.borderedProminent)
                .tint(.red)
                Button {
                    decide(.keep, photo)
                } label: {
                    Text("Keep")
                        .frame(maxWidth: .infinity)
                }
                .buttonStyle(.borderedProminent)
                .tint(.green)
                Button {
                    move(1)
                } label: {
                    Image(systemName: "chevron.right")
                        .frame(width: 32, height: 32)
                }
                .disabled(index + 1 >= names.count)
            }
            if choice != nil {
                Button("Use the blur check's choice") {
                    model.set(nil, for: photo.scanName)
                }
                .font(.caption)
            }
        }
        .padding()
    }

    private func detailText(
        _ p: PhotoReviewData.Photo, choice: PhotoReview.Decision?
    ) -> String {
        let limit = model.data?.blurLimit ?? COLMAPExporter.iphoneMaxBlurPx
        var s: String
        if let px = p.blurPx {
            s = String(
                format: "Predicted motion blur %.1f px (limit %.1f px).",
                px, limit)
        } else {
            s = "No motion-blur estimate."
        }
        if let score = p.score {
            s += String(
                format: " Sharpness score %.0f (low under %.0f).",
                score, COLMAPExporter.blurThreshold)
        }
        if let reason = p.autoReason {
            s += " The blur check leaves it out (\(reason))."
        } else {
            s += " The blur check keeps it."
        }
        switch choice {
        case .keep?:
            s += " You kept it."
        case .drop?:
            s += " You left it out."
        case nil:
            break
        }
        return s + " Pinch or double-tap to zoom in."
    }

    /// Saves the choice and moves on to the next photo.
    private func decide(
        _ decision: PhotoReview.Decision, _ photo: PhotoReviewData.Photo
    ) {
        model.set(decision, for: photo.scanName)
        move(1)
    }

    private func move(_ step: Int) {
        let next = index + step
        guard names.indices.contains(next) else { return }
        index = next
    }
}

/// A photo that can be pinched up to 8×, dragged while zoomed and
/// double-tapped to zoom in on a point or back out. It shows the photo at
/// full size (rgb.jpg is 1440 × 1920), to judge its sharpness.
struct ZoomablePhoto: UIViewRepresentable {
    let url: URL

    func makeUIView(context: Context) -> PhotoZoomView {
        let view = PhotoZoomView(frame: .zero)
        view.show(url)
        return view
    }

    func updateUIView(_ view: PhotoZoomView, context: Context) {
        view.show(url)
    }
}

/// ZoomablePhoto's scroll view.
final class PhotoZoomView: UIScrollView, UIScrollViewDelegate {
    private let imageView = UIImageView()
    private var shown: URL?

    override init(frame: CGRect) {
        super.init(frame: frame)
        delegate = self
        minimumZoomScale = 1
        maximumZoomScale = 8
        showsHorizontalScrollIndicator = false
        showsVerticalScrollIndicator = false
        contentInsetAdjustmentBehavior = .never
        backgroundColor = .black
        imageView.contentMode = .scaleAspectFit
        addSubview(imageView)
        let doubleTap = UITapGestureRecognizer(
            target: self, action: #selector(zoomByTap(_:)))
        doubleTap.numberOfTapsRequired = 2
        addGestureRecognizer(doubleTap)
    }

    required init?(coder: NSCoder) {
        fatalError("PhotoZoomView is made in code")
    }

    /// Shows the photo at `url` unzoomed, decoded off the main thread.
    func show(_ url: URL) {
        guard url != shown else { return }
        shown = url
        setZoomScale(1, animated: false)
        imageView.image = nil
        Task { [weak self] in
            let image = await Task.detached(priority: .userInitiated) {
                UIImage(contentsOfFile: url.path)?.preparingForDisplay()
            }.value
            guard let self, self.shown == url else { return }
            self.imageView.image = image
        }
    }

    override func layoutSubviews() {
        super.layoutSubviews()
        // Unzoomed, the photo fills the view (aspect fit).
        if zoomScale == 1, imageView.frame.size != bounds.size {
            imageView.frame = CGRect(origin: .zero, size: bounds.size)
            contentSize = bounds.size
        }
    }

    func viewForZooming(in scrollView: UIScrollView) -> UIView? {
        imageView
    }

    @objc private func zoomByTap(_ tap: UITapGestureRecognizer) {
        if zoomScale > 1.01 {
            setZoomScale(1, animated: true)
            return
        }
        let point = tap.location(in: imageView)
        let width = bounds.width / 3
        let height = bounds.height / 3
        zoom(to: CGRect(
            x: point.x - width / 2, y: point.y - height / 2,
            width: width, height: height), animated: true)
    }
}
