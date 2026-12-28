import SwiftUI

/// The sessions on the phone, newest first, each with a thumbnail of one
/// of its photos. Tap a session to see its summary, point cloud and
/// footprint.
/// Swipe left on a session, or touch and hold it, to name, export or
/// delete it.
struct SessionListView: View {
    @EnvironmentObject var sessionManager: CaptureSessionManager
    @State private var sessions: [SessionSummary] = []
    @State private var isLoading = true
    @State private var exporting: SessionSummary?
    @State private var renaming: SessionSummary?
    @State private var nameDraft = ""
    @State private var deleting: SessionSummary?
    @State private var confirmDeleteEmpty = false

    var body: some View {
        List {
            if !emptySessions.isEmpty {
                Section {
                    Button(role: .destructive) {
                        confirmDeleteEmpty = true
                    } label: {
                        Label(deleteEmptyTitle, systemImage: "trash")
                    }
                } footer: {
                    Text(Self.emptyFooter)
                }
            }

            Section {
                if sessions.isEmpty {
                    Text(isLoading ? "Loading…" : "No sessions yet")
                        .foregroundColor(.secondary)
                } else {
                    ForEach(sessions) { session in
                        row(session)
                            .contextMenu { menu(for: session) }
                            .swipeActions(
                                edge: .trailing, allowsFullSwipe: false
                            ) {
                                // No destructive role: with one, the row
                                // disappears before the delete is confirmed.
                                Button {
                                    deleting = session
                                } label: {
                                    Label("Delete", systemImage: "trash")
                                }
                                .tint(.red)
                                Button {
                                    startRenaming(session)
                                } label: {
                                    Label("Name", systemImage: "pencil")
                                }
                                .tint(.blue)
                            }
                    }
                }
            }
        }
        .navigationTitle("Sessions")
        .task { await reload() }
        .sheet(item: $exporting, onDismiss: {
            Task { await reload() }
        }) { session in
            SessionExportView(sessionDirectory: session.url)
        }
        .alert("Name Session", isPresented: isRenaming) {
            TextField("Name, e.g. Kitchen", text: $nameDraft)
                .textInputAutocapitalization(.words)
            Button("Save") { saveName() }
            Button("Cancel", role: .cancel) { renaming = nil }
        } message: {
            Text(renaming?.folderName ?? "")
        }
        .confirmationDialog(
            "Delete this session?",
            isPresented: isDeleting,
            titleVisibility: .visible,
            presenting: deleting
        ) { session in
            Button("Delete", role: .destructive) {
                delete([session])
            }
        } message: { session in
            Text("\(session.title): \(session.scanText), \(session.formattedSize). This can't be undone.")
        }
        .confirmationDialog(
            deleteEmptyTitle + "?",
            isPresented: $confirmDeleteEmpty,
            titleVisibility: .visible
        ) {
            Button("Delete", role: .destructive) {
                delete(emptySessions)
            }
        } message: {
            Text("They have no scans. This can't be undone.")
        }
    }

    /// Tapping a session opens its summary, point cloud and footprint
    /// (SessionViewerView); not the session being captured or one
    /// without scans.
    @ViewBuilder
    private func row(_ session: SessionSummary) -> some View {
        if session.scanCount > 0 && !isActive(session) {
            NavigationLink {
                SessionViewerView(sessionDirectory: session.url)
            } label: {
                SessionRow(session: session)
            }
        } else {
            SessionRow(session: session)
        }
    }

    @ViewBuilder
    private func menu(for session: SessionSummary) -> some View {
        Button {
            exporting = session
        } label: {
            Label("Export / Process", systemImage: "square.and.arrow.up")
        }
        Button {
            startRenaming(session)
        } label: {
            Label("Name", systemImage: "pencil")
        }
        Button(role: .destructive) {
            deleting = session
        } label: {
            Label("Delete", systemImage: "trash")
        }
    }

    // MARK: - Sessions without scans

    private static let emptyFooter = "Calibration runs and sessions ended before the first scan have nothing to export. New ones are deleted when they end."

    private var emptySessions: [SessionSummary] {
        sessions.filter { $0.scanCount == 0 && !isActive($0) }
    }

    private var deleteEmptyTitle: String {
        let n = emptySessions.count
        let bytes = emptySessions.reduce(Int64(0)) { $0 + $1.sizeBytes }
        let size = ByteCountFormatter.string(
            fromByteCount: bytes, countStyle: .file)
        let noun = n == 1 ? "session" : "sessions"
        return "Delete \(n) \(noun) without scans (\(size))"
    }

    // MARK: - Actions

    private var isRenaming: Binding<Bool> {
        Binding(
            get: { renaming != nil },
            set: { if !$0 { renaming = nil } })
    }

    private var isDeleting: Binding<Bool> {
        Binding(
            get: { deleting != nil },
            set: { if !$0 { deleting = nil } })
    }

    private func startRenaming(_ session: SessionSummary) {
        nameDraft = session.displayName ?? ""
        renaming = session
    }

    private func saveName() {
        guard let session = renaming else { return }
        renaming = nil
        SessionDirectory.setName(nameDraft, of: session.url)
        if let i = sessions.firstIndex(where: { $0.id == session.id }) {
            sessions[i].displayName = SessionDirectory.name(of: session.url)
        }
    }

    /// The session being captured now (never deleted from here).
    private func isActive(_ session: SessionSummary) -> Bool {
        sessionManager.isSessionActive
            && sessionManager.sessionDirectory?.standardizedFileURL
                == session.url.standardizedFileURL
    }

    private func delete(_ list: [SessionSummary]) {
        deleting = nil
        let urls = list.filter { !isActive($0) }.map(\.url)
        guard !urls.isEmpty else { return }
        sessions.removeAll { s in urls.contains(s.url) }
        // "Process Last Session" on the home screen opens this folder.
        if let last = sessionManager.sessionDirectory?.standardizedFileURL,
           urls.contains(where: { $0.standardizedFileURL == last })
        {
            sessionManager.sessionDirectory = nil
        }
        Task {
            // A session is about 1,000 files: off the main thread.
            await Task.detached(priority: .userInitiated) {
                for url in urls {
                    SessionDirectory.delete(url)
                }
            }.value
            await reload()
        }
    }

    private func reload() async {
        let loaded = await Task.detached(
            priority: .userInitiated
        ) { () -> [SessionSummary] in
            // Old share zips don't show in the list, but each takes as
            // much space as its session.
            SessionDirectory.removeShareZips()
            return SessionSummary.loadAll()
        }.value
        sessions = loaded
        isLoading = false
    }
}

// MARK: - Row

private struct SessionRow: View {
    let session: SessionSummary

    var body: some View {
        HStack(spacing: 12) {
            SessionThumbnail(
                url: session.url, hasScans: session.scanCount > 0)
            VStack(alignment: .leading, spacing: 3) {
                Text(session.title)
                    .font(.headline)
                    .lineLimit(1)
                if session.displayName != nil {
                    Text(session.folderName)
                        .font(.caption2)
                        .foregroundColor(.secondary)
                        .lineLimit(1)
                }
                Text(session.details)
                    .font(.caption)
                    .foregroundColor(
                        session.scanCount == 0 ? .orange : .secondary)
                    .lineLimit(1)
                    .minimumScaleFactor(0.8)
            }
        }
        .padding(.vertical, 2)
    }
}

/// A photo of the session (SessionDirectory.thumbnail), loaded in the
/// background; made from the session's scans the first time.
private struct SessionThumbnail: View {
    let url: URL
    let hasScans: Bool
    @State private var image: UIImage?

    var body: some View {
        ZStack {
            Color.secondary.opacity(0.15)
            if let image {
                Image(uiImage: image)
                    .resizable()
                    .scaledToFill()
                    .frame(width: 54, height: 72)
                    .clipped()
            } else {
                Image(systemName: hasScans ? "photo" : "tray")
                    .foregroundColor(.secondary)
            }
        }
        .frame(width: 54, height: 72)
        .clipShape(RoundedRectangle(cornerRadius: 6))
        .task(id: url) {
            guard hasScans else { return }
            let session = url
            image = await Task.detached(priority: .utility) {
                SessionDirectory.thumbnail(of: session)
            }.value
        }
    }
}

// MARK: - Model

private struct SessionSummary: Identifiable {
    let url: URL
    let folderName: String
    /// The name the user gave it (SessionDirectory.name).
    var displayName: String?
    let scanCount: Int
    let created: Date
    let sizeBytes: Int64

    var id: String { url.path }

    var title: String { displayName ?? folderName }

    var scanText: String {
        "\(scanCount) scan\(scanCount == 1 ? "" : "s")"
    }

    var details: String {
        "\(scanText) · \(formattedDate) · \(formattedSize)"
    }

    var formattedDate: String {
        created.formatted(date: .abbreviated, time: .shortened)
    }

    var formattedSize: String {
        ByteCountFormatter.string(fromByteCount: sizeBytes, countStyle: .file)
    }

    /// Every session folder, newest first. Reads the folders: call it off
    /// the main thread.
    static func loadAll() -> [SessionSummary] {
        SessionDirectory.listSessions().map { url in
            let created = (try? url.resourceValues(
                forKeys: [.creationDateKey]).creationDate) ?? .distantPast
            return SessionSummary(
                url: url,
                folderName: url.lastPathComponent,
                displayName: SessionDirectory.name(of: url),
                scanCount: SessionDirectory.scanCount(of: url),
                created: created,
                sizeBytes: directorySize(url))
        }
    }

    private static func directorySize(_ url: URL) -> Int64 {
        guard let enumerator = FileManager.default.enumerator(
            at: url, includingPropertiesForKeys: [.fileSizeKey], options: [.skipsHiddenFiles]
        ) else { return 0 }
        return enumerator.compactMap { ($0 as? URL).flatMap {
            try? $0.resourceValues(forKeys: [.fileSizeKey]).fileSize
        }}.reduce(0) { $0 + Int64($1) }
    }
}
