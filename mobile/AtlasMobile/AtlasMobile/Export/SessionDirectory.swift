import Foundation
import ImageIO
import UIKit

/// The session folders: creating, listing, naming, thumbnails and deleting.
///
/// Sessions are folders directly in the app's Documents folder. With
/// UIFileSharingEnabled, Finder (Mac) and Apple Devices or iTunes (Windows)
/// show that folder when the iPhone is connected by USB, and they list only
/// its top level, so each session can be copied to the computer on its own.
/// The shared masks/, multi_camera.json/yaml and color_profile.json stay in
/// Documents/atlas_sessions, where the sessions were before build 12l
/// (moveSessionsToDocuments).
///
/// A session's name and thumbnail are hidden files in its folder
/// (.session_info.json, .thumbnail.jpg). ZipWriter skips hidden files; a
/// folder copied over USB has them, and the processing ignores them. The
/// name goes into the share zip's file name (shareZipURL).
enum SessionDirectory {
    /// Where sessions are created.
    static var documentsDirectory: URL {
        FileManager.default.urls(
            for: .documentDirectory, in: .userDomainMask
        ).first!
    }

    /// Documents/atlas_sessions: the shared masks/, multi_camera.json/yaml
    /// and color_profile.json, and sessions made before build 12l that
    /// couldn't be moved.
    static var legacySessionsDirectory: URL {
        documentsDirectory.appendingPathComponent("atlas_sessions")
    }

    static func create() -> URL {
        let formatter = DateFormatter()
        formatter.dateFormat = "yyyy-MM-dd_HH-mm-ss"
        let sessionName = "session_\(formatter.string(from: Date()))"
        let sessionDir = documentsDirectory.appendingPathComponent(sessionName)

        try? FileManager.default.createDirectory(
            at: sessionDir,
            withIntermediateDirectories: true
        )

        return sessionDir
    }

    /// Every session folder, newest first.
    static func listSessions() -> [URL] {
        let sessions = sessionFolders(in: documentsDirectory)
            + sessionFolders(in: legacySessionsDirectory)
        return sessions.sorted { a, b in
            let aDate = (try? a.resourceValues(forKeys: [.creationDateKey]).creationDate) ?? .distantPast
            let bDate = (try? b.resourceValues(forKeys: [.creationDateKey]).creationDate) ?? .distantPast
            return aDate > bDate
        }
    }

    /// Moves the sessions in Documents/atlas_sessions (before build 12l)
    /// to Documents, so they show up on their own over USB. A move in the
    /// same folder tree only renames, so it's quick; a session whose name
    /// is already taken stays where it is (listSessions lists both).
    /// Called once at launch, before anything lists sessions.
    static func moveSessionsToDocuments() {
        let fm = FileManager.default
        for old in sessionFolders(in: legacySessionsDirectory) {
            let destination = documentsDirectory.appendingPathComponent(
                old.lastPathComponent)
            guard !fm.fileExists(atPath: destination.path) else { continue }
            do {
                try fm.moveItem(at: old, to: destination)
            } catch {
                print("[Sessions] could not move \(old.lastPathComponent): \(error.localizedDescription)")
            }
        }
    }

    /// The session_ folders directly in `dir`.
    private static func sessionFolders(in dir: URL) -> [URL] {
        guard let contents = try? FileManager.default.contentsOfDirectory(
            at: dir,
            includingPropertiesForKeys: [.isDirectoryKey, .creationDateKey],
            options: [.skipsHiddenFiles]
        ) else { return [] }

        return contents.filter { url in
            let isDir = (try? url.resourceValues(
                forKeys: [.isDirectoryKey]
            ).isDirectory) ?? false
            return isDir
                && url.lastPathComponent.hasPrefix("session_")
        }
    }

    // MARK: - Scans

    /// The saved scans of a session: its raw/iphone/scan_NNN folders, as
    /// the export reads them.
    static func scanNames(of session: URL) -> [String] {
        let dir = session.appendingPathComponent("raw/iphone")
        let names = (try? FileManager.default.contentsOfDirectory(
            atPath: dir.path)) ?? []
        return names.filter { $0.hasPrefix("scan_") }.sorted()
    }

    static func scanCount(of session: URL) -> Int {
        scanNames(of: session).count
    }

    // MARK: - Name

    private static let infoFileName = ".session_info.json"
    static let maxNameLength = 60

    private struct Info: Codable {
        var name: String?
    }

    /// The name the user gave the session, nil if none.
    static func name(of session: URL) -> String? {
        let url = session.appendingPathComponent(infoFileName)
        guard let data = try? Data(contentsOf: url),
              let info = try? JSONDecoder().decode(Info.self, from: data),
              let name = info.name?.trimmingCharacters(
                  in: .whitespacesAndNewlines),
              !name.isEmpty
        else { return nil }
        return name
    }

    /// Names the session; an empty name removes the name.
    static func setName(_ name: String, of session: URL) {
        let url = session.appendingPathComponent(infoFileName)
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty else {
            try? FileManager.default.removeItem(at: url)
            return
        }
        let info = Info(name: String(trimmed.prefix(maxNameLength)))
        if let data = try? JSONEncoder().encode(info) {
            try? data.write(to: url, options: .atomic)
        }
    }

    // MARK: - Thumbnail

    private static let thumbnailFileName = ".thumbnail.jpg"
    /// Long side of the thumbnail in pixels: sharp at 80 pt on a 3x screen.
    static let thumbnailPixels = 240

    /// The session's thumbnail, made and saved on first use. Nil for a
    /// session without a readable scan photo. Reads files: call it off the
    /// main thread.
    static func thumbnail(of session: URL) -> UIImage? {
        let url = session.appendingPathComponent(thumbnailFileName)
        if let data = try? Data(contentsOf: url),
           let image = UIImage(data: data)
        {
            return image
        }
        return makeThumbnail(of: session).map { UIImage(cgImage: $0) }
    }

    /// Makes the thumbnail from the photo (rgb.jpg) of the middle scan,
    /// or the nearest scan with a readable photo, and saves it. Decodes at
    /// thumbnail size (ImageIO), not the full photo.
    @discardableResult
    static func makeThumbnail(of session: URL) -> CGImage? {
        let scans = scanNames(of: session)
        guard !scans.isEmpty else { return nil }
        let middle = scans.count / 2
        // The middle scan first, then outwards from it.
        let order = scans.indices.sorted {
            abs($0 - middle) < abs($1 - middle)
        }
        let options: [CFString: Any] = [
            kCGImageSourceCreateThumbnailFromImageAlways: true,
            kCGImageSourceCreateThumbnailWithTransform: true,
            kCGImageSourceThumbnailMaxPixelSize: thumbnailPixels,
            kCGImageSourceShouldCacheImmediately: true,
        ]
        let iphone = session.appendingPathComponent("raw/iphone")
        for i in order.prefix(5) {
            let photo = iphone.appendingPathComponent(scans[i])
                .appendingPathComponent("rgb.jpg")
            guard let source = CGImageSourceCreateWithURL(
                      photo as CFURL, nil),
                  let image = CGImageSourceCreateThumbnailAtIndex(
                      source, 0, options as CFDictionary)
            else { continue }
            let url = session.appendingPathComponent(thumbnailFileName)
            // A small picture for the session list only, not an image for
            // the processing.
            if let out = CGImageDestinationCreateWithURL(
                url as CFURL, "public.jpeg" as CFString, 1, nil)
            {
                let quality: [CFString: Any] = [
                    kCGImageDestinationLossyCompressionQuality: 0.85
                ]
                CGImageDestinationAddImage(
                    out, image, quality as CFDictionary)
                CGImageDestinationFinalize(out)
            }
            return image
        }
        return nil
    }

    // MARK: - Share zip

    /// Where Share Session writes the session's zip (the temp folder). A
    /// named session's zip starts with its name, e.g.
    /// Kitchen_session_2026-12-03_09-44-33.zip. Inside, the folder keeps its
    /// session_ name, so processing is unchanged.
    static func shareZipURL(for session: URL) -> URL {
        var file = session.lastPathComponent
        if let name = name(of: session) {
            let safe = fileNameSafe(name)
            if !safe.isEmpty {
                file = safe + "_" + file
            }
        }
        return FileManager.default.temporaryDirectory
            .appendingPathComponent(file + ".zip")
    }

    /// removeShareZips deletes zips this old. The age leaves time for an
    /// AirDrop of the zip, which can still be reading it after the share
    /// sheet has closed (1-2 GB take minutes).
    static let shareZipMaxAge: TimeInterval = 3600

    /// Deletes the session zips in the temp folder (Share Session and Host
    /// Processing, tmp/…session_….zip) last written more than `age`
    /// seconds ago, and returns the bytes freed. Each is a full copy of its
    /// session (1.7 GB for 2026-12-05_18-07-43) and stayed until iOS
    /// emptied the temp folder; sharing again makes a new one. Called at
    /// launch, by the session list and by the export screen. Reads and
    /// deletes files: call it off the main thread.
    @discardableResult
    static func removeShareZips(
        olderThan age: TimeInterval = SessionDirectory.shareZipMaxAge
    ) -> Int64 {
        let fm = FileManager.default
        let keys: Set<URLResourceKey> = [
            .isRegularFileKey, .contentModificationDateKey, .fileSizeKey,
        ]
        guard let files = try? fm.contentsOfDirectory(
            at: fm.temporaryDirectory,
            includingPropertiesForKeys: Array(keys),
            options: [.skipsHiddenFiles])
        else { return 0 }
        let cutoff = Date().addingTimeInterval(-age)
        var freed: Int64 = 0
        for url in files {
            let name = url.lastPathComponent
            guard name.hasSuffix(".zip"), name.contains("session_"),
                  let values = try? url.resourceValues(forKeys: keys),
                  values.isRegularFile == true,
                  let modified = values.contentModificationDate,
                  modified < cutoff
            else { continue }
            do {
                try fm.removeItem(at: url)
                freed += Int64(values.fileSize ?? 0)
            } catch {
                print("[Sessions] could not delete \(name): \(error.localizedDescription)")
            }
        }
        if freed > 0 {
            print("[Sessions] deleted old share zips: \(freed / 1_048_576) MB")
        }
        return freed
    }

    /// The session's zips in the temp folder (Share Session and Host
    /// Processing), under any name it had.
    static func zips(of session: URL) -> [URL] {
        let tmp = FileManager.default.temporaryDirectory
        let suffix = session.lastPathComponent + ".zip"
        let names = (try? FileManager.default.contentsOfDirectory(
            atPath: tmp.path)) ?? []
        return names.filter { $0.hasSuffix(suffix) }
            .map { tmp.appendingPathComponent($0) }
    }

    /// The name with every run of characters other than letters and
    /// digits turned into one "-", at most 40 characters.
    private static func fileNameSafe(_ name: String) -> String {
        var out = ""
        var pendingDash = false
        for ch in name {
            if ch.isLetter || ch.isNumber {
                if pendingDash, !out.isEmpty {
                    out.append("-")
                }
                pendingDash = false
                out.append(ch)
            } else {
                pendingDash = true
            }
        }
        return String(out.prefix(40))
    }

    // MARK: - Delete

    /// Deletes a session folder and its zips in the temp folder. Only
    /// deletes session_ folders directly in Documents or atlas_sessions.
    /// Returns false if the folder is still there.
    @discardableResult
    static func delete(_ session: URL) -> Bool {
        func path(_ url: URL) -> String {
            url.resolvingSymlinksInPath().standardizedFileURL.path
        }
        let parent = path(session.deletingLastPathComponent())
        let roots = [path(documentsDirectory), path(legacySessionsDirectory)]
        guard session.lastPathComponent.hasPrefix("session_"),
              roots.contains(parent)
        else {
            print("[Sessions] refusing to delete \(session.path)")
            return false
        }
        for zip in zips(of: session) {
            try? FileManager.default.removeItem(at: zip)
        }
        do {
            try FileManager.default.removeItem(at: session)
            return true
        } catch {
            print("[Sessions] delete failed: \(error.localizedDescription)")
            return !FileManager.default.fileExists(atPath: session.path)
        }
    }
}
