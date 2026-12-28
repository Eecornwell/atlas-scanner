import Foundation
import Compression

/// Uploads a session zip to a host running enhance_server.py,
/// streams log output back, and downloads the enhanced results.
@MainActor
final class HostUploader: NSObject, ObservableObject {
    @Published var progress = ExportProgress()
    @Published var logLines: [String] = []

    private var uploadTask: URLSessionUploadTask?
    private var downloadTask: URLSessionDownloadTask?

    // MARK: - Public

    func upload(sessionDirectory: URL, hostURL: String) async {
        guard let baseURL = URL(string: hostURL) else {
            progress.error = "Invalid host URL: \(hostURL)"
            return
        }

        progress = ExportProgress(stage: "Zipping session…", total: 3)

        guard let zipURL = await zipSession(sessionDirectory) else {
            progress.error = "Failed to create session zip"
            return
        }
        progress.current = 1
        progress.stage = "Uploading to host…"

        let uploadEndpoint = baseURL.appendingPathComponent("upload")
        guard let jobID = await postZip(zipURL: zipURL, to: uploadEndpoint) else {
            progress.error = "Upload failed — is enhance_server.py running on the host?"
            try? FileManager.default.removeItem(at: zipURL)
            return
        }
        progress.current = 2
        progress.stage = "Processing on host…"

        let statusEndpoint = baseURL.appendingPathComponent("status/\(jobID)")
        let success = await pollStatus(endpoint: statusEndpoint)
        guard success else {
            progress.error = "Host processing failed — check server logs"
            return
        }

        progress.stage = "Downloading results…"
        let downloadEndpoint = baseURL.appendingPathComponent("download/\(jobID)")
        await downloadResults(from: downloadEndpoint, into: sessionDirectory)

        progress = ExportProgress(stage: "Complete", current: 3, total: 3, isComplete: true)
        try? FileManager.default.removeItem(at: zipURL)
    }

    func cancel() {
        uploadTask?.cancel()
        downloadTask?.cancel()
        progress.error = "Cancelled"
    }

    // MARK: - Zip

    private func zipSession(_ sessionDirectory: URL) async -> URL? {
        await Task.detached(priority: .userInitiated) {
            let zipURL = FileManager.default.temporaryDirectory
                .appendingPathComponent("\(sessionDirectory.lastPathComponent).zip")
            try? FileManager.default.removeItem(at: zipURL)
            return ZipWriter.write(sourceDir: sessionDirectory, to: zipURL) ? zipURL : nil
        }.value
    }

    // MARK: - Upload

    private func postZip(zipURL: URL, to endpoint: URL) async -> String? {
        var request = URLRequest(url: endpoint)
        request.httpMethod = "POST"
        request.setValue("application/zip", forHTTPHeaderField: "Content-Type")
        request.setValue(zipURL.lastPathComponent, forHTTPHeaderField: "X-Session-Name")
        do {
            // Sent from the file: a session zip can be several GB, too
            // much to read into memory.
            let (data, response) = try await URLSession.shared.upload(
                for: request, fromFile: zipURL)
            guard (response as? HTTPURLResponse)?.statusCode == 200 else { return nil }
            let json = try? JSONSerialization.jsonObject(with: data) as? [String: String]
            return json?["job_id"]
        } catch {
            return nil
        }
    }

    // MARK: - Status polling

    private func pollStatus(endpoint: URL) async -> Bool {
        for _ in 0..<360 {
            try? await Task.sleep(nanoseconds: 5_000_000_000)
            guard let (data, _) = try? await URLSession.shared.data(from: endpoint),
                  let json = try? JSONSerialization.jsonObject(with: data) as? [String: Any]
            else { continue }

            if let newLines = json["log_lines"] as? [String] {
                let existing = Set(logLines)
                for line in newLines where !existing.contains(line) {
                    await MainActor.run { logLines.append(line) }
                }
            }
            let status = json["status"] as? String ?? ""
            if status == "complete" { return true }
            if status == "error"    { return false }
        }
        return false
    }

    // MARK: - Download results

    private func downloadResults(from endpoint: URL, into sessionDirectory: URL) async {
        guard let (tmpURL, _) = try? await URLSession.shared.download(from: endpoint) else {
            progress.error = "Failed to download results"
            return
        }
        let destURL = sessionDirectory.appendingPathComponent("enhanced_host")
        try? FileManager.default.createDirectory(at: destURL, withIntermediateDirectories: true)
        ZipReader.extract(zipURL: tmpURL, to: destURL)
        try? FileManager.default.removeItem(at: tmpURL)
    }
}

// MARK: - Pure-Swift zip writer (Deflate via Compression framework)

/// Writes a ZIP archive from a directory tree.
/// Uses DEFLATE compression via Apple's Compression framework (built-in, iOS 13+).
/// Produces a standard ZIP file compatible with all unzip tools. Archives
/// over 4 GB, or with over 65,535 files, get ZIP64 records (build 12u),
/// which Python's zipfile, unzip 6, 7-Zip, Windows and macOS read. Before,
/// the archive's byte count was 32 bits: zipping a session over 4 GB
/// overflowed it and ended the app.
enum ZipWriter {

    private static let chunkSize = 2 * 1024 * 1024 // 2 MB
    private static let streamThreshold = 8 * 1024 * 1024
    private static let compressedExts: Set<String> = [
        "jpg", "jpeg", "png", "heic", "heif",
        "insv", "insp", "mp4", "mov", "m4a",
        "zip", "gz", "zst",
    ]
    /// Values from this up go in ZIP64 fields; the 32-bit field then holds
    /// this value as a marker. Likewise max16 for the entry count.
    private static let max32: UInt64 = 0xFFFF_FFFF
    private static let max16 = 0xFFFF
    /// Space left free on the phone besides the zip.
    private static let reserveBytes: Int64 = 200 * 1024 * 1024

    /// Why a zip could not be written.
    enum Failure: LocalizedError {
        case noSpace(needed: Int64, free: Int64)
        case cannotList(String)
        case cannotCreate(String)
        case cannotRead(String)
        case cannotWrite(String)

        var errorDescription: String? {
            switch self {
            case let .noSpace(needed, free):
                return String(
                    format: "Not enough free space to zip the session: the"
                        + " zip needs about %.1f GB, the phone has %.1f GB"
                        + " free. Delete old sessions and try again.",
                    Double(needed) / 1e9, Double(free) / 1e9)
            case let .cannotList(name):
                return "Could not list the files of \(name)."
            case let .cannotCreate(name):
                return "Could not create \(name)."
            case let .cannotRead(path):
                return "Could not read \(path) while zipping."
            case let .cannotWrite(reason):
                return "Writing the zip failed: \(reason)"
            }
        }
    }

    /// Zips `sourceDir` (hidden files left out) into `destURL` as
    /// <folder name>/<path>, or throws a Failure; a partial zip is deleted.
    /// `progress` gets the share of bytes done (0...1) on the zipping
    /// thread, at most about once a percent.
    static func make(
        sourceDir: URL, to destURL: URL,
        progress: ((Double) -> Void)? = nil
    ) throws {
        guard let entries = files(in: sourceDir) else {
            throw Failure.cannotList(sourceDir.lastPathComponent)
        }
        // Most bytes are stored as they are (JPEG, PNG, INSP), so the zip
        // is about as large as the files plus their headers.
        var needed: Int64 = 0
        for entry in entries {
            needed += Int64(entry.size)
                + Int64(2 * entry.zipPath.utf8.count + 120)
        }
        if let free = freeSpace(at: destURL.deletingLastPathComponent()),
           free < needed + reserveBytes
        {
            throw Failure.noSpace(needed: needed, free: free)
        }

        guard FileManager.default.createFile(
            atPath: destURL.path, contents: nil),
            let fh = try? FileHandle(forWritingTo: destURL)
        else { throw Failure.cannotCreate(destURL.lastPathComponent) }
        do {
            try writeArchive(
                entries, totalBytes: max(1, needed), to: fh,
                progress: progress)
            try fh.close()
        } catch {
            try? fh.close()
            try? FileManager.default.removeItem(at: destURL)
            throw error
        }
    }

    /// make(), reporting only whether it worked (Host Processing).
    static func write(sourceDir: URL, to destURL: URL) -> Bool {
        do {
            try make(sourceDir: sourceDir, to: destURL)
            return true
        } catch {
            print("[Zip] \(error.localizedDescription)")
            return false
        }
    }

    private struct Entry {
        let url: URL
        let zipPath: String
        let size: Int
    }

    /// What the central directory records of a written entry.
    private struct Record {
        let method: UInt16
        let crc: UInt32
        let compressedSize: UInt64
        let size: UInt64
        /// Local header and data.
        let bytesWritten: UInt64
    }

    /// The regular files under `dir`, hidden ones left out; nil if the
    /// folder can't be listed.
    private static func files(in dir: URL) -> [Entry]? {
        guard let enumerator = FileManager.default.enumerator(
            at: dir,
            includingPropertiesForKeys: [.isRegularFileKey, .fileSizeKey],
            options: [.skipsHiddenFiles]
        ) else { return nil }

        let srcPath = dir.standardizedFileURL.path
        let sessionName = dir.lastPathComponent
        var entries: [Entry] = []
        for case let fileURL as URL in enumerator {
            guard let values = try? fileURL.resourceValues(
                forKeys: [.isRegularFileKey, .fileSizeKey]),
                values.isRegularFile == true
            else { continue }
            let filePath = fileURL.standardizedFileURL.path
            let relToSession = String(
                filePath.dropFirst(srcPath.count)
            ).drop(while: { $0 == "/" })
            let zipPath = sessionName + "/" + relToSession
            entries.append(Entry(
                url: fileURL, zipPath: zipPath,
                size: values.fileSize ?? 0))
        }
        return entries
    }

    /// Room on the volume for files the user needs (iOS can free purgeable
    /// space for those), or nil if unknown.
    private static func freeSpace(at dir: URL) -> Int64? {
        let values = try? dir.resourceValues(
            forKeys: [.volumeAvailableCapacityForImportantUsageKey])
        return values?.volumeAvailableCapacityForImportantUsage
    }

    private static func writeArchive(
        _ entries: [Entry], totalBytes: Int64, to fh: FileHandle,
        progress: ((Double) -> Void)?
    ) throws {
        var centralDirectory = Data()
        var written: UInt64 = 0
        var count = 0
        var lastReport: Double = -1

        for entry in entries {
            try autoreleasepool {
                let name = Data(entry.zipPath.utf8)
                let offset = written
                let ext = entry.url.pathExtension.lowercased()
                let record: Record?
                if entry.size >= streamThreshold
                    || compressedExts.contains(ext)
                {
                    record = try writeStored(
                        entry, name: name, at: offset, to: fh)
                } else {
                    record = try writeSmall(entry, name: name, to: fh)
                }
                // Nil: the file couldn't be opened, nothing was written.
                guard let record else {
                    print("[Zip] left out \(entry.zipPath): can't open it")
                    return
                }
                written += record.bytesWritten
                centralDirectory += centralEntry(
                    name: name, record: record, offset: offset)
                count += 1
            }
            if let progress {
                let done = min(1, Double(written) / Double(totalBytes))
                if done - lastReport >= 0.01 {
                    lastReport = done
                    progress(done)
                }
            }
        }

        let cdOffset = written
        let cdSize = UInt64(centralDirectory.count)
        try write(centralDirectory, to: fh)
        try write(endRecords(
            count: count, cdSize: cdSize, cdOffset: cdOffset,
            zip64At: cdOffset + cdSize), to: fh)
        progress?(1)
    }

    /// A file under streamThreshold that isn't compressed already: read
    /// whole, deflated if that makes it smaller.
    private static func writeSmall(
        _ entry: Entry, name: Data, to fh: FileHandle
    ) throws -> Record? {
        guard let fileData = try? Data(contentsOf: entry.url)
        else { return nil }
        let compressed = deflate(fileData)
        let useDeflate = compressed.count < fileData.count
        let payload = useDeflate ? compressed : fileData
        let method: UInt16 = useDeflate ? 8 : 0
        let crc = crc32(fileData)
        let header = localHeader(
            name: name, method: method, crc: crc,
            compressedSize: UInt64(payload.count),
            size: UInt64(fileData.count))
        try write(header, to: fh)
        try write(payload, to: fh)
        return Record(
            method: method, crc: crc,
            compressedSize: UInt64(payload.count),
            size: UInt64(fileData.count),
            bytesWritten: UInt64(header.count) + UInt64(payload.count))
    }

    /// A large or compressed file, stored: copied in chunks in one pass,
    /// its CRC worked out on the way, then its local header (written first
    /// with the CRC left 0) rewritten in place.
    private static func writeStored(
        _ entry: Entry, name: Data, at offset: UInt64, to fh: FileHandle
    ) throws -> Record? {
        guard let rfh = try? FileHandle(forReadingFrom: entry.url)
        else { return nil }
        defer { try? rfh.close() }

        let expected = UInt64(max(0, entry.size))
        let placeholder = localHeader(
            name: name, method: 0, crc: 0,
            compressedSize: expected, size: expected)
        try write(placeholder, to: fh)

        var crc: UInt32 = 0xFFFF_FFFF
        var copied: UInt64 = 0
        while true {
            let chunk = try readChunk(rfh, entry.zipPath)
            if chunk.isEmpty { break }
            crc = updateCRC(crc, chunk)
            try write(chunk, to: fh)
            copied += UInt64(chunk.count)
        }
        crc ^= 0xFFFF_FFFF

        let header = localHeader(
            name: name, method: 0, crc: crc,
            compressedSize: copied, size: copied)
        // Same length unless the file grew past 4 GB while it was read.
        guard header.count == placeholder.count else {
            throw Failure.cannotRead(entry.zipPath)
        }
        do {
            try fh.seek(toOffset: offset)
            try fh.write(contentsOf: header)
            _ = try fh.seekToEnd()
        } catch {
            throw Failure.cannotWrite(error.localizedDescription)
        }
        return Record(
            method: 0, crc: crc, compressedSize: copied, size: copied,
            bytesWritten: UInt64(header.count) + copied)
    }

    private static func readChunk(
        _ rfh: FileHandle, _ path: String
    ) throws -> Data {
        do {
            return try autoreleasepool { () throws -> Data in
                try rfh.read(upToCount: chunkSize) ?? Data()
            }
        } catch {
            throw Failure.cannotRead(path)
        }
    }

    /// FileHandle.write(contentsOf:) throws when the disk is full; the old
    /// write(_:) raised an Objective-C exception, which ends the app.
    private static func write(_ data: Data, to fh: FileHandle) throws {
        do {
            try fh.write(contentsOf: data)
        } catch {
            throw Failure.cannotWrite(error.localizedDescription)
        }
    }

    // MARK: - Deflate

    private static func deflate(_ input: Data) -> Data {
        // An empty buffer may have no base address.
        guard !input.isEmpty else { return input }
        let bufSize = input.count + 1024
        var output = Data(count: bufSize)
        let written = input.withUnsafeBytes { src in
            output.withUnsafeMutableBytes { dst in
                compression_encode_buffer(
                    dst.baseAddress!.assumingMemoryBound(to: UInt8.self), bufSize,
                    src.baseAddress!.assumingMemoryBound(to: UInt8.self), input.count,
                    nil, COMPRESSION_ZLIB
                )
            }
        }
        guard written > 0 else { return input }
        return output.prefix(written)
    }

    // MARK: - CRC-32

    /// The table of zip's CRC-32 (polynomial 0xEDB88320), a byte at a time.
    private static let crcTable: [UInt32] = (0..<256).map { i -> UInt32 in
        var c = UInt32(i)
        for _ in 0..<8 {
            c = (c & 1) != 0 ? (c >> 1) ^ 0xEDB8_8320 : c >> 1
        }
        return c
    }

    /// The CRC continued over `data`: start with 0xFFFFFFFF, and xor the
    /// end result with 0xFFFFFFFF.
    private static func updateCRC(_ crc: UInt32, _ data: Data) -> UInt32 {
        var c = crc
        crcTable.withUnsafeBufferPointer { table in
            data.withUnsafeBytes { (bytes: UnsafeRawBufferPointer) in
                for byte in bytes {
                    c = table[Int((c ^ UInt32(byte)) & 0xFF)] ^ (c >> 8)
                }
            }
        }
        return c
    }

    private static func crc32(_ data: Data) -> UInt32 {
        updateCRC(0xFFFF_FFFF, data) ^ 0xFFFF_FFFF
    }

    // MARK: - ZIP structure builders

    private static func le16(_ v: UInt16) -> Data {
        var x = v.littleEndian; return Data(bytes: &x, count: 2)
    }
    private static func le32(_ v: UInt32) -> Data {
        var x = v.littleEndian; return Data(bytes: &x, count: 4)
    }
    private static func le64(_ v: UInt64) -> Data {
        var x = v.littleEndian; return Data(bytes: &x, count: 8)
    }

    /// With a ZIP64 extra field (both sizes) when a size doesn't fit in
    /// 32 bits.
    private static func localHeader(
        name: Data, method: UInt16, crc: UInt32,
        compressedSize: UInt64, size: UInt64
    ) -> Data {
        let zip64 = compressedSize >= max32 || size >= max32
        var extra = Data()
        if zip64 {
            extra += le16(0x0001)   // ZIP64 extended information
            extra += le16(16)
            extra += le64(size)
            extra += le64(compressedSize)
        }
        var d = Data()
        d += le32(0x04034b50)   // signature
        d += le16(zip64 ? 45 : 20)  // version needed
        d += le16(0)            // flags
        d += le16(method)
        d += le16(0); d += le16(0)  // mod time/date
        d += le32(crc)
        d += le32(zip64 ? UInt32(max32) : UInt32(compressedSize))
        d += le32(zip64 ? UInt32(max32) : UInt32(size))
        d += le16(UInt16(name.count))
        d += le16(UInt16(extra.count))
        d += name
        d += extra
        return d
    }

    /// With a ZIP64 extra field holding, in this order, the size, the
    /// compressed size and the local header's offset, each only if it
    /// doesn't fit in 32 bits.
    private static func centralEntry(
        name: Data, record r: Record, offset: UInt64
    ) -> Data {
        let bigSize = r.size >= max32
        let bigCompressed = r.compressedSize >= max32
        let bigOffset = offset >= max32
        var fields = Data()
        if bigSize { fields += le64(r.size) }
        if bigCompressed { fields += le64(r.compressedSize) }
        if bigOffset { fields += le64(offset) }
        var extra = Data()
        if !fields.isEmpty {
            extra += le16(0x0001)   // ZIP64 extended information
            extra += le16(UInt16(fields.count))
            extra += fields
        }
        let version: UInt16 = extra.isEmpty ? 20 : 45
        var d = Data()
        d += le32(0x02014b50)   // signature
        d += le16(version); d += le16(version)  // version made/needed
        d += le16(0)            // flags
        d += le16(r.method)
        d += le16(0); d += le16(0)  // mod time/date
        d += le32(r.crc)
        d += le32(bigCompressed ? UInt32(max32) : UInt32(r.compressedSize))
        d += le32(bigSize ? UInt32(max32) : UInt32(r.size))
        d += le16(UInt16(name.count))
        d += le16(UInt16(extra.count)); d += le16(0)  // extra, comment
        d += le16(0); d += le16(0)  // disk start, int attrs
        d += le32(0)            // ext attrs
        d += le32(bigOffset ? UInt32(max32) : UInt32(offset))
        d += name
        d += extra
        return d
    }

    /// The end of central directory record, after the ZIP64 end of
    /// central directory record and its locator when the entry count, the
    /// directory's size or its offset doesn't fit. `zip64At` is where the
    /// ZIP64 record starts: right after the central directory.
    private static func endRecords(
        count: Int, cdSize: UInt64, cdOffset: UInt64, zip64At: UInt64
    ) -> Data {
        let zip64 = count >= max16 || cdSize >= max32 || cdOffset >= max32
        var d = Data()
        if zip64 {
            d += le32(0x06064b50)   // ZIP64 end of central directory
            d += le64(44)           // size of the rest of the record
            d += le16(45); d += le16(45)  // version made/needed
            d += le32(0); d += le32(0)    // disk numbers
            d += le64(UInt64(count)); d += le64(UInt64(count))
            d += le64(cdSize)
            d += le64(cdOffset)
            d += le32(0x07064b50)   // ZIP64 end of central directory locator
            d += le32(0)            // disk with the ZIP64 record
            d += le64(zip64At)
            d += le32(1)            // number of disks
        }
        let shortCount = UInt16(min(count, max16))
        d += le32(0x06054b50)   // signature
        d += le16(0); d += le16(0)  // disk numbers
        d += le16(shortCount); d += le16(shortCount)
        d += le32(UInt32(min(cdSize, max32)))
        d += le32(UInt32(min(cdOffset, max32)))
        d += le16(0)            // comment length
        return d
    }
}

// MARK: - Pure-Swift zip reader (stored + deflate)

/// Extracts a ZIP archive to a destination directory.
/// Supports stored (method 0) and deflate (method 8) entries.
private enum ZipReader {

    static func extract(zipURL: URL, to destDir: URL) {
        guard let data = try? Data(contentsOf: zipURL) else { return }
        var offset = 0

        while offset + 30 < data.count {
            let sig = data.le32(at: offset)
            guard sig == 0x04034b50 else { break }  // local file header

            let method    = data.le16(at: offset + 8)
            let crc32     = data.le32(at: offset + 14)
            let compSize  = Int(data.le32(at: offset + 18))
            let uncompSize = Int(data.le32(at: offset + 22))
            let nameLen   = Int(data.le16(at: offset + 26))
            let extraLen  = Int(data.le16(at: offset + 28))

            let nameStart = offset + 30
            let nameEnd   = nameStart + nameLen
            guard nameEnd <= data.count else { break }
            let name = String(data: data[nameStart..<nameEnd], encoding: .utf8) ?? ""

            let payloadStart = nameEnd + extraLen
            let payloadEnd   = payloadStart + compSize
            guard payloadEnd <= data.count else { break }
            let payload = data[payloadStart..<payloadEnd]

            offset = payloadEnd

            // Skip directory entries
            if name.hasSuffix("/") { continue }

            let outURL = destDir.appendingPathComponent(name)
            try? FileManager.default.createDirectory(
                at: outURL.deletingLastPathComponent(),
                withIntermediateDirectories: true
            )

            switch method {
            case 0:  // stored
                try? payload.write(to: outURL)
            case 8:  // deflate — inflate using Compression framework
                if let inflated = inflate(Data(payload), expectedSize: uncompSize) {
                    try? inflated.write(to: outURL)
                }
            default:
                break
            }
        }
    }

    private static func inflate(_ input: Data, expectedSize: Int) -> Data? {
        var output = Data(count: max(expectedSize, 1))
        let outputCount = output.count
        let written = input.withUnsafeBytes { src in
            output.withUnsafeMutableBytes { dst in
                compression_decode_buffer(
                    dst.baseAddress!.assumingMemoryBound(to: UInt8.self), outputCount,
                    src.baseAddress!.assumingMemoryBound(to: UInt8.self), input.count,
                    nil, COMPRESSION_ZLIB
                )
            }
        }
        guard written > 0 else { return nil }
        return output.prefix(written)
    }
}

private extension Data {
    func le16(at offset: Int) -> UInt16 {
        guard offset + 2 <= count else { return 0 }
        return UInt16(self[offset]) | (UInt16(self[offset + 1]) << 8)
    }
    func le32(at offset: Int) -> UInt32 {
        guard offset + 4 <= count else { return 0 }
        return UInt32(self[offset])
            | (UInt32(self[offset + 1]) << 8)
            | (UInt32(self[offset + 2]) << 16)
            | (UInt32(self[offset + 3]) << 24)
    }
}
