import CoreGraphics
import Foundation

/// CGImages from 8-bit pixel arrays with 4 bytes a pixel, top row first.
///
/// The image owns a copy of the pixels (CFData behind a data provider).
/// `CGContext(data: &array, ...)` followed by `makeImage()` is not safe:
/// the pointer `&array` passes is valid only during the CGContext call,
/// and the optimizer may free an array it sees no further use of right
/// after that call, so makeImage() can copy freed memory. Exports with
/// 3072 px tiles crashed that way while slicing the 38 MB mask tiles
/// (SIGSEGV in memmove under CGBitmapContextCreateImage).
enum PixelImage {
    /// `alpha` describes the fourth byte, as in the CGContext it replaces
    /// (.noneSkipLast for RGBX, .premultipliedLast for RGBA).
    static func cgImage(
        _ px: [UInt8], width: Int, height: Int,
        alpha: CGImageAlphaInfo = .noneSkipLast
    ) -> CGImage? {
        guard width > 0, height > 0,
              px.count >= width * height * 4,
              let provider = CGDataProvider(data: Data(px) as CFData)
        else { return nil }
        return CGImage(
            width: width, height: height,
            bitsPerComponent: 8,
            bitsPerPixel: 32,
            bytesPerRow: width * 4,
            space: CGColorSpaceCreateDeviceRGB(),
            bitmapInfo: CGBitmapInfo(rawValue: alpha.rawValue),
            provider: provider,
            decode: nil,
            shouldInterpolate: false,
            intent: .defaultIntent
        )
    }
}
