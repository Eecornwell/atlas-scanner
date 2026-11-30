import Foundation
import CoreGraphics
import ImageIO

/// The one pinhole camera all exported iPhone images share, and how each
/// frame's image and depth map are resampled to it.
///
/// ARKit reports intrinsics per frame; the focal length follows the
/// autofocus (1338-1353 px over the 99 frames of session
/// 2026-11-17_14-36-17). Giving every image the first frame's camera put
/// points up to 13 px off at the image edges. One camera per image would
/// fix that, but PPISP (gsplat, 3DGRUT) learns vignetting and the
/// response curve per COLMAP camera, so each frame would become a sensor
/// of its own. So each image is resampled to one camera instead:
/// x_src = cx_i + (f_i / f)(x - cx), the same for y. f is the smallest
/// focal length that keeps every output pixel inside every source image,
/// so no image gets an empty border; the scale stays within about 1.5 %
/// of 1. The map works on pixel indices; taking pixel centres at +0.5
/// instead would change it by under 0.01 px.
struct IphoneCommonCamera {
    struct Intrinsics {
        let fx: Float
        let fy: Float
        let cx: Float
        let cy: Float
    }

    /// Output pixel to source pixel, per axis: src = a * out + b.
    struct Map {
        let ax: Float
        let bx: Float
        let ay: Float
        let by: Float

        /// Within 0.01 px of the identity over the whole image.
        func isIdentity(width: Int, height: Int) -> Bool {
            let w = Float(width - 1), h = Float(height - 1)
            let ex = max(abs(bx), abs(ax * w + bx - w))
            let ey = max(abs(by), abs(ay * h + by - h))
            return ex < 0.01 && ey < 0.01
        }
    }

    /// The camera written to cameras.bin (portrait).
    let k: Intrinsics
    /// Portrait image size.
    let width: Int
    let height: Int

    /// A frame's portrait intrinsics in the pixels of its saved JPEG,
    /// from the landscape ARKit matrix in pose.json (rows). The JPEG is
    /// the landscape buffer turned 90 deg clockwise, `landscapeW` x
    /// `landscapeH` before the turn.
    static func portrait(
        _ scan: ScanExportData, landscapeW: Int, landscapeH: Int
    ) -> Intrinsics? {
        let m = scan.intrinsics
        guard m.count >= 2, m[0].count >= 3, m[1].count >= 3,
              scan.imageWidth > 0, scan.imageHeight > 0
        else { return nil }
        let sx = Float(landscapeW) / Float(scan.imageWidth)
        let sy = Float(landscapeH) / Float(scan.imageHeight)
        let fxL = m[0][0] * sx, fyL = m[1][1] * sy
        let cxL = m[0][2] * sx, cyL = m[1][2] * sy
        return Intrinsics(
            fx: fyL, fy: fxL, cx: Float(landscapeH - 1) - cyL, cy: cxL)
    }

    /// The shared camera for these frames' portrait intrinsics, or nil
    /// without any usable frame.
    static func make(
        _ frames: [Intrinsics], width: Int, height: Int
    ) -> IphoneCommonCamera? {
        let wm = Float(width - 1), hm = Float(height - 1)
        let ok = frames.filter {
            $0.fx > 0 && $0.fy > 0 && $0.cx > 0 && $0.cx < wm
                && $0.cy > 0 && $0.cy < hm
        }
        guard !ok.isEmpty, width > 1, height > 1 else { return nil }
        let n = Float(ok.count)
        let cx = ok.reduce(0) { $0 + $1.cx } / n
        let cy = ok.reduce(0) { $0 + $1.cy } / n
        // Output pixels 0 and W-1 must land inside each source image:
        // f >= f_i cx / cx_i and f >= f_i (W-1-cx) / (W-1-cx_i).
        var f: Float = 0
        for k in ok {
            f = max(f, k.fx * cx / k.cx, k.fx * (wm - cx) / (wm - k.cx),
                    k.fy * cy / k.cy, k.fy * (hm - cy) / (hm - k.cy))
        }
        guard f.isFinite, f > 0 else { return nil }
        return IphoneCommonCamera(
            k: Intrinsics(fx: f, fy: f, cx: cx, cy: cy),
            width: width, height: height)
    }

    /// Where each output pixel of a frame with intrinsics `src` samples.
    func map(for src: Intrinsics) -> Map {
        let ax = src.fx / k.fx, ay = src.fy / k.fy
        return Map(ax: ax, bx: src.cx - ax * k.cx,
                   ay: ay, by: src.cy - ay * k.cy)
    }
}

/// Resampling of a frame's JPEG and LiDAR depth map to the shared camera.
enum IphoneResampler {
    /// Resamples a portrait JPEG (Keys cubic, one pass per axis, edge
    /// pixels repeated) and writes it with `exif`. False if the image
    /// can't be read or isn't `width` x `height`.
    static func resampleJPEG(
        from src: URL, to dst: URL, map: IphoneCommonCamera.Map,
        width: Int, height: Int, quality: CGFloat, exif: [String: Any]
    ) -> Bool {
        autoreleasepool { () -> Bool in
            guard let source = CGImageSourceCreateWithURL(
                    src as CFURL, nil),
                  let cg = CGImageSourceCreateImageAtIndex(source, 0, nil),
                  cg.width == width, cg.height == height
            else { return false }
            var px = [UInt8](repeating: 0, count: width * height * 4)
            let drawn = px.withUnsafeMutableBytes { buf -> Bool in
                guard let ctx = CGContext(
                    data: buf.baseAddress, width: width, height: height,
                    bitsPerComponent: 8, bytesPerRow: width * 4,
                    space: CGColorSpaceCreateDeviceRGB(),
                    bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue)
                else { return false }
                ctx.draw(cg, in: CGRect(
                    x: 0, y: 0, width: width, height: height))
                return true
            }
            guard drawn else { return false }
            var out = resample(px, width: width, height: height, map: map)
            return out.withUnsafeMutableBytes { buf -> Bool in
                guard let ctx = CGContext(
                        data: buf.baseAddress, width: width,
                        height: height, bitsPerComponent: 8,
                        bytesPerRow: width * 4,
                        space: CGColorSpaceCreateDeviceRGB(),
                        bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue),
                      let image = ctx.makeImage(),
                      let dest = CGImageDestinationCreateWithURL(
                        dst as CFURL, "public.jpeg" as CFString, 1, nil)
                else { return false }
                CGImageDestinationAddImage(
                    dest, image,
                    ExposureMetadata.jpegProperties(
                        quality: quality, exif: exif))
                return CGImageDestinationFinalize(dest)
            }
        }
    }

    /// RGBA output (alpha 255) for `map`, from RGBA input of the same size.
    static func resample(
        _ src: [UInt8], width w: Int, height h: Int,
        map: IphoneCommonCamera.Map
    ) -> [UInt8] {
        let (xi, xw) = taps(count: w, a: map.ax, b: map.bx)
        let (yi, yw) = taps(count: h, a: map.ay, b: map.by)
        var tmp = [Float](repeating: 0, count: w * h * 3)
        var out = [UInt8](repeating: 255, count: w * h * 4)
        src.withUnsafeBufferPointer { s in
        xi.withUnsafeBufferPointer { xi in
        xw.withUnsafeBufferPointer { xw in
        tmp.withUnsafeMutableBufferPointer { t in
            for y in 0..<h {
                let row = y * w * 4
                for x in 0..<w {
                    var r: Float = 0, g: Float = 0, b: Float = 0
                    for k in 0..<4 {
                        let o = row + xi[x * 4 + k] * 4
                        let wk = xw[x * 4 + k]
                        r += wk * Float(s[o])
                        g += wk * Float(s[o + 1])
                        b += wk * Float(s[o + 2])
                    }
                    let q = (y * w + x) * 3
                    t[q] = r
                    t[q + 1] = g
                    t[q + 2] = b
                }
            }
        }}}}
        tmp.withUnsafeBufferPointer { t in
        yi.withUnsafeBufferPointer { yi in
        yw.withUnsafeBufferPointer { yw in
        out.withUnsafeMutableBufferPointer { o in
            for y in 0..<h {
                for x in 0..<w {
                    var r: Float = 0, g: Float = 0, b: Float = 0
                    for k in 0..<4 {
                        let q = (yi[y * 4 + k] * w + x) * 3
                        let wk = yw[y * 4 + k]
                        r += wk * t[q]
                        g += wk * t[q + 1]
                        b += wk * t[q + 2]
                    }
                    let p = (y * w + x) * 4
                    o[p] = UInt8(clamping: Int((r + 0.5).rounded(.down)))
                    o[p + 1] = UInt8(clamping: Int((g + 0.5).rounded(.down)))
                    o[p + 2] = UInt8(clamping: Int((b + 0.5).rounded(.down)))
                }
            }
        }}}}
        return out
    }

    /// Source indices (edges repeated) and Keys cubic weights of the four
    /// samples around a * i + b, for each output index i.
    private static func taps(
        count n: Int, a: Float, b: Float
    ) -> ([Int], [Float]) {
        var idx = [Int](repeating: 0, count: n * 4)
        var wts = [Float](repeating: 0, count: n * 4)
        for i in 0..<n {
            let s = a * Float(i) + b
            let i0 = Int(s.rounded(.down))
            let w = keys(s - Float(i0))
            for k in 0..<4 {
                idx[i * 4 + k] = min(max(i0 - 1 + k, 0), n - 1)
                wts[i * 4 + k] = w[k]
            }
        }
        return (idx, wts)
    }

    /// Keys cubic convolution weights (a = -0.5) for the samples at
    /// floor - 1 ... floor + 2 of a position t past floor.
    private static func keys(_ t: Float) -> [Float] {
        let a: Float = -0.5
        func w(_ v: Float) -> Float {
            let x = abs(v)
            if x <= 1 { return ((a + 2) * x - (a + 3)) * x * x + 1 }
            if x < 2 { return ((a * x - 5 * a) * x + 8 * a) * x - 4 * a }
            return 0
        }
        return [w(t + 1), w(t), w(1 - t), w(2 - t)]
    }

    /// Resamples a landscape Float32 depth map (rows packed, 256 x 192
    /// for ARKit) by nearest neighbour, so depth edges stay sharp. `map`
    /// is the frame's portrait image map; the depth map covers the
    /// landscape image `landscapeW` x `landscapeH`. False if the file
    /// isn't a packed depth map of that size.
    static func resampleDepth(
        from src: URL, to dst: URL, map: IphoneCommonCamera.Map,
        landscapeW: Int, landscapeH: Int,
        depthW: Int = 256, depthH: Int = 192
    ) -> Bool {
        let n = depthW * depthH
        guard let data = try? Data(contentsOf: src), data.count == n * 4
        else { return false }
        var inD = [Float](repeating: 0, count: n)
        _ = inD.withUnsafeMutableBytes { data.copyBytes(to: $0) }
        // Portrait x_p = (H_L - 1) - v, y_p = u, so in landscape terms
        // u_src = ay u + by and v_src = ax v + (H_L - 1)(1 - ax) - bx.
        let au = map.ay, bu = map.by
        let av = map.ax
        let bv = Float(landscapeH - 1) * (1 - map.ax) - map.bx
        let sx = Float(landscapeW) / Float(depthW)
        let sy = Float(landscapeH) / Float(depthH)
        var outD = [Float](repeating: 0, count: n)
        for r in 0..<depthH {
            let v = (Float(r) + 0.5) * sy - 0.5
            let rs = Int(((av * v + bv + 0.5) / sy - 0.5).rounded())
            let rc = min(max(rs, 0), depthH - 1)
            for c in 0..<depthW {
                let u = (Float(c) + 0.5) * sx - 0.5
                let cs = Int(((au * u + bu + 0.5) / sx - 0.5).rounded())
                let cc = min(max(cs, 0), depthW - 1)
                outD[r * depthW + c] = inD[rc * depthW + cc]
            }
        }
        let out = outD.withUnsafeBytes { Data($0) }
        return (try? out.write(to: dst)) != nil
    }
}
