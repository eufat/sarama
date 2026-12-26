// SPDX-License-Identifier: GPL-3.0-only
// Raw BGRA pictures from standard input -> an H.264 film for phones:  moves out.mp4 width height fps bits
import AVFoundation

let a = CommandLine.arguments, w = Int(a[2])!, h = Int(a[3])!, fps = Int32(a[4])!, bits = Int(a[5])!
let url = URL(fileURLWithPath: a[1])
try? FileManager.default.removeItem(at: url)
let out = try! AVAssetWriter(outputURL: url, fileType: .mp4)
out.shouldOptimizeForNetworkUse = true
let input = AVAssetWriterInput(mediaType: .video, outputSettings: [
  AVVideoCodecKey: AVVideoCodecType.h264, AVVideoWidthKey: w, AVVideoHeightKey: h,
  AVVideoColorPropertiesKey: [AVVideoColorPrimariesKey: AVVideoColorPrimaries_ITU_R_709_2, AVVideoTransferFunctionKey: AVVideoTransferFunction_ITU_R_709_2,
                              AVVideoYCbCrMatrixKey: AVVideoYCbCrMatrix_ITU_R_709_2],
  AVVideoCompressionPropertiesKey: [AVVideoAverageBitRateKey: bits, AVVideoProfileLevelKey: AVVideoProfileLevelH264HighAutoLevel, AVVideoExpectedSourceFrameRateKey: fps]])
input.expectsMediaDataInRealTime = false
let pool = AVAssetWriterInputPixelBufferAdaptor(assetWriterInput: input, sourcePixelBufferAttributes: [
  kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA, kCVPixelBufferWidthKey as String: w, kCVPixelBufferHeightKey as String: h])
out.add(input)
out.startWriting()
out.startSession(atSourceTime: .zero)
let size = w * h * 4
var n: Int64 = 0, more = true
while more {
  autoreleasepool {
    var data = Data(capacity: size)
    while data.count < size {
      let d = FileHandle.standardInput.readData(ofLength: size - data.count)
      if d.isEmpty { break }
      data.append(d)
    }
    guard data.count == size else { more = false; return }
    var pb: CVPixelBuffer?
    CVPixelBufferPoolCreatePixelBuffer(nil, pool.pixelBufferPool!, &pb)
    CVPixelBufferLockBaseAddress(pb!, [])
    let row = CVPixelBufferGetBytesPerRow(pb!), base = CVPixelBufferGetBaseAddress(pb!)!
    data.withUnsafeBytes { p in for y in 0..<h { memcpy(base + y * row, p.baseAddress! + y * w * 4, w * 4) } }
    CVPixelBufferUnlockBaseAddress(pb!, [])
    while !input.isReadyForMoreMediaData { usleep(2000) }
    pool.append(pb!, withPresentationTime: CMTime(value: n, timescale: fps))
    n += 1
  }
}
input.markAsFinished()
let done = DispatchSemaphore(value: 0)
out.finishWriting { done.signal() }
done.wait()
print(n, "pictures,", out.status == .completed ? "film ready" : "failed: \(String(describing: out.error))")
