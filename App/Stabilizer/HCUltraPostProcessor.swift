import AVFoundation
import CoreVideo
import Foundation

final class HCUltraPostProcessor {
    private let queue = DispatchQueue(label: "com.horizoncam5s.ultrapost", qos: .userInitiated)

    func reStabilizeTake(
        _ take: HCRecordedTake,
        horizonMode: HCHorizonLockModeObjC,
        progress: @escaping (Double) -> Void,
        completion: @escaping (URL?, Bool) -> Void
    ) {
        guard let sidecarURL = take.sidecarURL else {
            completion(nil, false)
            return
        }

        queue.async {
            let params = HCStabilizeParamsObjC()
            params.smoothness = 0.90
            params.maxZoomCap = 1.55
            params.autoBoostZoom = true
            params.horizonMode = horizonMode
            params.casSharpenStrength = 0.55

            let bridge = HCUltraOfflineBridge()
            guard bridge.prepare(withSidecarPath: sidecarURL.path, params: params), bridge.valid else {
                DispatchQueue.main.async { completion(nil, false) }
                return
            }

            let asset = AVURLAsset(url: take.movURL)
            guard let vTrack = asset.tracks(withMediaType: .video).first else {
                DispatchQueue.main.async { completion(nil, false) }
                return
            }

            let outURL = HCLookaheadRecorder.takesDirectory.appendingPathComponent("\(take.uuid)_ultra.mov")
            try? FileManager.default.removeItem(at: outURL)

            do {
                let reader = try AVAssetReader(asset: asset)
                let vOut = AVAssetReaderTrackOutput(track: vTrack, outputSettings: [
                    kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
                    kCVPixelBufferMetalCompatibilityKey as String: true
                ])
                vOut.alwaysCopiesSampleData = false
                guard reader.canAdd(vOut) else { DispatchQueue.main.async { completion(nil, false) }; return }
                reader.add(vOut)

                let writer = try AVAssetWriter(outputURL: outURL, fileType: .mov)
                let w = Int(vTrack.naturalSize.width)
                let h = Int(vTrack.naturalSize.height)
                let vIn = AVAssetWriterInput(mediaType: .video, outputSettings: [
                    AVVideoCodecKey: AVVideoCodecType.h264,
                    AVVideoWidthKey: w,
                    AVVideoHeightKey: h,
                    AVVideoCompressionPropertiesKey: [
                        AVVideoAverageBitRateKey: 35_000_000,
                        AVVideoProfileLevelKey: AVVideoProfileLevelH264High41
                    ]
                ])
                vIn.expectsMediaDataInRealTime = false
                vIn.transform = vTrack.preferredTransform

                let adaptor = AVAssetWriterInputPixelBufferAdaptor(
                    assetWriterInput: vIn,
                    sourcePixelBufferAttributes: [
                        kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
                        kCVPixelBufferWidthKey as String: w,
                        kCVPixelBufferHeightKey as String: h,
                        kCVPixelBufferMetalCompatibilityKey as String: true
                    ]
                )
                guard writer.canAdd(vIn) else { DispatchQueue.main.async { completion(nil, false) }; return }
                writer.add(vIn)

                guard reader.startReading(), writer.startWriting() else {
                    DispatchQueue.main.async { completion(nil, false) }
                    return
                }
                writer.startSession(atSourceTime: .zero)

                let total = max(1, Int(bridge.frameCount))
                var idx = 0
                while let sample = vOut.copyNextSampleBuffer() {
                    autoreleasepool {
                        guard let srcPB = CMSampleBufferGetImageBuffer(sample),
                              let pool = adaptor.pixelBufferPool else { return }
                        var dstPBOpt: CVPixelBuffer?
                        if CVPixelBufferPoolCreatePixelBuffer(kCFAllocatorDefault, pool, &dstPBOpt) == kCVReturnSuccess,
                           let dstPB = dstPBOpt {
                            while !vIn.isReadyForMoreMediaData { Thread.sleep(forTimeInterval: 0.002) }
                            if bridge.warpPixelBuffer(srcPB, into: dstPB, frameIndex: UInt(idx)) {
                                _ = adaptor.append(dstPB, withPresentationTime: CMSampleBufferGetPresentationTimeStamp(sample))
                            }
                        }
                        idx += 1
                        if idx % 5 == 0 || idx == total {
                            let frac = min(1.0, Double(idx) / Double(total))
                            DispatchQueue.main.async { progress(frac) }
                        }
                    }
                }
                vIn.markAsFinished()
                let sem = DispatchSemaphore(value: 0)
                writer.finishWriting { sem.signal() }
                sem.wait()
                bridge.flushTextureCache()

                if writer.status == .completed {
                    HCPhotosManager.saveVideoToPhotos(url: outURL) { saved in
                        completion(outURL, saved)
                    }
                } else {
                    DispatchQueue.main.async { completion(nil, false) }
                }
            } catch {
                DispatchQueue.main.async { completion(nil, false) }
            }
        }
    }
}
