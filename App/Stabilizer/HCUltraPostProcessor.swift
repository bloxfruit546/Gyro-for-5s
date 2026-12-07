import AVFoundation
import CoreMedia
import CoreVideo
import Foundation
import UIKit

/// Post-shoot full-clip Cinema Stabilization renderer.
/// Solves zero-phase bidirectional VQF + full-clip SO(3) trajectory + 33x65 RS Metal warp
/// on decoded raw hardware frames with AAC audio passthrough.
final class HCUltraPostProcessor {
    private let renderQueue = DispatchQueue(label: "com.horizoncam5s.postrender.coordinator", qos: .userInitiated)
    private let videoFeedQueue = DispatchQueue(label: "com.horizoncam5s.postrender.video", qos: .userInitiated)
    private let audioFeedQueue = DispatchQueue(label: "com.horizoncam5s.postrender.audio", qos: .userInitiated)

    private let cancelLock = NSLock()
    private var isCancelled = false

    func cancelCurrentRender() {
        cancelLock.lock()
        isCancelled = true
        cancelLock.unlock()
    }

    private func checkCancelled() -> Bool {
        cancelLock.lock()
        let c = isCancelled
        cancelLock.unlock()
        return c
    }

    func renderStabilizedTake(
        _ take: HCRecordedTake,
        params: HCStabilizeParamsObjC,
        saveToPhotos: Bool,
        progress: @escaping (Double, Int, Int) -> Void,
        completion: @escaping (URL?, Bool, Double, Double) -> Void
    ) {
        cancelLock.lock()
        isCancelled = false
        cancelLock.unlock()

        renderQueue.async { [weak self] in
            guard let self = self else { return }

            var bgTaskID: UIBackgroundTaskIdentifier = .invalid
            DispatchQueue.main.sync {
                bgTaskID = UIApplication.shared.beginBackgroundTask(withName: "HorizonCam5sPostRender") {
                    self.cancelCurrentRender()
                }
            }
            let endBgTask = {
                if bgTaskID != .invalid {
                    let tid = bgTaskID
                    bgTaskID = .invalid
                    DispatchQueue.main.async {
                        UIApplication.shared.endBackgroundTask(tid)
                    }
                }
            }

            let bridge = HCUltraOfflineBridge()
            guard bridge.prepare(withSidecarPath: take.sidecarURL.path, params: params), bridge.valid else {
                endBgTask()
                DispatchQueue.main.async { completion(nil, false, 1.0, 0.0) }
                return
            }

            let asset = AVURLAsset(url: take.rawMovURL)
            guard let vTrack = asset.tracks(withMediaType: .video).first else {
                endBgTask()
                DispatchQueue.main.async { completion(nil, false, 1.0, 0.0) }
                return
            }

            let outURL = HCLookaheadRecorder.takesDirectory.appendingPathComponent("\(take.uuid)_stab.mov")
            try? FileManager.default.removeItem(at: outURL)

            do {
                let reader = try AVAssetReader(asset: asset)
                let vOut = AVAssetReaderTrackOutput(track: vTrack, outputSettings: [
                    kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
                    kCVPixelBufferMetalCompatibilityKey as String: true
                ])
                vOut.alwaysCopiesSampleData = false
                guard reader.canAdd(vOut) else {
                    endBgTask()
                    DispatchQueue.main.async { completion(nil, false, 1.0, 0.0) }
                    return
                }
                reader.add(vOut)

                var aOut: AVAssetReaderTrackOutput?
                if !take.isTimeLapse && !take.isSloMo,
                   let aTrack = asset.tracks(withMediaType: .audio).first {
                    let ao = AVAssetReaderTrackOutput(track: aTrack, outputSettings: nil)
                    ao.alwaysCopiesSampleData = false
                    if reader.canAdd(ao) {
                        reader.add(ao)
                        aOut = ao
                    }
                }

                let writer = try AVAssetWriter(outputURL: outURL, fileType: .mov)
                writer.shouldOptimizeForNetworkUse = true

                let outW = Int(bridge.outWidth > 0 ? bridge.outWidth : UInt32(vTrack.naturalSize.width))
                let outH = Int(bridge.outHeight > 0 ? bridge.outHeight : UInt32(vTrack.naturalSize.height))
                let fpsInt = max(1, Int(round(bridge.nominalFps > 1.0 ? bridge.nominalFps : take.nominalFps)))
                let bitrateMbps = (outH >= 1000) ? 28 : 24

                let vIn = AVAssetWriterInput(mediaType: .video, outputSettings: [
                    AVVideoCodecKey: AVVideoCodecType.h264,
                    AVVideoWidthKey: outW,
                    AVVideoHeightKey: outH,
                    AVVideoCompressionPropertiesKey: [
                        AVVideoAverageBitRateKey: bitrateMbps * 1_000_000,
                        AVVideoProfileLevelKey: AVVideoProfileLevelH264HighAutoLevel,
                        AVVideoH264EntropyModeKey: AVVideoH264EntropyModeCABAC,
                        AVVideoMaxKeyFrameIntervalKey: max(1, fpsInt / 2),
                        AVVideoExpectedSourceFrameRateKey: fpsInt
                    ]
                ])
                vIn.expectsMediaDataInRealTime = false
                vIn.transform = HCLookaheadRecorder.quickTimeTransform(
                    quadrantDeg: bridge.recordedQuadrantDeg,
                    width: outW,
                    height: outH
                )

                let adaptor = AVAssetWriterInputPixelBufferAdaptor(
                    assetWriterInput: vIn,
                    sourcePixelBufferAttributes: [
                        kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
                        kCVPixelBufferWidthKey as String: outW,
                        kCVPixelBufferHeightKey as String: outH,
                        kCVPixelBufferMetalCompatibilityKey as String: true
                    ]
                )
                guard writer.canAdd(vIn) else {
                    endBgTask()
                    DispatchQueue.main.async { completion(nil, false, 1.0, 0.0) }
                    return
                }
                writer.add(vIn)

                var aIn: AVAssetWriterInput?
                if aOut != nil {
                    let ai = AVAssetWriterInput(mediaType: .audio, outputSettings: nil)
                    ai.expectsMediaDataInRealTime = false
                    if writer.canAdd(ai) {
                        writer.add(ai)
                        aIn = ai
                    } else {
                        aOut = nil
                    }
                }

                guard reader.startReading(), writer.startWriting() else {
                    endBgTask()
                    DispatchQueue.main.async { completion(nil, false, 1.0, 0.0) }
                    return
                }

                // Pull first video frame to anchor session start PTS cleanly
                var firstPts: CMTime = .zero
                var frameIdx = 0
                let total = max(1, Int(bridge.frameCount))

                autoreleasepool {
                    if let firstSample = vOut.copyNextSampleBuffer() {
                        firstPts = CMSampleBufferGetPresentationTimeStamp(firstSample)
                        writer.startSession(atSourceTime: firstPts)
                        if let srcPB = CMSampleBufferGetImageBuffer(firstSample),
                           let pool = adaptor.pixelBufferPool {
                            var dstPBOpt: CVPixelBuffer?
                            if CVPixelBufferPoolCreatePixelBuffer(kCFAllocatorDefault, pool, &dstPBOpt) == kCVReturnSuccess,
                               let dstPB = dstPBOpt,
                               bridge.warpPixelBuffer(srcPB, into: dstPB, frameIndex: 0) {
                                _ = adaptor.append(dstPB, withPresentationTime: firstPts)
                            }
                        }
                        frameIdx = 1
                        DispatchQueue.main.async {
                            progress(min(1.0, Double(frameIdx) / Double(total)), min(frameIdx, total), total)
                        }
                    } else {
                        writer.startSession(atSourceTime: .zero)
                    }
                }

                let ioGroup = DispatchGroup()

                ioGroup.enter()
                var videoDone = false
                vIn.requestMediaDataWhenReady(on: self.videoFeedQueue) {
                    while vIn.isReadyForMoreMediaData && !videoDone {
                        if self.checkCancelled() {
                            videoDone = true
                            vIn.markAsFinished()
                            ioGroup.leave()
                            return
                        }
                        var gotSample = false
                        autoreleasepool {
                            guard let sample = vOut.copyNextSampleBuffer() else {
                                return
                            }
                            gotSample = true
                            if let srcPB = CMSampleBufferGetImageBuffer(sample),
                               let pool = adaptor.pixelBufferPool {
                                var dstPBOpt: CVPixelBuffer?
                                if CVPixelBufferPoolCreatePixelBuffer(kCFAllocatorDefault, pool, &dstPBOpt) == kCVReturnSuccess,
                                   let dstPB = dstPBOpt,
                                   bridge.warpPixelBuffer(srcPB, into: dstPB, frameIndex: UInt(frameIdx)) {
                                    _ = adaptor.append(dstPB, withPresentationTime: CMSampleBufferGetPresentationTimeStamp(sample))
                                }
                            }
                            frameIdx += 1
                            if frameIdx % 4 == 0 || frameIdx >= total {
                                let done = min(frameIdx, total)
                                let frac = min(1.0, Double(done) / Double(total))
                                DispatchQueue.main.async { progress(frac, done, total) }
                            }
                        }
                        if !gotSample {
                            videoDone = true
                            vIn.markAsFinished()
                            ioGroup.leave()
                            return
                        }
                    }
                }

                if let audioReaderOut = aOut, let audioWriterIn = aIn {
                    ioGroup.enter()
                    var audioDone = false
                    audioWriterIn.requestMediaDataWhenReady(on: self.audioFeedQueue) {
                        while audioWriterIn.isReadyForMoreMediaData && !audioDone {
                            if self.checkCancelled() {
                                audioDone = true
                                audioWriterIn.markAsFinished()
                                ioGroup.leave()
                                return
                            }
                            var gotAudio = false
                            autoreleasepool {
                                guard let aSample = audioReaderOut.copyNextSampleBuffer() else {
                                    return
                                }
                                gotAudio = true
                                let aPts = CMSampleBufferGetPresentationTimeStamp(aSample)
                                if CMTimeCompare(aPts, firstPts) >= 0 {
                                    _ = audioWriterIn.append(aSample)
                                }
                            }
                            if !gotAudio {
                                audioDone = true
                                audioWriterIn.markAsFinished()
                                ioGroup.leave()
                                return
                            }
                        }
                    }
                }

                ioGroup.wait()

                if self.checkCancelled() {
                    reader.cancelReading()
                    writer.cancelWriting()
                    try? FileManager.default.removeItem(at: outURL)
                    bridge.flushTextureCache()
                    endBgTask()
                    DispatchQueue.main.async { completion(nil, false, 1.0, 0.0) }
                    return
                }

                let finishSem = DispatchSemaphore(value: 0)
                writer.finishWriting { finishSem.signal() }
                finishSem.wait()
                bridge.flushTextureCache()

                let avgZoom = bridge.avgZoom
                let maxHorErr = bridge.maxHorizonErrorDeg

                if writer.status == .completed {
                    HCLookaheadRecorder.pruneOldTakes(keepLatest: 3)
                    if saveToPhotos {
                        HCPhotosManager.saveVideoToPhotos(url: outURL) { saved in
                            endBgTask()
                            completion(outURL, saved, avgZoom, maxHorErr)
                        }
                    } else {
                        endBgTask()
                        DispatchQueue.main.async { completion(outURL, false, avgZoom, maxHorErr) }
                    }
                } else {
                    try? FileManager.default.removeItem(at: outURL)
                    endBgTask()
                    DispatchQueue.main.async { completion(nil, false, 1.0, 0.0) }
                }
            } catch {
                try? FileManager.default.removeItem(at: outURL)
                endBgTask()
                DispatchQueue.main.async { completion(nil, false, 1.0, 0.0) }
            }
        }
    }
}
