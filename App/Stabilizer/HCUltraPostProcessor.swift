import AVFoundation
import CoreMedia
import CoreVideo
import Foundation
import UIKit

struct HCRenderStats {
    let avgZoom: Double
    let maxHorErrDeg: Double
    let solvedOffsetMs: Double
    let refinerApplied: Bool
    let footstep2DRmsPx: Double
}

/// Post-shoot full-clip Cinema Stabilization renderer v3.0.0.
/// Runs OpticalAutoSync + CalibrationRefiner + Zero-Phase 6D VQF/Mahony + L1 Optimal Path +
/// 160x90 Footstep 2D Polish + 64-slice RS Metal 8x8 Lanczos-4 + 3-Frame Temporal Edge Fill.
final class HCUltraPostProcessor {
    private let renderQueue = DispatchQueue(label: "com.horizoncam5s.postrender.coordinator", qos: .userInitiated)
    private let videoFeedQueue = DispatchQueue(label: "com.horizoncam5s.postrender.video", qos: .userInitiated)
    private let audioFeedQueue = DispatchQueue(label: "com.horizoncam5s.postrender.audio", qos: .userInitiated)

    private let cancelLock = NSLock()
    private var isCancelled = false
    private(set) var lastRenderStats: HCRenderStats?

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
        exportSloMoQuarterSpeed: Bool = false,
        protectedUUIDs: Set<String> = [],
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

            let asset = AVURLAsset(url: take.rawMovURL)
            guard let vTrack = asset.tracks(withMediaType: .video).first else {
                endBgTask()
                DispatchQueue.main.async { completion(nil, false, 1.0, 0.0) }
                return
            }

            let bridge = HCUltraOfflineBridge()
            bridge.resetAutoSyncFrames()
            let calibCacheURL = HCLookaheadRecorder.takesDirectory.appendingPathComponent("\(take.uuid).calib.json")
            let priorKey = take.isSloMo ? "720p120" : "1080p30"
            _ = bridge.beginAnalysis(
                withSidecarPath: take.sidecarURL.path,
                params: params,
                calibCachePath: calibCacheURL.path,
                modePriorKey: priorKey
            )

            // Pass 1: Multi-segment OpticalAutoSync + Closed-Loop CalibrationRefiner + 160x90 Footstep 2D scan
            if let scanReader = try? AVAssetReader(asset: asset) {
                let scanOut = AVAssetReaderTrackOutput(track: vTrack, outputSettings: [
                    kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
                ])
                scanOut.alwaysCopiesSampleData = false
                if scanReader.canAdd(scanOut) {
                    scanReader.add(scanOut)
                    if scanReader.startReading() {
                        var scanIdx: UInt = 0
                        while !self.checkCancelled() {
                            var doneScan = false
                            autoreleasepool {
                                guard let sample = scanOut.copyNextSampleBuffer() else {
                                    doneScan = true
                                    return
                                }
                                let ptsSec = CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(sample))
                                if let pb = CMSampleBufferGetImageBuffer(sample) {
                                    bridge.pushAnalysisPixelBuffer(pb, ptsSec: ptsSec, frameIndex: scanIdx)
                                    scanIdx += 1
                                }
                            }
                            if doneScan { break }
                        }
                        scanReader.cancelReading()
                    }
                }
            }

            guard !self.checkCancelled(),
                  bridge.prepare(withSidecarPath: take.sidecarURL.path, params: params),
                  bridge.valid else {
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

                let slowStretch = (take.isSloMo && exportSloMoQuarterSpeed)
                var aOut: AVAssetReaderTrackOutput?
                if !take.isTimeLapse && !slowStretch,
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
                let rawFps = bridge.nominalFps > 1.0 ? bridge.nominalFps : take.nominalFps
                let fpsInt = slowStretch ? 30 : max(1, Int(round(rawFps)))
                let bitrateMbps = (outH >= 1000) ? 28 : 24

                let vIn = AVAssetWriterInput(mediaType: .video, outputSettings: [
                    AVVideoCodecKey: AVVideoCodecType.h264,
                    AVVideoWidthKey: outW,
                    AVVideoHeightKey: outH,
                    AVVideoCompressionPropertiesKey: [
                        AVVideoAverageBitRateKey: bitrateMbps * 1_000_000,
                        AVVideoProfileLevelKey: AVVideoProfileLevelH264HighAutoLevel,
                        AVVideoH264EntropyModeKey: AVVideoH264EntropyModeCABAC,
                        AVVideoMaxKeyFrameIntervalKey: max(1, fpsInt),
                        AVVideoAllowFrameReorderingKey: false,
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
                        let outFirstPts = slowStretch ? .zero : firstPts
                        writer.startSession(atSourceTime: outFirstPts)
                        if let srcPB = CMSampleBufferGetImageBuffer(firstSample),
                           let pool = adaptor.pixelBufferPool {
                            var dstPBOpt: CVPixelBuffer?
                            if CVPixelBufferPoolCreatePixelBuffer(kCFAllocatorDefault, pool, &dstPBOpt) == kCVReturnSuccess,
                               let dstPB = dstPBOpt,
                               bridge.warpPixelBuffer(srcPB, into: dstPB, ptsSec: CMTimeGetSeconds(firstPts), frameIndex: 0) {
                                _ = adaptor.append(dstPB, withPresentationTime: outFirstPts)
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
                            let rawPts = CMSampleBufferGetPresentationTimeStamp(sample)
                            let outPts: CMTime
                            if slowStretch {
                                let rel = CMTimeSubtract(rawPts, firstPts)
                                outPts = CMTimeMultiplyByFloat64(rel, multiplier: 4.0)
                            } else {
                                outPts = rawPts
                            }
                            if let srcPB = CMSampleBufferGetImageBuffer(sample),
                               let pool = adaptor.pixelBufferPool {
                                var dstPBOpt: CVPixelBuffer?
                                if CVPixelBufferPoolCreatePixelBuffer(kCFAllocatorDefault, pool, &dstPBOpt) == kCVReturnSuccess,
                                   let dstPB = dstPBOpt,
                                   bridge.warpPixelBuffer(srcPB, into: dstPB, ptsSec: CMTimeGetSeconds(rawPts), frameIndex: UInt(frameIdx)) {
                                    _ = adaptor.append(dstPB, withPresentationTime: outPts)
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
                self.lastRenderStats = HCRenderStats(
                    avgZoom: avgZoom,
                    maxHorErrDeg: maxHorErr,
                    solvedOffsetMs: bridge.solvedOffsetMs,
                    refinerApplied: bridge.refinerApplied,
                    footstep2DRmsPx: bridge.footstep2DRmsPx
                )

                if writer.status == .completed {
                    HCLookaheadRecorder.pruneOldTakes(keepLatest: 10, protectedUUIDs: protectedUUIDs)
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
