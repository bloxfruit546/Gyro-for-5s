import AVFoundation
import CoreVideo
import Foundation
import UIKit

struct HCRecordedTake {
    let uuid: String
    let movURL: URL
    let sidecarURL: URL?
    let thumbnail: UIImage?
    let durationSec: Double
}

final class HCLookaheadRecorder {
    private struct BufferedVideoFrame {
        let pixelBuffer: CVPixelBuffer
        let pts: CMTime
        let frameMidSec: Double
        let exposureSec: Float
        let iso: Float
    }

    private let writerQueue = DispatchQueue(label: "com.horizoncam5s.recorder.writer", qos: .userInitiated)
    private let bridge: HCLiveStabilizerSessionBridge

    private var assetWriter: AVAssetWriter?
    private var videoInput: AVAssetWriterInput?
    private var audioInput: AVAssetWriterInput?
    private var pixelBufferAdaptor: AVAssetWriterInputPixelBufferAdaptor?
    private var sidecarWriter: HCSidecarWriterObjC?

    private var ringBuffer: [BufferedVideoFrame] = []
    private var windowTimestamps: [NSNumber] = []
    private var lookaheadDepth: Int = 12
    private var outWidth: Int = 1920
    private var outHeight: Int = 1080
    private var activeUUID: String = ""
    private var activeMovURL: URL?
    private var activeSidecarURL: URL?
    private var sessionStarted = false
    private var startPts: CMTime = .invalid
    private var lastPts: CMTime = .invalid
    private var frameCounter: UInt32 = 0
    private var isTimeLapse = false
    private var timeLapseSkipCounter = 0
    private var timeLapseOutFrameIdx: Int64 = 0
    private var latestThumbnail: UIImage?

    private(set) var isRecording = false

    static var takesDirectory: URL {
        let docs = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
        let dir = docs.appendingPathComponent("HorizonTakes", isDirectory: true)
        if !FileManager.default.fileExists(atPath: dir.path) {
            try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true, attributes: nil)
        }
        return dir
    }

    init(bridge: HCLiveStabilizerSessionBridge) {
        self.bridge = bridge
    }

    func startRecording(
        sensorConfig: HCSensorConfigObjC,
        horizonMode: HCHorizonLockModeObjC,
        mode: HCCameraMode,
        videoTransform: CGAffineTransform,
        saveUltraSidecar: Bool,
        hasAudio: Bool
    ) -> Bool {
        var startedOk = false
        writerQueue.sync {
            guard !isRecording else { return }

            let uuid = UUID().uuidString.prefix(8).lowercased() + "_" + String(Int(Date().timeIntervalSince1970))
            let movURL = Self.takesDirectory.appendingPathComponent("\(uuid).mov")
            let scURL = saveUltraSidecar ? Self.takesDirectory.appendingPathComponent("\(uuid).hcmeta") : nil
            try? FileManager.default.removeItem(at: movURL)
            if let s = scURL { try? FileManager.default.removeItem(at: s) }

            let w = Int(sensorConfig.outWidth)
            let h = Int(sensorConfig.outHeight)
            let fpsInt = max(1, Int(round(sensorConfig.nominalFps)))
            let bitrateMbps = (h >= 1000) ? 35 : (fpsInt >= 60 ? 38 : 24)

            do {
                let writer = try AVAssetWriter(outputURL: movURL, fileType: .mov)
                writer.shouldOptimizeForNetworkUse = true

                let compProps: [String: Any] = [
                    AVVideoAverageBitRateKey: bitrateMbps * 1_000_000,
                    AVVideoProfileLevelKey: AVVideoProfileLevelH264High41,
                    AVVideoH264EntropyModeKey: AVVideoH264EntropyModeCABAC,
                    AVVideoMaxKeyFrameIntervalKey: max(1, fpsInt / 2),
                    AVVideoExpectedSourceFrameRateKey: fpsInt
                ]
                let vSettings: [String: Any] = [
                    AVVideoCodecKey: AVVideoCodecType.h264,
                    AVVideoWidthKey: w,
                    AVVideoHeightKey: h,
                    AVVideoCompressionPropertiesKey: compProps
                ]
                let vIn = AVAssetWriterInput(mediaType: .video, outputSettings: vSettings)
                vIn.expectsMediaDataInRealTime = true
                vIn.transform = videoTransform

                let adaptorAttrs: [String: Any] = [
                    kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
                    kCVPixelBufferWidthKey as String: w,
                    kCVPixelBufferHeightKey as String: h,
                    kCVPixelBufferMetalCompatibilityKey as String: true
                ]
                let adaptor = AVAssetWriterInputPixelBufferAdaptor(
                    assetWriterInput: vIn,
                    sourcePixelBufferAttributes: adaptorAttrs
                )
                guard writer.canAdd(vIn) else { return }
                writer.add(vIn)

                var aIn: AVAssetWriterInput?
                if hasAudio && mode != .timeLapse && mode != .sloMo {
                    let aSettings: [String: Any] = [
                        AVFormatIDKey: kAudioFormatMPEG4AAC,
                        AVNumberOfChannelsKey: 1,
                        AVSampleRateKey: 44100.0,
                        AVEncoderBitRateKey: 128000
                    ]
                    let ai = AVAssetWriterInput(mediaType: .audio, outputSettings: aSettings)
                    ai.expectsMediaDataInRealTime = true
                    if writer.canAdd(ai) {
                        writer.add(ai)
                        aIn = ai
                    }
                }

                guard writer.startWriting() else { return }

                var scWriter: HCSidecarWriterObjC?
                if let sURL = scURL {
                    let sw = HCSidecarWriterObjC()
                    if sw.open(atPath: sURL.path, sensorConfig: sensorConfig, horizonMode: horizonMode) {
                        scWriter = sw
                    }
                }

                self.assetWriter = writer
                self.videoInput = vIn
                self.audioInput = aIn
                self.pixelBufferAdaptor = adaptor
                self.sidecarWriter = scWriter
                self.ringBuffer.removeAll(keepingCapacity: true)
                self.windowTimestamps.removeAll(keepingCapacity: true)
                self.outWidth = w
                self.outHeight = h
                self.activeUUID = uuid
                self.activeMovURL = movURL
                self.activeSidecarURL = scURL
                self.sessionStarted = false
                self.startPts = .invalid
                self.lastPts = .invalid
                self.frameCounter = 0
                self.isTimeLapse = (mode == .timeLapse)
                self.timeLapseSkipCounter = 0
                self.timeLapseOutFrameIdx = 0
                self.latestThumbnail = nil
                self.lookaheadDepth = (fpsInt >= 100) ? 16 : (fpsInt >= 55 ? 14 : 12)
                self.isRecording = true
                startedOk = true
            } catch {
                startedOk = false
            }
        }
        return startedOk
    }

    func pushImuGyro(timestampSec: Double, gx: Double, gy: Double, gz: Double) {
        writerQueue.async { [weak self] in
            _ = self?.sidecarWriter?.writeGyroTimestamp(timestampSec, gx: gx, gy: gy, gz: gz)
        }
    }

    func pushImuAccel(timestampSec: Double, ax: Double, ay: Double, az: Double) {
        writerQueue.async { [weak self] in
            _ = self?.sidecarWriter?.writeAccelTimestamp(timestampSec, ax: ax, ay: ay, az: az)
        }
    }

    func enqueueVideoFrame(
        pixelBuffer: CVPixelBuffer,
        pts: CMTime,
        frameMidSec: Double,
        exposureSec: Float,
        iso: Float
    ) {
        writerQueue.async { [weak self] in
            guard let self = self, self.isRecording else { return }

            if self.isTimeLapse {
                self.timeLapseSkipCounter += 1
                if self.timeLapseSkipCounter % 15 != 1 {
                    return
                }
            }

            // Dynamic 1GB RAM Jetsam Guard: trim lookahead depth if footprint > 220 MB
            let ramMB = HCSystemProbe.currentPhysFootprintMB()
            let safeDepth = (ramMB > 220.0) ? 4 : self.lookaheadDepth

            let item = BufferedVideoFrame(
                pixelBuffer: pixelBuffer,
                pts: pts,
                frameMidSec: frameMidSec,
                exposureSec: exposureSec,
                iso: iso
            )
            self.ringBuffer.append(item)
            self.windowTimestamps.append(NSNumber(value: frameMidSec))

            if self.latestThumbnail == nil {
                self.latestThumbnail = Self.makeThumbnail(from: pixelBuffer)
            }

            if self.ringBuffer.count > safeDepth {
                self.flushOldestFrame()
            }
        }
    }

    func enqueueAudioSample(_ sampleBuffer: CMSampleBuffer) {
        writerQueue.async { [weak self] in
            guard let self = self,
                  self.isRecording,
                  self.sessionStarted,
                  let writer = self.assetWriter,
                  writer.status == .writing,
                  let aIn = self.audioInput,
                  aIn.isReadyForMoreMediaData else {
                return
            }
            aIn.append(sampleBuffer)
        }
    }

    func stopRecording(completion: @escaping (HCRecordedTake?) -> Void) {
        writerQueue.async { [weak self] in
            guard let self = self, self.isRecording else {
                DispatchQueue.main.async { completion(nil) }
                return
            }
            self.isRecording = false

            // Flush remaining lookahead frames (~0.35s)
            while !self.ringBuffer.isEmpty {
                self.flushOldestFrame()
            }

            self.videoInput?.markAsFinished()
            self.audioInput?.markAsFinished()
            self.sidecarWriter?.close()
            self.sidecarWriter = nil

            guard let writer = self.assetWriter, let movURL = self.activeMovURL else {
                DispatchQueue.main.async { completion(nil) }
                return
            }

            let durSec: Double
            if self.startPts.isValid && self.lastPts.isValid {
                durSec = max(0.0, CMTimeGetSeconds(CMTimeSubtract(self.lastPts, self.startPts)))
            } else {
                durSec = 0.0
            }

            let uuid = self.activeUUID
            let scURL = self.activeSidecarURL
            let thumb = self.latestThumbnail

            writer.finishWriting { [weak self] in
                self?.bridge.flushTextureCache()
                self?.assetWriter = nil
                self?.videoInput = nil
                self?.audioInput = nil
                self?.pixelBufferAdaptor = nil

                let take: HCRecordedTake?
                if writer.status == .completed {
                    take = HCRecordedTake(
                        uuid: uuid,
                        movURL: movURL,
                        sidecarURL: scURL,
                        thumbnail: thumb,
                        durationSec: durSec
                    )
                } else {
                    try? FileManager.default.removeItem(at: movURL)
                    take = nil
                }
                DispatchQueue.main.async {
                    completion(take)
                }
            }
        }
    }

    private func flushOldestFrame() {
        guard !ringBuffer.isEmpty,
              let writer = assetWriter,
              writer.status == .writing,
              let vIn = videoInput,
              let adaptor = pixelBufferAdaptor,
              let pool = adaptor.pixelBufferPool else {
            if !ringBuffer.isEmpty {
                ringBuffer.removeFirst()
                windowTimestamps.removeFirst()
            }
            return
        }

        let oldest = ringBuffer.first!
        let writePts: CMTime
        if isTimeLapse {
            writePts = CMTime(value: timeLapseOutFrameIdx, timescale: 30)
            timeLapseOutFrameIdx += 1
        } else {
            writePts = oldest.pts
        }

        if !sessionStarted {
            writer.startSession(atSourceTime: writePts)
            sessionStarted = true
            startPts = writePts
        }
        lastPts = writePts

        var dstPBOpt: CVPixelBuffer?
        let status = CVPixelBufferPoolCreatePixelBuffer(kCFAllocatorDefault, pool, &dstPBOpt)
        if status == kCVReturnSuccess, let dstPB = dstPBOpt, vIn.isReadyForMoreMediaData {
            let warped = bridge.renderLookaheadPixelBuffer(
                oldest.pixelBuffer,
                into: dstPB,
                windowFrameMid: windowTimestamps,
                targetIndex: 0
            )
            if warped {
                _ = adaptor.append(dstPB, withPresentationTime: writePts)
                _ = sidecarWriter?.writeFrameIndex(
                    frameCounter,
                    ptsSec: CMTimeGetSeconds(writePts),
                    exposureSec: oldest.exposureSec,
                    iso: oldest.iso
                )
                frameCounter += 1
            }
        }

        ringBuffer.removeFirst()
        windowTimestamps.removeFirst()
    }

    private static func makeThumbnail(from pixelBuffer: CVPixelBuffer) -> UIImage? {
        let ciImage = CIImage(cvPixelBuffer: pixelBuffer)
        let ctx = CIContext(options: nil)
        guard let cgImg = ctx.createCGImage(ciImage, from: CGRect(x: 0, y: 0, width: 320, height: 180)) else {
            return nil
        }
        return UIImage(cgImage: cgImg)
    }
}
