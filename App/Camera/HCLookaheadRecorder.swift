import AVFoundation
import CoreMedia
import CoreVideo
import Foundation
import UIKit

struct HCRecordedTake {
    let uuid: String
    let rawMovURL: URL
    var stabilizedMovURL: URL?
    let sidecarURL: URL
    let thumbnail: UIImage?
    let durationSec: Double
    let quadrantDeg: Int32
    let nominalFps: Double
    let isTimeLapse: Bool
    let isSloMo: Bool

    var movURL: URL {
        return stabilizedMovURL ?? rawMovURL
    }
}

/// Zero-lag direct hardware H.264 raw recorder + 200Hz IMU sidecar writer.
/// Zero Metal/CPU warp happens during capture, keeping iPhone 5s A7 at locked 30/60/120fps.
final class HCLookaheadRecorder {
    private let writerQueue = DispatchQueue(label: "com.horizoncam5s.recorder.writer", qos: .userInitiated)
    private let bridge: HCLiveStabilizerSessionBridge

    private var assetWriter: AVAssetWriter?
    private var videoInput: AVAssetWriterInput?
    private var audioInput: AVAssetWriterInput?
    private var sidecarWriter: HCSidecarWriterObjC?

    private var activeUUID: String = ""
    private var activeRawMovURL: URL?
    private var activeSidecarURL: URL?
    private var sessionStarted = false
    private var startPts: CMTime = .invalid
    private var lastPts: CMTime = .invalid
    private var frameCounter: UInt32 = 0
    private var activeQuadrantDeg: Int32 = 90
    private var activeNominalFps: Double = 30.0
    private var isTimeLapse = false
    private var isSloMo = false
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

    static func quickTimeTransform(quadrantDeg: Int32, width: Int, height: Int) -> CGAffineTransform {
        let norm = ((quadrantDeg % 360) + 360) % 360
        switch norm {
        case 90:
            return CGAffineTransform(rotationAngle: .pi / 2.0)
        case 270:
            return CGAffineTransform(rotationAngle: -.pi / 2.0)
        case 180:
            return CGAffineTransform(rotationAngle: .pi)
        default:
            return .identity
        }
    }

    static func pruneOldTakes(keepLatest: Int = 3) {
        let fm = FileManager.default
        let dir = takesDirectory
        guard let urls = try? fm.contentsOfDirectory(
            at: dir,
            includingPropertiesForKeys: [.contentModificationDateKey],
            options: [.skipsHiddenFiles]
        ) else { return }

        let metas = urls.filter { $0.pathExtension == "hcmeta" }
        guard metas.count > keepLatest else { return }

        let sorted = metas.sorted { a, b in
            let da = (try? a.resourceValues(forKeys: [.contentModificationDateKey]).contentModificationDate) ?? .distantPast
            let db = (try? b.resourceValues(forKeys: [.contentModificationDateKey]).contentModificationDate) ?? .distantPast
            return da > db
        }

        for oldMeta in sorted.dropFirst(keepLatest) {
            let uuid = oldMeta.deletingPathExtension().lastPathComponent
            try? fm.removeItem(at: oldMeta)
            try? fm.removeItem(at: dir.appendingPathComponent("raw_\(uuid).mov"))
            try? fm.removeItem(at: dir.appendingPathComponent("\(uuid)_stab.mov"))
            try? fm.removeItem(at: dir.appendingPathComponent("\(uuid).mov"))
        }
    }

    func startRecording(
        sensorConfig: HCSensorConfigObjC,
        horizonMode: HCHorizonLockModeObjC,
        mode: HCCameraMode,
        quadrantDeg: Int32,
        hasAudio: Bool
    ) -> Bool {
        var startedOk = false
        writerQueue.sync {
            guard !isRecording else { return }

            let uuid = UUID().uuidString.prefix(8).lowercased() + "_" + String(Int(Date().timeIntervalSince1970))
            let rawURL = Self.takesDirectory.appendingPathComponent("raw_\(uuid).mov")
            let scURL = Self.takesDirectory.appendingPathComponent("\(uuid).hcmeta")
            try? FileManager.default.removeItem(at: rawURL)
            try? FileManager.default.removeItem(at: scURL)

            let inW = Int(sensorConfig.inWidth)
            let inH = Int(sensorConfig.inHeight)
            let fpsInt = max(1, Int(round(sensorConfig.nominalFps)))
            let bitrateMbps = (inH >= 1000) ? 38 : (fpsInt >= 60 ? 34 : 26)

            do {
                let writer = try AVAssetWriter(outputURL: rawURL, fileType: .mov)
                writer.shouldOptimizeForNetworkUse = false

                let compProps: [String: Any] = [
                    AVVideoAverageBitRateKey: bitrateMbps * 1_000_000,
                    AVVideoProfileLevelKey: AVVideoProfileLevelH264HighAutoLevel,
                    AVVideoH264EntropyModeKey: AVVideoH264EntropyModeCABAC,
                    AVVideoMaxKeyFrameIntervalKey: max(1, fpsInt / 2),
                    AVVideoExpectedSourceFrameRateKey: fpsInt
                ]
                let vSettings: [String: Any] = [
                    AVVideoCodecKey: AVVideoCodecType.h264,
                    AVVideoWidthKey: inW,
                    AVVideoHeightKey: inH,
                    AVVideoCompressionPropertiesKey: compProps
                ]
                let vIn = AVAssetWriterInput(mediaType: .video, outputSettings: vSettings)
                vIn.expectsMediaDataInRealTime = true
                vIn.transform = Self.quickTimeTransform(quadrantDeg: quadrantDeg, width: inW, height: inH)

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

                let sw = HCSidecarWriterObjC()
                guard sw.open(
                    atPath: scURL.path,
                    sensorConfig: sensorConfig,
                    horizonMode: horizonMode,
                    quadrantDeg: Int32(quadrantDeg),
                    biasX: self.bridge.currentBiasX,
                    biasY: self.bridge.currentBiasY,
                    biasZ: self.bridge.currentBiasZ
                ) else {
                    writer.cancelWriting()
                    return
                }

                self.assetWriter = writer
                self.videoInput = vIn
                self.audioInput = aIn
                self.sidecarWriter = sw
                self.activeUUID = uuid
                self.activeRawMovURL = rawURL
                self.activeSidecarURL = scURL
                self.sessionStarted = false
                self.startPts = .invalid
                self.lastPts = .invalid
                self.frameCounter = 0
                self.activeQuadrantDeg = quadrantDeg
                self.activeNominalFps = sensorConfig.nominalFps
                self.isTimeLapse = (mode == .timeLapse)
                self.isSloMo = (mode == .sloMo)
                self.timeLapseSkipCounter = 0
                self.timeLapseOutFrameIdx = 0
                self.latestThumbnail = nil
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

    func enqueueVideoSample(
        _ sampleBuffer: CMSampleBuffer,
        ptsSec: Double,
        exposureSec: Float,
        iso: Float
    ) {
        writerQueue.async { [weak self] in
            guard let self = self,
                  self.isRecording,
                  let writer = self.assetWriter,
                  writer.status == .writing,
                  let vIn = self.videoInput else {
                return
            }

            if self.isTimeLapse {
                self.timeLapseSkipCounter += 1
                if self.timeLapseSkipCounter % 15 != 1 {
                    return
                }
            }

            let sampleToWrite: CMSampleBuffer
            let writePts: CMTime
            if self.isTimeLapse {
                let targetPts = CMTime(value: self.timeLapseOutFrameIdx, timescale: 30)
                let targetDur = CMTime(value: 1, timescale: 30)
                var timing = CMSampleTimingInfo(
                    duration: targetDur,
                    presentationTimeStamp: targetPts,
                    decodeTimeStamp: .invalid
                )
                var retimed: CMSampleBuffer?
                let err = CMSampleBufferCreateCopyWithNewTiming(
                    allocator: kCFAllocatorDefault,
                    sampleBuffer: sampleBuffer,
                    sampleTimingEntryCount: 1,
                    sampleTimingArray: &timing,
                    sampleBufferOut: &retimed
                )
                guard err == noErr, let copySB = retimed else { return }
                sampleToWrite = copySB
                writePts = targetPts
            } else {
                sampleToWrite = sampleBuffer
                writePts = CMSampleBufferGetPresentationTimeStamp(sampleBuffer)
            }

            if !self.sessionStarted {
                writer.startSession(atSourceTime: writePts)
                self.sessionStarted = true
                self.startPts = writePts
            }

            guard vIn.isReadyForMoreMediaData else { return }

            if vIn.append(sampleToWrite) {
                self.lastPts = writePts
                if self.isTimeLapse {
                    self.timeLapseOutFrameIdx += 1
                }
                if self.latestThumbnail == nil, let pb = CMSampleBufferGetImageBuffer(sampleBuffer) {
                    self.latestThumbnail = Self.makeThumbnail(from: pb)
                }
                _ = self.sidecarWriter?.writeFrameIndex(
                    self.frameCounter,
                    ptsSec: ptsSec,
                    exposureSec: exposureSec,
                    iso: iso
                )
                self.frameCounter += 1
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

            self.videoInput?.markAsFinished()
            self.audioInput?.markAsFinished()
            self.sidecarWriter?.close()
            self.sidecarWriter = nil

            guard let writer = self.assetWriter,
                  let rawURL = self.activeRawMovURL,
                  let scURL = self.activeSidecarURL else {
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
            let thumb = self.latestThumbnail
            let quad = self.activeQuadrantDeg
            let fps = self.activeNominalFps
            let tl = self.isTimeLapse
            let sm = self.isSloMo
            let framesWritten = self.frameCounter

            writer.finishWriting { [weak self] in
                self?.assetWriter = nil
                self?.videoInput = nil
                self?.audioInput = nil

                let take: HCRecordedTake?
                if writer.status == .completed && framesWritten > 0 {
                    take = HCRecordedTake(
                        uuid: uuid,
                        rawMovURL: rawURL,
                        stabilizedMovURL: nil,
                        sidecarURL: scURL,
                        thumbnail: thumb,
                        durationSec: durSec,
                        quadrantDeg: quad,
                        nominalFps: fps,
                        isTimeLapse: tl,
                        isSloMo: sm
                    )
                } else {
                    try? FileManager.default.removeItem(at: rawURL)
                    try? FileManager.default.removeItem(at: scURL)
                    take = nil
                }
                DispatchQueue.main.async {
                    completion(take)
                }
            }
        }
    }

    private static func makeThumbnail(from pixelBuffer: CVPixelBuffer) -> UIImage? {
        let ciImage = CIImage(cvPixelBuffer: pixelBuffer)
        let ctx = CIContext(options: nil)
        let w = min(320, CVPixelBufferGetWidth(pixelBuffer))
        let h = min(180, CVPixelBufferGetHeight(pixelBuffer))
        guard let cgImg = ctx.createCGImage(ciImage, from: CGRect(x: 0, y: 0, width: w, height: h)) else {
            return nil
        }
        return UIImage(cgImage: cgImg)
    }
}
