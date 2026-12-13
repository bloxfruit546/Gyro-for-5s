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
    var isImported: Bool = false

    var movURL: URL {
        return stabilizedMovURL ?? rawMovURL
    }
}

struct HCPersistedTakeRecord: Codable {
    let uuid: String
    let rawMovFilename: String
    var stabilizedMovFilename: String?
    let sidecarFilename: String
    let durationSec: Double
    let quadrantDeg: Int32
    let nominalFps: Double
    let isTimeLapse: Bool
    let isSloMo: Bool
    let isImported: Bool
    let createdAt: TimeInterval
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
    private var activeIsFrontCamera = false
    private var isTimeLapse = false
    private var isSloMo = false
    private var timeLapseSkipCounter = 0
    private var timeLapseOutFrameIdx: Int64 = 0
    private var latestThumbnail: UIImage?

    private let recordingFlagLock = NSLock()
    private let sidecarLock = NSLock()
    private var _isRecording = false
    var isRecording: Bool {
        recordingFlagLock.lock()
        let v = _isRecording
        recordingFlagLock.unlock()
        return v
    }
    private func setRecordingFlag(_ v: Bool) {
        recordingFlagLock.lock()
        _isRecording = v
        recordingFlagLock.unlock()
    }

    private static let sharedCIContext = CIContext(options: [.useSoftwareRenderer: false])
    private static let manifestQueue = DispatchQueue(label: "com.horizoncam5s.takes.manifest")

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
            return CGAffineTransform(a: 0, b: 1, c: -1, d: 0, tx: CGFloat(height), ty: 0)
        case 270:
            return CGAffineTransform(a: 0, b: -1, c: 1, d: 0, tx: 0, ty: CGFloat(width))
        case 180:
            return CGAffineTransform(a: -1, b: 0, c: 0, d: -1, tx: CGFloat(width), ty: CGFloat(height))
        default:
            return .identity
        }
    }

    static func pruneOldTakes(keepLatest: Int = 10, protectedUUIDs: Set<String> = []) {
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
            if protectedUUIDs.contains(uuid) { continue }
            try? fm.removeItem(at: oldMeta)
            try? fm.removeItem(at: dir.appendingPathComponent("raw_\(uuid).mov"))
            try? fm.removeItem(at: dir.appendingPathComponent("\(uuid)_stab.mov"))
            try? fm.removeItem(at: dir.appendingPathComponent("\(uuid).mov"))
            try? fm.removeItem(at: dir.appendingPathComponent("\(uuid).calib.json"))
        }
    }

    static func registerTake(_ take: HCRecordedTake) {
        manifestQueue.sync {
            var records = loadPersistedRecordsUnlocked()
            records.removeAll { $0.uuid == take.uuid }
            records.insert(HCPersistedTakeRecord(
                uuid: take.uuid,
                rawMovFilename: take.rawMovURL.lastPathComponent,
                stabilizedMovFilename: take.stabilizedMovURL?.lastPathComponent,
                sidecarFilename: take.sidecarURL.lastPathComponent,
                durationSec: take.durationSec,
                quadrantDeg: take.quadrantDeg,
                nominalFps: take.nominalFps,
                isTimeLapse: take.isTimeLapse,
                isSloMo: take.isSloMo,
                isImported: take.isImported,
                createdAt: Date().timeIntervalSince1970
            ), at: 0)
            if records.count > 12 {
                records = Array(records.prefix(12))
            }
            savePersistedRecordsUnlocked(records)
        }
    }

    static func loadPersistedTakes() -> [HCRecordedTake] {
        var out: [HCRecordedTake] = []
        manifestQueue.sync {
            let dir = takesDirectory
            let fm = FileManager.default
            let records = loadPersistedRecordsUnlocked()
            for r in records {
                let rawURL = dir.appendingPathComponent(r.rawMovFilename)
                let scURL = dir.appendingPathComponent(r.sidecarFilename)
                guard fm.fileExists(atPath: rawURL.path), fm.fileExists(atPath: scURL.path) else { continue }
                var stabURL: URL?
                if let sf = r.stabilizedMovFilename {
                    let candidate = dir.appendingPathComponent(sf)
                    if fm.fileExists(atPath: candidate.path) {
                        stabURL = candidate
                    }
                }
                let thumb = makeVideoFileThumbnail(url: stabURL ?? rawURL)
                out.append(HCRecordedTake(
                    uuid: r.uuid,
                    rawMovURL: rawURL,
                    stabilizedMovURL: stabURL,
                    sidecarURL: scURL,
                    thumbnail: thumb,
                    durationSec: r.durationSec,
                    quadrantDeg: r.quadrantDeg,
                    nominalFps: r.nominalFps,
                    isTimeLapse: r.isTimeLapse,
                    isSloMo: r.isSloMo,
                    isImported: r.isImported
                ))
            }
        }
        return out
    }

    private static func manifestURL() -> URL {
        return takesDirectory.appendingPathComponent("takes_manifest.json")
    }

    private static func loadPersistedRecordsUnlocked() -> [HCPersistedTakeRecord] {
        guard let data = try? Data(contentsOf: manifestURL()),
              let decoded = try? JSONDecoder().decode([HCPersistedTakeRecord].self, from: data) else {
            return []
        }
        return decoded
    }

    private static func savePersistedRecordsUnlocked(_ records: [HCPersistedTakeRecord]) {
        if let data = try? JSONEncoder().encode(records) {
            try? data.write(to: manifestURL(), options: .atomic)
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
            let bitrateMbps = (inH >= 1300) ? 24 : (fpsInt >= 60 ? 22 : 20)

            do {
                let writer = try AVAssetWriter(outputURL: rawURL, fileType: .mov)
                writer.shouldOptimizeForNetworkUse = false

                let compProps: [String: Any] = [
                    AVVideoAverageBitRateKey: bitrateMbps * 1_000_000,
                    AVVideoProfileLevelKey: AVVideoProfileLevelH264HighAutoLevel,
                    AVVideoH264EntropyModeKey: AVVideoH264EntropyModeCABAC,
                    AVVideoMaxKeyFrameIntervalKey: max(1, fpsInt),
                    AVVideoAllowFrameReorderingKey: false,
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
                if hasAudio && mode != .timeLapse {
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
                self.sidecarLock.lock()
                self.sidecarWriter = sw
                self.sidecarLock.unlock()
                self.activeUUID = uuid
                self.activeRawMovURL = rawURL
                self.activeSidecarURL = scURL
                self.sessionStarted = false
                self.startPts = .invalid
                self.lastPts = .invalid
                self.frameCounter = 0
                self.activeQuadrantDeg = quadrantDeg
                self.activeNominalFps = sensorConfig.nominalFps
                self.activeIsFrontCamera = sensorConfig.isFrontCamera
                self.isTimeLapse = (mode == .timeLapse)
                self.isSloMo = (mode == .sloMo)
                self.timeLapseSkipCounter = 0
                self.timeLapseOutFrameIdx = 0
                self.latestThumbnail = nil
                self.setRecordingFlag(true)
                startedOk = true
            } catch {
                startedOk = false
            }
        }
        return startedOk
    }

    func pushImuGyro(timestampSec: Double, gx: Double, gy: Double, gz: Double) {
        sidecarLock.lock()
        _ = sidecarWriter?.writeGyroTimestamp(timestampSec, gx: gx, gy: gy, gz: gz)
        sidecarLock.unlock()
    }

    func pushImuAccel(timestampSec: Double, ax: Double, ay: Double, az: Double) {
        sidecarLock.lock()
        _ = sidecarWriter?.writeAccelTimestamp(timestampSec, ax: ax, ay: ay, az: az)
        sidecarLock.unlock()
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
                    self.latestThumbnail = Self.makeThumbnail(
                        from: pb,
                        quadrantDeg: self.activeQuadrantDeg,
                        isFrontCamera: self.activeIsFrontCamera
                    )
                }
                self.sidecarLock.lock()
                _ = self.sidecarWriter?.writeFrameIndex(
                    self.frameCounter,
                    ptsSec: ptsSec,
                    exposureSec: exposureSec,
                    iso: iso
                )
                self.sidecarLock.unlock()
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
            self.setRecordingFlag(false)

            self.videoInput?.markAsFinished()
            self.audioInput?.markAsFinished()
            self.sidecarLock.lock()
            self.sidecarWriter?.close()
            self.sidecarWriter = nil
            self.sidecarLock.unlock()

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
                    let recorded = HCRecordedTake(
                        uuid: uuid,
                        rawMovURL: rawURL,
                        stabilizedMovURL: nil,
                        sidecarURL: scURL,
                        thumbnail: thumb,
                        durationSec: durSec,
                        quadrantDeg: quad,
                        nominalFps: fps,
                        isTimeLapse: tl,
                        isSloMo: sm,
                        isImported: false
                    )
                    Self.registerTake(recorded)
                    take = recorded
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

    private static func imageOrientation(quadrantDeg: Int32, isFrontCamera: Bool) -> UIImage.Orientation {
        let norm = ((quadrantDeg % 360) + 360) % 360
        if isFrontCamera {
            switch norm {
            case 90:  return .rightMirrored
            case 270: return .leftMirrored
            case 180: return .downMirrored
            default:  return .upMirrored
            }
        }
        switch norm {
        case 90:  return .right
        case 270: return .left
        case 180: return .down
        default:  return .up
        }
    }

    static func makeVideoFileThumbnail(url: URL) -> UIImage? {
        let asset = AVURLAsset(url: url)
        let gen = AVAssetImageGenerator(asset: asset)
        gen.appliesPreferredTrackTransform = true
        gen.maximumSize = CGSize(width: 180, height: 180)
        if let cg = try? gen.copyCGImage(at: CMTime(seconds: 0.1, preferredTimescale: 600), actualTime: nil) {
            return UIImage(cgImage: cg)
        }
        return nil
    }

    private static func makeThumbnail(from pixelBuffer: CVPixelBuffer, quadrantDeg: Int32, isFrontCamera: Bool) -> UIImage? {
        let ciImage = CIImage(cvPixelBuffer: pixelBuffer)
        let w = CGFloat(CVPixelBufferGetWidth(pixelBuffer))
        let h = CGFloat(CVPixelBufferGetHeight(pixelBuffer))
        guard w > 1, h > 1 else { return nil }
        let scale = 160.0 / max(w, h)
        let scaled = ciImage.transformed(by: CGAffineTransform(scaleX: scale, y: scale))
        guard let cgImg = sharedCIContext.createCGImage(scaled, from: scaled.extent) else {
            return nil
        }
        return UIImage(cgImage: cgImg, scale: 1.0, orientation: imageOrientation(quadrantDeg: quadrantDeg, isFrontCamera: isFrontCamera))
    }
}
