import Foundation
import UIKit

struct HCQueuedRenderJob: Codable {
    let takeUUID: String
    let horizonModeRaw: Int
    let smoothness: Double
    let pitchSmoothness: Double
    let yawSmoothness: Double
    let rollSmoothness: Double
    let maxZoomCap: Double
    let fixedCropZoom: Bool
    let enableTranslational2D: Bool
    let edgeFillMode: Int
    let motoMode: Bool
    let exportSloMoQuarterSpeed: Bool
}

protocol HCRenderQueueDelegate: AnyObject {
    func renderQueueDidUpdateCount(_ pendingCount: Int)
    func renderQueueDidUpdateProgress(uuid: String, progress: Double, index: Int, total: Int)
    func renderQueueDidFinishAll(completedCount: Int)
}

final class HCRenderQueueManager {
    static let shared = HCRenderQueueManager()

    weak var delegate: HCRenderQueueDelegate?

    private let queue = DispatchQueue(label: "com.horizoncam5s.renderqueue", qos: .userInitiated)
    private var jobs: [HCQueuedRenderJob] = []
    private var isRunningBatch = false
    private var shouldPause = false
    private let processor = HCUltraPostProcessor()

    var pendingCount: Int {
        var c = 0
        queue.sync { c = jobs.count }
        return c
    }

    var protectedTakeUUIDs: Set<String> {
        var set = Set<String>()
        queue.sync {
            for j in jobs { set.insert(j.takeUUID) }
        }
        return set
    }

    private init() {
        loadQueue()
        NotificationCenter.default.addObserver(
            self,
            selector: #selector(handleMemoryWarning),
            name: UIApplication.didReceiveMemoryWarningNotification,
            object: nil
        )
    }

    @objc private func handleMemoryWarning() {
        shouldPause = true
        processor.cancelCurrentRender()
    }

    func enqueue(take: HCRecordedTake, params: HCStabilizeParamsObjC, exportSloMoQuarterSpeed: Bool = true) {
        queue.async { [weak self] in
            guard let self = self else { return }
            self.jobs.removeAll { $0.takeUUID == take.uuid }
            let job = HCQueuedRenderJob(
                takeUUID: take.uuid,
                horizonModeRaw: params.horizonMode.rawValue,
                smoothness: params.smoothness,
                pitchSmoothness: params.pitchSmoothness,
                yawSmoothness: params.yawSmoothness,
                rollSmoothness: params.rollSmoothness,
                maxZoomCap: params.maxZoomCap,
                fixedCropZoom: params.fixedCropZoom,
                enableTranslational2D: params.enableTranslational2D,
                edgeFillMode: Int(params.edgeFillMode),
                motoMode: params.motoMode,
                exportSloMoQuarterSpeed: exportSloMoQuarterSpeed
            )
            self.jobs.append(job)
            self.saveQueueUnlocked()
            let count = self.jobs.count
            DispatchQueue.main.async {
                self.delegate?.renderQueueDidUpdateCount(count)
            }
        }
    }

    func contains(uuid: String) -> Bool {
        var found = false
        queue.sync {
            found = jobs.contains { $0.takeUUID == uuid }
        }
        return found
    }

    func processAllQueuedTakes() {
        queue.async { [weak self] in
            guard let self = self, !self.isRunningBatch, !self.jobs.isEmpty else { return }
            self.isRunningBatch = true
            self.shouldPause = false

            var bgTask: UIBackgroundTaskIdentifier = .invalid
            DispatchQueue.main.sync {
                bgTask = UIApplication.shared.beginBackgroundTask(withName: "HorizonCam5sBatchQueue") {
                    self.shouldPause = true
                    self.processor.cancelCurrentRender()
                }
            }

            let allTakes = HCLookaheadRecorder.loadPersistedTakes()
            let total = self.jobs.count
            var completed = 0

            while !self.jobs.isEmpty && !self.shouldPause {
                let job = self.jobs[0]
                guard var take = allTakes.first(where: { $0.uuid == job.takeUUID }) else {
                    self.jobs.removeFirst()
                    self.saveQueueUnlocked()
                    continue
                }

                let p = HCStabilizeParamsObjC()
                p.horizonMode = HCHorizonLockModeObjC(rawValue: job.horizonModeRaw) ?? .lock360
                p.smoothness = job.smoothness
                p.pitchSmoothness = job.pitchSmoothness
                p.yawSmoothness = job.yawSmoothness
                p.rollSmoothness = job.rollSmoothness
                p.maxZoomCap = job.maxZoomCap
                p.fixedCropZoom = job.fixedCropZoom
                p.enableTranslational2D = job.enableTranslational2D
                p.edgeFillMode = Int32(job.edgeFillMode)
                p.motoMode = job.motoMode

                let sem = DispatchSemaphore(value: 0)
                var renderedURL: URL?
                self.processor.renderStabilizedTake(
                    take,
                    params: p,
                    saveToPhotos: true,
                    exportSloMoQuarterSpeed: job.exportSloMoQuarterSpeed,
                    protectedUUIDs: Set(self.jobs.map { $0.takeUUID }),
                    progress: { frac, _, _ in
                        self.delegate?.renderQueueDidUpdateProgress(uuid: job.takeUUID, progress: frac, index: completed + 1, total: total)
                    },
                    completion: { url, _, _, _ in
                        renderedURL = url
                        sem.signal()
                    }
                )
                sem.wait()

                if let out = renderedURL {
                    take.stabilizedMovURL = out
                    HCLookaheadRecorder.registerTake(take)
                    self.jobs.removeFirst()
                    self.saveQueueUnlocked()
                    completed += 1
                    let remaining = self.jobs.count
                    DispatchQueue.main.async {
                        self.delegate?.renderQueueDidUpdateCount(remaining)
                    }
                } else {
                    break
                }
            }

            self.isRunningBatch = false
            if bgTask != .invalid {
                let tid = bgTask
                DispatchQueue.main.async {
                    UIApplication.shared.endBackgroundTask(tid)
                }
            }
            DispatchQueue.main.async {
                self.delegate?.renderQueueDidFinishAll(completedCount: completed)
            }
        }
    }

    private func queueURL() -> URL {
        return HCLookaheadRecorder.takesDirectory.appendingPathComponent("render_queue.json")
    }

    private func loadQueue() {
        queue.sync {
            guard let data = try? Data(contentsOf: queueURL()),
                  let decoded = try? JSONDecoder().decode([HCQueuedRenderJob].self, from: data) else {
                jobs = []
                return
            }
            jobs = decoded
        }
    }

    private func saveQueueUnlocked() {
        if let data = try? JSONEncoder().encode(jobs) {
            try? data.write(to: queueURL(), options: .atomic)
        }
    }
}
