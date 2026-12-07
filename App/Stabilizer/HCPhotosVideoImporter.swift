import AVFoundation
import Foundation
import UIKit

final class HCPhotosVideoImporter: NSObject, UIImagePickerControllerDelegate, UINavigationControllerDelegate {
    private var progressHandler: ((Double) -> Void)?
    private var completionHandler: ((HCRecordedTake?) -> Void)?
    private weak var presenterVC: UIViewController?

    func presentPicker(
        from viewController: UIViewController,
        progress: @escaping (Double) -> Void,
        completion: @escaping (HCRecordedTake?) -> Void
    ) {
        guard UIImagePickerController.isSourceTypeAvailable(.photoLibrary) else {
            completion(nil)
            return
        }
        self.presenterVC = viewController
        self.progressHandler = progress
        self.completionHandler = completion

        let picker = UIImagePickerController()
        picker.sourceType = .photoLibrary
        picker.mediaTypes = ["public.movie"]
        picker.videoQuality = .typeHigh
        picker.delegate = self
        viewController.present(picker, animated: true, completion: nil)
    }

    func imagePickerControllerDidCancel(_ picker: UIImagePickerController) {
        picker.dismiss(animated: true) { [weak self] in
            self?.completionHandler?(nil)
        }
    }

    func imagePickerController(
        _ picker: UIImagePickerController,
        didFinishPickingMediaWithInfo info: [UIImagePickerController.InfoKey: Any]
    ) {
        let pickedURL = info[.mediaURL] as? URL
        picker.dismiss(animated: true) { [weak self] in
            guard let self = self, let srcURL = pickedURL else {
                self?.completionHandler?(nil)
                return
            }
            self.importVideoURL(srcURL)
        }
    }

    private func importVideoURL(_ srcURL: URL) {
        DispatchQueue.global(qos: .userInitiated).async { [weak self] in
            guard let self = self else { return }
            let uuid = "imp_" + UUID().uuidString.prefix(8).lowercased() + "_" + String(Int(Date().timeIntervalSince1970))
            let dstMov = HCLookaheadRecorder.takesDirectory.appendingPathComponent("raw_\(uuid).mov")
            let dstMeta = HCLookaheadRecorder.takesDirectory.appendingPathComponent("\(uuid).hcmeta")

            do {
                try? FileManager.default.removeItem(at: dstMov)
                try FileManager.default.copyItem(at: srcURL, to: dstMov)
            } catch {
                DispatchQueue.main.async { self.completionHandler?(nil) }
                return
            }

            let importer = HCVirtualGyroImporterBridge()
            let ok = importer.buildSidecar(forVideoPath: dstMov.path, outputSidecarAt: dstMeta.path) { frac in
                DispatchQueue.main.async {
                    self.progressHandler?(frac)
                }
            }
            guard ok else {
                try? FileManager.default.removeItem(at: dstMov)
                try? FileManager.default.removeItem(at: dstMeta)
                DispatchQueue.main.async { self.completionHandler?(nil) }
                return
            }

            let asset = AVURLAsset(url: dstMov)
            let vTrack = asset.tracks(withMediaType: .video).first
            let dur = max(0.1, CMTimeGetSeconds(asset.duration))
            let fps = Double(vTrack?.nominalFrameRate ?? 30.0)
            let t = vTrack?.preferredTransform ?? .identity
            let deg = Int32(((Int(round(atan2(t.b, t.a) * 180.0 / .pi)) % 360) + 360) % 360)
            let thumb = HCLookaheadRecorder.makeVideoFileThumbnail(url: dstMov)

            let take = HCRecordedTake(
                uuid: uuid,
                rawMovURL: dstMov,
                stabilizedMovURL: nil,
                sidecarURL: dstMeta,
                thumbnail: thumb,
                durationSec: dur,
                quadrantDeg: deg,
                nominalFps: fps,
                isTimeLapse: false,
                isSloMo: fps >= 95.0,
                isImported: true
            )
            HCLookaheadRecorder.registerTake(take)
            DispatchQueue.main.async {
                self.completionHandler?(take)
            }
        }
    }
}
