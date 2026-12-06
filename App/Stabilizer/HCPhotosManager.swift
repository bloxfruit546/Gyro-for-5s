import Photos
import UIKit

final class HCPhotosManager {
    static func requestAuthorizationIfNeeded(completion: @escaping (Bool) -> Void) {
        let status = PHPhotoLibrary.authorizationStatus()
        if status == .authorized {
            completion(true)
            return
        }
        if status == .notDetermined {
            PHPhotoLibrary.requestAuthorization { newStatus in
                DispatchQueue.main.async {
                    completion(newStatus == .authorized)
                }
            }
            return
        }
        completion(false)
    }

    static func saveVideoToPhotos(url: URL, completion: @escaping (Bool) -> Void) {
        requestAuthorizationIfNeeded { ok in
            guard ok else {
                completion(false)
                return
            }
            PHPhotoLibrary.shared().performChanges({
                PHAssetChangeRequest.creationRequestForAssetFromVideo(atFileURL: url)
            }) { success, _ in
                DispatchQueue.main.async {
                    completion(success)
                }
            }
        }
    }

    static func saveImageToPhotos(_ image: UIImage, completion: @escaping (Bool) -> Void) {
        requestAuthorizationIfNeeded { ok in
            guard ok else {
                completion(false)
                return
            }
            let tempURL = writeTempJPEG(image)
            PHPhotoLibrary.shared().performChanges({
                PHAssetChangeRequest.creationRequestForAssetFromImage(atFileURL: tempURL)
            }) { success, _ in
                try? FileManager.default.removeItem(at: tempURL)
                DispatchQueue.main.async {
                    completion(success)
                }
            }
        }
    }

    private static func writeTempJPEG(_ image: UIImage) -> URL {
        let url = URL(fileURLWithPath: NSTemporaryDirectory()).appendingPathComponent("hc_snap_\(Int(Date().timeIntervalSince1970)).jpg")
        if let data = image.jpegData(compressionQuality: 0.94) {
            try? data.write(to: url)
        }
        return url
    }
}
