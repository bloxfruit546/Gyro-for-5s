import Photos
import UIKit

final class HCPhotosManager: NSObject {
    private static var completionHolders: [UnsafeMutableRawPointer: (Bool) -> Void] = [:]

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

    /// 3-tier iOS 12 Photos Exporter: PHPhotoLibrary -> UISaveVideoAtPath fallback -> completion false (Share Sheet)
    static func saveVideoToPhotos(url: URL, completion: @escaping (Bool) -> Void) {
        requestAuthorizationIfNeeded { ok in
            if ok {
                PHPhotoLibrary.shared().performChanges({
                    PHAssetChangeRequest.creationRequestForAssetFromVideo(atFileURL: url)
                }) { success, _ in
                    if success {
                        DispatchQueue.main.async { completion(true) }
                    } else if UIVideoAtPathIsCompatibleWithSavedPhotosAlbum(url.path) {
                        DispatchQueue.main.async {
                            let holder = BoxedCallback(completion: completion)
                            let ptr = Unmanaged.passRetained(holder).toOpaque()
                            UISaveVideoAtPathToSavedPhotosAlbum(url.path, holder, #selector(BoxedCallback.video(_:didFinishSavingWithError:contextInfo:)), ptr)
                        }
                    } else {
                        DispatchQueue.main.async { completion(false) }
                    }
                }
            } else if UIVideoAtPathIsCompatibleWithSavedPhotosAlbum(url.path) {
                DispatchQueue.main.async {
                    let holder = BoxedCallback(completion: completion)
                    let ptr = Unmanaged.passRetained(holder).toOpaque()
                    UISaveVideoAtPathToSavedPhotosAlbum(url.path, holder, #selector(BoxedCallback.video(_:didFinishSavingWithError:contextInfo:)), ptr)
                }
            } else {
                DispatchQueue.main.async { completion(false) }
            }
        }
    }

    static func saveImageToPhotos(_ image: UIImage, completion: @escaping (Bool) -> Void) {
        requestAuthorizationIfNeeded { ok in
            if ok {
                let tempURL = writeTempJPEG(image)
                PHPhotoLibrary.shared().performChanges({
                    PHAssetChangeRequest.creationRequestForAssetFromImage(atFileURL: tempURL)
                }) { success, _ in
                    try? FileManager.default.removeItem(at: tempURL)
                    if success {
                        DispatchQueue.main.async { completion(true) }
                    } else {
                        DispatchQueue.main.async {
                            let holder = BoxedCallback(completion: completion)
                            let ptr = Unmanaged.passRetained(holder).toOpaque()
                            UIImageWriteToSavedPhotosAlbum(image, holder, #selector(BoxedCallback.image(_:didFinishSavingWithError:contextInfo:)), ptr)
                        }
                    }
                }
            } else {
                DispatchQueue.main.async {
                    let holder = BoxedCallback(completion: completion)
                    let ptr = Unmanaged.passRetained(holder).toOpaque()
                    UIImageWriteToSavedPhotosAlbum(image, holder, #selector(BoxedCallback.image(_:didFinishSavingWithError:contextInfo:)), ptr)
                }
            }
        }
    }

    private static func writeTempJPEG(_ image: UIImage) -> URL {
        let url = URL(fileURLWithPath: NSTemporaryDirectory()).appendingPathComponent("hc_snap_\(UUID().uuidString.prefix(8)).jpg")
        if let data = image.jpegData(compressionQuality: 0.95) {
            try? data.write(to: url)
        }
        return url
    }

    private final class BoxedCallback: NSObject {
        let completion: (Bool) -> Void
        init(completion: @escaping (Bool) -> Void) {
            self.completion = completion
        }
        @objc func video(_ videoPath: String, didFinishSavingWithError error: NSError?, contextInfo: UnsafeMutableRawPointer?) {
            if let ptr = contextInfo {
                Unmanaged<BoxedCallback>.fromOpaque(ptr).release()
            }
            DispatchQueue.main.async { self.completion(error == nil) }
        }
        @objc func image(_ image: UIImage, didFinishSavingWithError error: NSError?, contextInfo: UnsafeMutableRawPointer?) {
            if let ptr = contextInfo {
                Unmanaged<BoxedCallback>.fromOpaque(ptr).release()
            }
            DispatchQueue.main.async { self.completion(error == nil) }
        }
    }
}
