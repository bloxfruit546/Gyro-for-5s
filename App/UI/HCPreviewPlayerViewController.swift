import AVKit
import UIKit

final class HCPreviewPlayerViewController: UIViewController {
    private let take: HCRecordedTake
    private let horizonMode: HCHorizonLockModeObjC
    private let postProcessor = HCUltraPostProcessor()
    private var playerVC: AVPlayerViewController?

    private let ultraButton: UIButton = {
        let b = UIButton(type: .system)
        b.translatesAutoresizingMaskIntoConstraints = false
        b.setTitle("ULTRA RE-STABILIZE", for: .normal)
        b.setTitleColor(.black, for: .normal)
        b.titleLabel?.font = UIFont.systemFont(ofSize: 13, weight: .heavy)
        b.backgroundColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        b.layer.cornerRadius = 8
        return b
    }()

    private let statusLabel: UILabel = {
        let l = UILabel()
        l.translatesAutoresizingMaskIntoConstraints = false
        l.font = UIFont.monospacedDigitSystemFont(ofSize: 11, weight: .semibold)
        l.textColor = .white
        l.textAlignment = .center
        return l
    }()

    init(take: HCRecordedTake, horizonMode: HCHorizonLockModeObjC) {
        self.take = take
        self.horizonMode = horizonMode
        super.init(nibName: nil, bundle: nil)
    }

    required init?(coder: NSCoder) {
        fatalError("init(coder:) has not been implemented")
    }

    override func viewDidLoad() {
        super.viewDidLoad()
        view.backgroundColor = .black
        title = "HorizonCam5s"

        navigationItem.leftBarButtonItem = UIBarButtonItem(barButtonSystemItem: .done, target: self, action: #selector(handleDone))
        navigationItem.rightBarButtonItem = UIBarButtonItem(barButtonSystemItem: .action, target: self, action: #selector(handleShare))

        let pvc = AVPlayerViewController()
        pvc.player = AVPlayer(url: take.movURL)
        addChild(pvc)
        pvc.view.translatesAutoresizingMaskIntoConstraints = false
        view.addSubview(pvc.view)
        pvc.didMove(toParent: self)
        self.playerVC = pvc

        view.addSubview(statusLabel)
        view.addSubview(ultraButton)

        ultraButton.isHidden = (take.sidecarURL == nil)
        ultraButton.addTarget(self, action: #selector(handleUltra), for: .touchUpInside)
        statusLabel.text = String(format: "Saved to Photos (%.1fs)", take.durationSec)

        let guide = view.safeAreaLayoutGuide
        NSLayoutConstraint.activate([
            pvc.view.topAnchor.constraint(equalTo: guide.topAnchor),
            pvc.view.leadingAnchor.constraint(equalTo: view.leadingAnchor),
            pvc.view.trailingAnchor.constraint(equalTo: view.trailingAnchor),
            pvc.view.bottomAnchor.constraint(equalTo: statusLabel.topAnchor, constant: -8),

            statusLabel.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 12),
            statusLabel.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -12),
            statusLabel.bottomAnchor.constraint(equalTo: ultraButton.topAnchor, constant: -8),
            statusLabel.heightAnchor.constraint(equalToConstant: 20),

            ultraButton.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 16),
            ultraButton.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -16),
            ultraButton.bottomAnchor.constraint(equalTo: guide.bottomAnchor, constant: -12),
            ultraButton.heightAnchor.constraint(equalToConstant: 40)
        ])

        pvc.player?.play()
    }

    @objc private func handleDone() {
        dismiss(animated: true, completion: nil)
    }

    @objc private func handleShare() {
        let avc = UIActivityViewController(activityItems: [take.movURL], applicationActivities: nil)
        present(avc, animated: true, completion: nil)
    }

    @objc private func handleUltra() {
        ultraButton.isEnabled = false
        ultraButton.alpha = 0.5
        postProcessor.reStabilizeTake(take, horizonMode: horizonMode, progress: { [weak self] frac in
            self?.statusLabel.text = String(format: "Ultra Re-Stabilizing... %d%%", Int(frac * 100.0))
        }, completion: { [weak self] url, saved in
            self?.ultraButton.isEnabled = true
            self?.ultraButton.alpha = 1.0
            if let outURL = url {
                self?.playerVC?.player = AVPlayer(url: outURL)
                self?.playerVC?.player?.play()
                self?.statusLabel.text = saved ? "Ultra Cinema saved to Photos" : "Ultra Cinema exported"
            } else {
                self?.statusLabel.text = "Ultra Re-Stabilize failed"
            }
        })
    }
}
